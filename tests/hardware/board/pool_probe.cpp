/* pool_probe —— VICAP 输出池 + 用户态映射的真实行为探针
 *
 * 目的：回答板上实测到的两个问题（2026-11-30）：
 *   1. 外建 VB 池（kd_mpi_vb_create_pool + buffer_pool_id）时，部分块
 *      kd_mpi_sys_mmap_cached/mmap 返回 0，帧落在这几块上就"map failed"；
 *   2. 应用里同一个 32640KB 的 user_pool 出现两次，MMZ 69MB 被吃光后
 *      VENC stream_pool 分配失败 —— 到底是谁建了这些池。
 *
 * 每一步都打印 MMZ 实测（/proc/media-mem）与返回码，退出码表示是否走完。
 *
 * 用法（板端 msh，先停 dart_app；VICAP/VB 进程级独占）：
 *   /sdcard/app/board_pool_probe                8 块 × 1088*3*1280，cached，外建池
 *   /sdcard/app/board_pool_probe --blocks 4 --bytes 2785280
 *   /sdcard/app/board_pool_probe --mode nocache
 *   /sdcard/app/board_pool_probe --kernel-pool   通道用驱动自建池（VB_INVALID_POOLID）
 *   /sdcard/app/board_pool_probe --no-stream     不建流，只测池与映射
 */

#include <cerrno>
#include <chrono>
#include <new>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include "k_vb_comm.h"
#include "mpi_sensor_api.h"
#include "mpi_sys_api.h"
#include "mpi_vb_api.h"
#include "mpi_vicap_api.h"

namespace {

constexpr std::uint32_t kWidth = 1080;
constexpr std::uint32_t kRgb888RowBytes = 1088U * 3U;
constexpr std::uint32_t kHeight = 1280;
constexpr k_vicap_dev kDev = VICAP_DEV_ID_0;
constexpr k_vicap_chn kChn = VICAP_CHN_ID_0;

/* /proc/media-mem 的第一行是 MMZ_USE_INFO：total:<KB>,used:<KB>,remain=<KB> */
struct Mmz {
    long long total_kb = -1;
    long long used_kb = -1;
    long long remain_kb = -1;
};

Mmz mmz_now() noexcept {
    Mmz value{};
    const int fd = ::open("/proc/media-mem", O_RDONLY);
    if (fd < 0)
        return value;
    char buffer[1024]{};
    const auto count = ::read(fd, buffer, sizeof(buffer) - 1U);
    (void)::close(fd);
    if (count <= 0)
        return value;
    buffer[count] = '\0';
    const char* mark = std::strstr(buffer, "total size=");
    if (mark == nullptr)
        return value;
    (void)std::sscanf(mark, "total size=%lldKB%*[^,],used=%lldKB%*[^,],remain=%lldKB",
                      &value.total_kb, &value.used_kb, &value.remain_kb);
    return value;
}

void report(const char* stage) noexcept {
    const Mmz mmz = mmz_now();
    std::printf("MMZ stage=%s total_kb=%lld used_kb=%lld remain_kb=%lld\n", stage, mmz.total_kb,
                mmz.used_kb, mmz.remain_kb);
    std::fflush(stdout);
}

struct Block {
    k_vb_blk_handle handle = VB_INVALID_HANDLE;
    std::uint64_t physical = 0;
    void* address = nullptr;
    bool mapped = false;
};

} // namespace

int main(int argc, char** argv) {
    std::uint32_t blocks = 8;
    std::uint32_t bytes = 4177920U; /* 1088*3*1280：驱动把 RGB888 行宽对齐到 1088 */
    bool nocache = false;
    bool kernel_pool = false;
    bool stream = true;
    int frames = 20;

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--blocks") == 0 && i + 1 < argc) {
            blocks = static_cast<std::uint32_t>(std::atoi(argv[++i]));
        } else if (std::strcmp(argv[i], "--bytes") == 0 && i + 1 < argc) {
            bytes = static_cast<std::uint32_t>(std::atoi(argv[++i]));
        } else if (std::strcmp(argv[i], "--frames") == 0 && i + 1 < argc) {
            frames = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--mode") == 0 && i + 1 < argc) {
            nocache = std::strcmp(argv[++i], "nocache") == 0;
        } else if (std::strcmp(argv[i], "--kernel-pool") == 0) {
            kernel_pool = true;
        } else if (std::strcmp(argv[i], "--no-stream") == 0) {
            stream = false;
        } else {
            std::printf("usage: %s [--blocks N] [--bytes B] [--mode cached|nocache] "
                        "[--kernel-pool] [--no-stream] [--frames N]\n",
                        argv[0]);
            return 2;
        }
    }
    if (blocks == 0 || blocks > 32 || bytes == 0)
        return 2;

    mkdir("/data/app", 0755);
    report("boot");

    /* VB 子系统：与产品路径同序（先 set_config/init，再建池）。 */
    k_vb_config config{};
    config.max_pool_cnt = 64;
    k_s32 rc = kd_mpi_vb_set_config(&config);
    if (rc != 0) {
        std::printf("STEP vb_set_config rc=%d action=reclaim\n", static_cast<int>(rc));
        (void)kd_mpi_vb_exit();
        rc = kd_mpi_vb_set_config(&config);
    }
    std::printf("STEP vb_set_config rc=%d\n", static_cast<int>(rc));
    if (rc != 0)
        return 1;
    rc = kd_mpi_vb_init();
    std::printf("STEP vb_init rc=%d\n", static_cast<int>(rc));
    if (rc != 0) {
        (void)kd_mpi_vb_exit();
        return 1;
    }
    report("vb_init");

    k_s32 pool = -1;
    Block mapping[32]{};
    Block lazy_map[16]{};
    std::uint32_t lazy_count = 0;
    if (!kernel_pool) {
        k_vb_pool_config pool_config{};
        pool_config.blk_cnt = blocks;
        pool_config.blk_size = bytes;
        pool_config.mode = nocache ? VB_REMAP_MODE_NOCACHE : VB_REMAP_MODE_CACHED;
        pool = kd_mpi_vb_create_pool(&pool_config);
        std::printf("STEP create_pool blocks=%u bytes=%u mode=%s rc=%d\n", blocks, bytes,
                    nocache ? "nocache" : "cached", static_cast<int>(pool));
        if (pool < 0) {
            (void)kd_mpi_vb_exit();
            return 1;
        }
        report("create_pool");
        for (std::uint32_t i = 0; i < blocks; ++i) {
            Block& block = mapping[i];
            block.handle = (static_cast<k_u32>(pool) << 16U) | i;
            block.physical = kd_mpi_vb_handle_to_phyaddr(block.handle);
            void* address = nullptr;
            int cached_errno = 0;
            if (nocache) {
                address = kd_mpi_sys_mmap(block.physical, bytes);
                cached_errno = errno;
            } else {
                address = kd_mpi_sys_mmap_cached(block.physical, bytes);
                cached_errno = errno;
                if (address == nullptr || address == reinterpret_cast<void*>(-1)) {
                    address = kd_mpi_sys_mmap(block.physical, bytes);
                }
            }
            block.mapped = address != nullptr && address != reinterpret_cast<void*>(-1);
            block.address = block.mapped ? address : nullptr;
            std::printf("STEP map block=%u phys=0x%llx rc=%d errno=%d\n", i,
                        static_cast<unsigned long long>(block.physical),
                        static_cast<int>(reinterpret_cast<std::intptr_t>(address)), cached_errno);
            std::fflush(stdout);
        }
        report("map_blocks");
    }

    /* 传感器 + 设备/通道：与产品类同配置（ONLINE、RGB888、1080x1280）。 */
    k_vicap_probe_config probe{};
#ifdef CONFIG_MPP_SENSOR_DEFAULT_CSI
    probe.csi_num = CONFIG_MPP_SENSOR_DEFAULT_CSI;
#else
    probe.csi_num = 0;
#endif
    probe.width = kWidth;
    probe.height = kHeight;
    probe.fps = 120;
    probe.mirror = 0;
    k_vicap_sensor_info sensor{};
    rc = kd_mpi_sensor_adapt_get(&probe, &sensor);
    if (rc != 0) {
        std::printf("STEP adapt_get rc=%d\n", static_cast<int>(rc));
        return 1;
    }
    rc = kd_mpi_vicap_get_sensor_info(sensor.sensor_type, &sensor);
    if (rc != 0) {
        std::printf("STEP get_sensor_info rc=%d\n", static_cast<int>(rc));
        return 1;
    }
    std::printf("STEP sensor type=%d %ux%u fps=%u\n", static_cast<int>(sensor.sensor_type),
                sensor.width, sensor.height, sensor.fps);

    k_vicap_dev_attr dev{};
    dev.acq_win.width = kWidth;
    dev.acq_win.height = kHeight;
    dev.mode = VICAP_WORK_ONLINE_MODE;
    dev.dev_enable = K_TRUE;
    dev.input_type = VICAP_INPUT_TYPE_SENSOR;
    dev.buffer_pool_id = VB_INVALID_POOLID;
    dev.pipe_ctrl.data = 0xFFFFFFFFU;
    dev.pipe_ctrl.bits.ae_enable = 0;
    dev.pipe_ctrl.bits.af_enable = 0;
    dev.pipe_ctrl.bits.ahdr_enable = 0;
    dev.pipe_ctrl.bits.awb_enable = 0;
    dev.pipe_ctrl.bits.wb_enable = 0;
    dev.pipe_ctrl.bits.dnr3_enable = 0;
    dev.mirror = VICAP_MIRROR_NONE;
    dev.sensor_info = sensor;
    rc = kd_mpi_vicap_set_dev_attr(kDev, dev);
    std::printf("STEP set_dev_attr rc=%d\n", static_cast<int>(rc));
    if (rc != 0)
        return 1;

    k_vicap_chn_attr chn{};
    chn.out_win.width = kWidth;
    chn.out_win.height = kHeight;
    chn.crop_win = dev.acq_win;
    chn.scale_win = chn.out_win;
    chn.crop_enable = K_FALSE;
    chn.scale_enable = K_FALSE;
    chn.chn_enable = K_TRUE;
    chn.pix_format = PIXEL_FORMAT_RGB_888;
    chn.fps = 0;
    if (kernel_pool) {
        chn.buffer_num = blocks;
        chn.buffer_size = bytes;
        chn.buffer_pool_id = VB_INVALID_POOLID;
    } else {
        chn.buffer_num = blocks;
        chn.buffer_size = bytes;
        chn.buffer_pool_id = static_cast<k_u32>(pool);
    }
    chn.alignment = 12;
    rc = kd_mpi_vicap_set_chn_attr(kDev, kChn, chn);
    std::printf("STEP set_chn_attr rc=%d buf=%u/%u pool=%s\n", static_cast<int>(rc), chn.buffer_num,
                chn.buffer_size, kernel_pool ? "kernel" : "external");
    if (rc != 0)
        return 1;
    rc = kd_mpi_vicap_init(kDev);
    std::printf("STEP vicap_init rc=%d\n", static_cast<int>(rc));
    if (rc != 0) {
        (void)kd_mpi_vicap_deinit(kDev);
        return 1;
    }
    report("vicap_init");

    if (stream) {
        rc = kd_mpi_vicap_start_stream(kDev);
        std::printf("STEP start_stream rc=%d\n", static_cast<int>(rc));
        if (rc != 0)
            return 1;
        for (int i = 0; i < frames; ++i) {
            k_video_frame_info info{};
            const k_s32 got = kd_mpi_vicap_dump_frame(kDev, kChn, VICAP_DUMP_RAW, &info, 500);
            if (got != 0) {
                std::printf("STEP dump seq=%d rc=%d\n", i, static_cast<int>(got));
                continue;
            }
            const std::uint64_t physical = info.v_frame.phys_addr[0];
            /* 驱动自建池：按帧物理地址惰性建立一次缓存映射，之后按 (phys, size) 复用。 */
            int lazy = -1;
            for (std::uint32_t k = 0; k < lazy_count; ++k) {
                if (lazy_map[k].physical == physical) {
                    lazy = static_cast<int>(k);
                    break;
                }
            }
            if (lazy < 0 && lazy_count < 16U) {
                void* address = kd_mpi_sys_mmap_cached(physical, bytes);
                const int map_errno = errno;
                if (address == nullptr || address == reinterpret_cast<void*>(-1))
                    address = kd_mpi_sys_mmap(physical, bytes);
                const bool ok = address != nullptr && address != reinterpret_cast<void*>(-1);
                lazy_map[lazy_count] = Block{VB_INVALID_HANDLE, physical, ok ? address : nullptr, ok};
                lazy = static_cast<int>(lazy_count);
                ++lazy_count;
                std::printf("STEP lazy_map phys=0x%llx ok=%d errno=%d\n",
                            static_cast<unsigned long long>(physical), ok ? 1 : 0, map_errno);
            }
            int owner = -1;
            for (std::uint32_t k = 0; k < blocks; ++k) {
                if (!mapping[k].mapped || physical < mapping[k].physical)
                    continue;
                if (physical - mapping[k].physical >= bytes)
                    continue;
                owner = static_cast<int>(k);
                break;
            }
            std::printf("STEP dump seq=%d phys=0x%llx stride0=%u w=%u h=%u fmt=%d pool_id=%u "
                        "block=%d lazy=%d\n",
                        i, static_cast<unsigned long long>(physical), info.v_frame.stride[0],
                        info.v_frame.width, info.v_frame.height,
                        static_cast<int>(info.v_frame.pixel_format), info.pool_id, owner, lazy);
            std::fflush(stdout);
            (void)kd_mpi_vicap_dump_release(kDev, kChn, &info);
        }
        report("dumped");

        /* 读带宽基准：扫描的瓶颈到底是"每帧要把像素读进来"的内存通路，
         * 还是某个指令/循环写法。同一帧上分别测：
         *   frame_u8      整块逐字节求和（VB 映射、cached）
         *   frame_u8_warm 再来一遍（缓存已热）
         *   frame_scan    与识别扫描同样的访问模式（隔行、每 6 字节取 3 字节）
         *   frame_u64     逐 8 字节求和（宽度效应）
         *   heap_u8       等大堆缓冲逐字节求和（对照组）
         */
        k_video_frame_info probe_frame{};
        if (kd_mpi_vicap_dump_frame(kDev, kChn, VICAP_DUMP_RAW, &probe_frame, 500) == 0) {
            const std::uint64_t physical = probe_frame.v_frame.phys_addr[0];
            auto* pixels = static_cast<const std::uint8_t*>(kd_mpi_sys_mmap_cached(physical, bytes));
            if (pixels == nullptr || pixels == reinterpret_cast<const std::uint8_t*>(-1))
                pixels = static_cast<const std::uint8_t*>(kd_mpi_sys_mmap(physical, bytes));
            if (pixels != nullptr && pixels != reinterpret_cast<const std::uint8_t*>(-1)) {
                auto* heap = new (std::nothrow) std::uint8_t[bytes];
                if (heap != nullptr)
                    std::memset(heap, 0x5A, bytes);
                const auto bench = [](const char* name, const std::uint8_t* data,
                                      std::uint32_t length, std::uint32_t row_stride,
                                      std::uint32_t sample_stride) {
                    const auto begin = std::chrono::steady_clock::now();
                    std::uint64_t sum = 0;
                    if (sample_stride == 1) {
                        for (std::uint32_t i = 0; i < length; i += 1)
                            sum += data[i];
                    } else {
                        for (std::uint32_t y = 0; y < kHeight; y += 2) {
                            const std::uint8_t* row = data + static_cast<std::size_t>(y) * row_stride;
                            for (std::uint32_t x = 0; x < kWidth; x += sample_stride)
                                sum += row[static_cast<std::size_t>(x) * 3U];
                        }
                    }
                    const double ms = std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - begin).count();
                    std::printf("READBENCH name=%s bytes=%u ms=%.2f MBps=%.0f sum=%llu\n", name,
                                length, ms, ms > 0.0 ? length / ms / 1000.0 : 0.0,
                                static_cast<unsigned long long>(sum));
                    std::fflush(stdout);
                };
                bench("frame_u8", pixels, bytes, bytes, 1);
                bench("frame_u8_warm", pixels, bytes, bytes, 1);
                bench("frame_scan", pixels, bytes, kRgb888RowBytes, 2);
                bench("frame_scan_warm", pixels, bytes, kRgb888RowBytes, 2);
                if (heap != nullptr) {
                    bench("heap_u8", heap, bytes, bytes, 1);
                    delete[] heap;
                }
                (void)kd_mpi_sys_munmap(const_cast<std::uint8_t*>(pixels), bytes);
            } else {
                std::printf("READBENCH stage=map failed\n");
            }
            (void)kd_mpi_vicap_dump_release(kDev, kChn, &probe_frame);
        } else {
            std::printf("READBENCH stage=dump failed\n");
        }
        (void)kd_mpi_vicap_stop_stream(kDev);
    }

    (void)kd_mpi_vicap_deinit(kDev);
    report("vicap_deinit");
    for (std::uint32_t k = 0; k < blocks; ++k) {
        if (mapping[k].address != nullptr)
            (void)kd_mpi_sys_munmap(mapping[k].address, bytes);
    }
    if (pool >= 0) {
        const k_s32 destroyed = kd_mpi_vb_destory_pool(static_cast<k_u32>(pool));
        std::printf("STEP destroy_pool rc=%d\n", static_cast<int>(destroyed));
    }
    report("destroy_pool");
    (void)kd_mpi_vb_exit();
    report("vb_exit");
    std::printf("RESULT done blocks=%u bytes=%u\n", blocks, bytes);
    return 0;
}
