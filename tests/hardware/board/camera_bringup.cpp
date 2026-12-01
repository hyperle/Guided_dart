/* camera_bringup —— 板端相机 bring-up 分段探针
 *
 * 目的：把 VICAP 链路按 SDK 顺序拆成有名字的步骤，每步**先打印再调用**并立即
 * flush，所以一旦某步卡死，控制台上最后一行就是卡住的位置；每步结束打印返回码。
 * 这比在应用里"整条链路失败/卡死"只能二选一要好判断得多（tests/DESIGN.md §5.2）。
 *
 * 用法（板端 msh；跑之前必须停掉 dart_app，VICAP/VB 是进程级独占资源）：
 *   /sdcard/app/camera_bringup --until probe     只到探测为止
 *   /sdcard/app/camera_bringup --until dev       再加 set_dev_attr
 *   /sdcard/app/camera_bringup --until chn       再加 set_chn_attr
 *   /sdcard/app/camera_bringup --until init      再加 vicap_init
 *   /sdcard/app/camera_bringup --until sensor    再加 get_sensor_fd + mode_get
 *   /sdcard/app/camera_bringup                   全链路直到取一帧并回收
 *   /sdcard/app/camera_bringup --until 2d_start  继续到 2D 通道/池/mmap/start
 *   /sdcard/app/camera_bringup --until 2d_convert 再加一次真实转换
 *
 * 2D 阶段与应用的非 AI 2D 路径一一对应（request→create→pool→attach→mmap→start），
 * 卡死时同样由"最后一行 STEP"定位。
 *
 *   --out 640x480      输出窗口（默认 1080x1280=传感器原生，不缩放）
 *   --format rgb565    输出格式：rgb888 | rgb565（rgb565 走 RGB_BAYER_10BPP？不：
 *                      rgb565 由 2D 做，这里只验证 VICAP 输出，故仅 rgb888/yuv420）
 *   --variant sdk|old  dev_attr/pipe 参数组合：sdk=SDK 样例，old=旧实现（默认）
 *   --pre-enable-ms N  先自行把相机 EN（GPIO2，高有效）拉高并等 N 毫秒再 bring-up。
 *                      板级事实：EN 同时给适配器的 1.8V LDO 供电，外部 24 MHz
 *                      振荡器在 EN 之后才起振；驱动上电后立刻写 PLL 寄存器
 *                      （0x3e08）会失败，而 0x0103 这类简单寄存器能过——
 *                      这个选项就是给振荡器留出稳定时间。
 *
 * 结论形式：每个 STEP 一行，最后一行 RESULT。退出码 = 是否走到最后一步。
 */

#include <chrono>
#include <new>
#include <vector>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string_view>

#include <sys/statvfs.h>
#include <unistd.h>

#include "drv_fpioa.h"
#include "drv_gpio.h"
#include "k_nonai_2d_comm.h"
#include <memory>
#include <optional>
#include <thread>

#include "camera/interface.hpp"
#include "system/memory_status.hpp"
#include "k_vb_comm.h"
#include "k_vicap_comm.h"
#include "mpi_sensor_api.h"
#include "mpi_sys_api.h"
#include "mpi_vb_api.h"
#include "mpi_nonai_2d_api.h"
#include "mpi_vicap_api.h"

namespace {

const char* kDevName = "VICAP_DEV_ID_0";
constexpr k_vicap_dev kDev = VICAP_DEV_ID_0;
constexpr k_vicap_chn kChn = VICAP_CHN_ID_0;

struct Options {
    const char* until = "frame";
    std::uint32_t out_width = 1080;
    std::uint32_t out_height = 1280;
    bool yuv = false;
    bool sdk_variant = false; /* 默认用旧实现的参数组合 */
    int pre_enable_ms = 0;    /* >0：先拉高相机 EN 并等待 */
    bool skip_camera = false; /* 只验证 VB + 2D 通道，不碰 VICAP/传感器 */
    bool pool_nocache = false; /* 2D 输出池缓存模式：默认 CACHED，可切 NOCACHE */
    int prealloc_mb = 0;      /* >0：先占住这么多用户堆（模拟 dart_app 的录像+检测工作区） */
    bool via_class = false;   /* 走产品类 camera::create_frame_owner，而不是这里的裸 MPP 序列 */
    bool preflight = false;   /* 先做应用那套内存/容量预检（读 /dev/canmv_misc + statvfs） */
};

/* 产品类通路的消费者：只把租约停在一处，主线程取走。 */
class FramePark final : public dart::camera::FrameConsumer {
public:
    bool on_frame(dart::camera::FrameLease&& lease) noexcept override {
        if (parked_.has_value()) return false;
        parked_ = std::move(lease);
        return true;
    }
    dart::camera::FrameLease take() noexcept {
        dart::camera::FrameLease lease = std::move(*parked_);
        parked_.reset();
        return lease;
    }
    bool pending() const noexcept { return parked_.has_value(); }

private:
    std::optional<dart::camera::FrameLease> parked_{};
};

void class_trace(void*, const char* stage) noexcept {
    std::printf("STEP class %s\n", stage);
    std::fflush(stdout);
}

int run_via_class(int frames) {
    std::printf("INFO via_class begin frames=%d\n", frames);
    std::fflush(stdout);
    FramePark park;
    dart::camera::FrameOwnerConfig config{};
    config.trace = &class_trace;
    config.trace_context = nullptr;
    auto created = dart::camera::create_frame_owner(config, park);
    if (!created) {
        std::printf("RESULT via_class create_failed code=%d native=%d\n", created.error().code,
                    created.error().native);
        return 1;
    }
    std::printf("RESULT via_class create_ok\n");
    std::fflush(stdout);
    std::unique_ptr<dart::camera::FrameSource> source = std::move(*created);
    if (const auto started = source->start(); !started) {
        std::printf("RESULT via_class start_failed code=%d\n", started.error().code);
        return 1;
    }
    int seen = 0;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds{10};
    while (seen < frames && std::chrono::steady_clock::now() < deadline) {
        if (!park.pending()) {
            std::this_thread::sleep_for(std::chrono::milliseconds{5});
            continue;
        }
        auto lease = park.take();
        if (!lease.view().valid()) continue;
        std::printf("INFO via_class frame=%d seq=%llu stride=%u\n", seen,
                    static_cast<unsigned long long>(lease.view().sequence), lease.view().stride);
        std::fflush(stdout);
        ++seen;
    }
    const auto stats = source->stats();
    std::printf("RESULT via_class frames=%d capture=%llu timeouts=%llu exhausted=%llu dropped=%llu errors=%llu\n",
                seen, static_cast<unsigned long long>(stats.frames),
                static_cast<unsigned long long>(stats.timeouts),
                static_cast<unsigned long long>(stats.exhausted),
                static_cast<unsigned long long>(stats.dropped),
                static_cast<unsigned long long>(stats.errors));
    const auto stopped = source->stop();
    std::printf("RESULT via_class stop=%d\n", stopped ? 0 : 1);
    return seen > 0 ? 0 : 1;
}

void step(const char* name, const char* phase) noexcept {
    std::printf("STEP %s %s\n", name, phase);
    std::fflush(stdout);
}

void result(const char* name, long rc) noexcept {
    std::printf("STEP %s rc=%ld\n", name, rc);
    std::fflush(stdout);
}

/* 相机 EN：GPIO2，高有效。板级接线见 SDK boards/k230d_rtos_dart_v1/SC132GS.md。 */
constexpr int kCameraEnablePin = 2;

int pre_enable_camera(int wait_ms) noexcept {
    step("pre_enable", "begin");
    fpioa_func_t func{};
    if (drv_fpioa_get_pin_func(kCameraEnablePin, &func) != 0)
        std::printf("INFO pre_enable fpioa_read_failed pin=%d\n", kCameraEnablePin);
    else
        std::printf("INFO pre_enable pin=%d current_func=%d\n", kCameraEnablePin, static_cast<int>(func));
    long rc = drv_fpioa_set_pin_func(kCameraEnablePin, GPIO2);
    result("fpioa_set_gpio2", rc);
    if (rc != 0) return -1;
    drv_gpio_inst_t* gpio = nullptr;
    rc = drv_gpio_inst_create(kCameraEnablePin, &gpio);
    result("gpio_create", rc);
    if (rc != 0 || gpio == nullptr) return -1;
    rc = drv_gpio_mode_set(gpio, GPIO_DM_OUTPUT);
    result("gpio_mode_output", rc);
    rc = drv_gpio_value_set(gpio, GPIO_PV_HIGH);
    result("gpio_set_high", rc);
    const auto value = drv_gpio_value_get(gpio);
    std::printf("INFO pre_enable value_now=%d wait_ms=%d\n", static_cast<int>(value), wait_ms);
    std::fflush(stdout);
    if (wait_ms > 0) ::usleep(static_cast<useconds_t>(wait_ms) * 1000U);
    /* GPIO 实例不销毁：销毁可能把引脚改回输入，反而撤掉 EN。 */
    return 0;
}

/* 提前退出也必须把已经拿到的资源放回去，否则同一次开机里下一次探测会撞上
 * "VB 已初始化 / 设备已被占用"。顺序与获取顺序相反。 */
struct Cleanup {
    bool streaming = false;
    bool initialized = false;
    bool vb = false;
    bool two_d_started = false;
    bool two_d_created = false;
    bool two_d_pool = false;
    k_u32 channel = 0;
    k_s32 pool_id = -1;
    k_u32 block_bytes = 0;
    void* mappings[4] = {nullptr, nullptr, nullptr, nullptr};
};

int finish(Cleanup& state, const char* stage) noexcept {
    long rc = 0;
    if (state.two_d_started) {
        step("teardown", "2d_stop");
        rc = kd_mpi_nonai_2d_stop_chn(state.channel);
        result("2d_stop_chn", rc);
        state.two_d_started = false;
    }
    for (auto*& mapping : state.mappings) {
        if (mapping != nullptr) {
            (void)kd_mpi_sys_munmap(mapping, state.block_bytes);
            mapping = nullptr;
        }
    }
    if (state.two_d_created) {
        step("teardown", "2d_destroy");
        rc = kd_mpi_nonai_2d_destroy_chn(state.channel);
        result("2d_destroy_chn", rc);
        rc = kd_mpi_nonai_2d_release_chn(state.channel);
        result("2d_release_chn", rc);
        state.two_d_created = false;
        state.channel = 0;
    }
    if (state.two_d_pool) {
        step("teardown", "2d_pool");
        rc = kd_mpi_vb_destory_pool(static_cast<k_u32>(state.pool_id));
        result("2d_destroy_pool", rc);
        state.two_d_pool = false;
        state.pool_id = -1;
    }
    if (state.streaming) {
        step("teardown", "stop_stream");
        rc = kd_mpi_vicap_stop_stream(kDev);
        result("stop_stream", rc);
        state.streaming = false;
    }
    if (state.initialized) {
        step("teardown", "vicap_deinit");
        rc = kd_mpi_vicap_deinit(kDev);
        result("vicap_deinit", rc);
        state.initialized = false;
    }
    if (state.vb) {
        step("teardown", "vb_exit");
        rc = kd_mpi_vb_exit();
        result("vb_exit", rc);
        state.vb = false;
    }
    std::printf("RESULT stage=%s\n", stage);
    return rc == 0 ? 0 : 1;
}

int rank(const char* name) noexcept {
    if (std::strcmp(name, "vb") == 0) return 1;
    if (std::strcmp(name, "probe") == 0) return 2;
    if (std::strcmp(name, "dev") == 0) return 3;
    if (std::strcmp(name, "chn") == 0) return 4;
    if (std::strcmp(name, "init") == 0) return 5;
    if (std::strcmp(name, "sensor") == 0) return 6;
    if (std::strcmp(name, "start") == 0) return 7;
    if (std::strcmp(name, "frame") == 0) return 8;
    if (std::strcmp(name, "2d_start") == 0) return 9;
    if (std::strcmp(name, "2d_convert") == 0) return 10;
    if (std::strcmp(name, "teardown") == 0) return 11;
    return -1;
}

std::uint32_t align_up(std::uint64_t bytes, std::uint32_t alignment) noexcept {
    return static_cast<std::uint32_t>((bytes + alignment - 1U) & ~static_cast<std::uint64_t>(alignment - 1U));
}

void parse(const char* text, std::uint32_t& width, std::uint32_t& height) noexcept {
    unsigned w = 0, h = 0;
    if (std::sscanf(text, "%ux%u", &w, &h) == 2) {
        width = w;
        height = h;
    }
}

} // namespace

int main(int argc, char** argv) {
    Options options{};
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg{argv[i]};
        if (arg == "--until" && i + 1 < argc) {
            options.until = argv[++i];
        } else if (arg == "--out" && i + 1 < argc) {
            parse(argv[++i], options.out_width, options.out_height);
        } else if (arg == "--format" && i + 1 < argc) {
            options.yuv = std::strcmp(argv[++i], "yuv420") == 0;
        } else if (arg == "--variant" && i + 1 < argc) {
            options.sdk_variant = std::strcmp(argv[++i], "sdk") == 0;
        } else if (arg == "--pre-enable-ms" && i + 1 < argc) {
            options.pre_enable_ms = std::atoi(argv[++i]);
        } else if (arg == "--skip-camera") {
            options.skip_camera = true;
        } else if (arg == "--pool-mode" && i + 1 < argc) {
            options.pool_nocache = std::strcmp(argv[++i], "nocache") == 0;
        } else if (arg == "--prealloc-mb" && i + 1 < argc) {
            options.prealloc_mb = std::atoi(argv[++i]);
        } else if (arg == "--via-class") {
            options.via_class = true;
        } else if (arg == "--preflight") {
            options.preflight = true;
        } else if (arg == "-h" || arg == "--help") {
            std::printf(
                "usage: camera_bringup [--until vb|probe|dev|chn|init|sensor|start|frame|teardown]\n"
                "                      [--out WxH] [--format rgb888|yuv420] [--variant old|sdk]\n");
            return 0;
        } else {
            std::printf("LEVEL=ERROR op=parse arg=%s\n", argv[i]);
            return 2;
        }
    }
    const int last = rank(options.until);
    if (last < 0) {
        std::printf("LEVEL=ERROR op=args until=%s\n", options.until);
        return 2;
    }
    std::printf("INFO stage=start dev=%s out=%ux%u format=%s variant=%s until=%s\n", kDevName,
                options.out_width, options.out_height, options.yuv ? "yuv420" : "rgb888",
                options.sdk_variant ? "sdk" : "old", options.until);

    std::vector<std::byte*> preallocated;
    if (options.prealloc_mb > 0) {
        step("prealloc", "begin");
        const std::size_t total = static_cast<std::size_t>(options.prealloc_mb) * 1024U * 1024U;
        constexpr std::size_t kChunk = 4U * 1024U * 1024U;
        for (std::size_t done = 0; done < total; done += kChunk) {
            auto* block = new (std::nothrow) std::byte[kChunk];
            if (block == nullptr) {
                std::printf("LEVEL=ERROR prealloc failed at %zu bytes\n", done);
                break;
            }
            for (std::size_t offset = 0; offset < kChunk; offset += 4096U) block[offset] = std::byte{1};
            preallocated.push_back(block);
        }
        std::printf("INFO prealloc blocks=%zu bytes=%zu\n", preallocated.size(),
                    preallocated.size() * kChunk);
        std::fflush(stdout);
    }

    if (options.preflight) {
        step("preflight", "memory");
        dart::platform::MemoryInfo info{};
        const bool ok = dart::platform::query_memory(info);
        std::printf("INFO preflight memory ok=%d page_total=%llu page_free=%llu heap_free=%llu\n",
                    ok ? 1 : 0, static_cast<unsigned long long>(info.page_total_bytes),
                    static_cast<unsigned long long>(info.page_free_bytes),
                    static_cast<unsigned long long>(info.heap_free_bytes));
        struct statvfs storage {};
        const int rc_stat = ::statvfs("/data", &storage);
        std::printf("INFO preflight statvfs rc=%d\n", rc_stat);
        std::fflush(stdout);
    }

    if (options.via_class)
        return run_via_class(options.prealloc_mb > 0 ? options.prealloc_mb : 5);

    if (options.pre_enable_ms > 0) {
        if (pre_enable_camera(options.pre_enable_ms) != 0) {
            std::printf("RESULT stage=failed_pre_enable\n");
            return 1;
        }
    }

    /* ---------------------------------------------------------------- vb */
    step("vb", "begin");
    k_vb_config vb{};
    vb.max_pool_cnt = 64;
    long rc = kd_mpi_vb_set_config(&vb);
    result("vb_set_config", rc);
    if (rc != 0) return 1;
    rc = kd_mpi_vb_init();
    result("vb_init", rc);
    if (rc != 0) return 1;
    /* 到这里 VB 已初始化：后面的失败都必须走 teardown 才能干净退出。 */
    Cleanup state{};
    state.vb = true;

    if (options.skip_camera) {
        /* 只验证 VB + 2D：把相机整段跳过，用零初始化的一份空几何跑 2D 阶段。
         * 这样即使相机驱动状态已坏，也能单独判断 2D/VB 通路。 */
    } else {
    /* ------------------------------------------------------------- probe */
    step("probe", "begin");
    k_vicap_probe_config probe{};
#ifdef CONFIG_MPP_SENSOR_DEFAULT_CSI
    probe.csi_num = CONFIG_MPP_SENSOR_DEFAULT_CSI;
#else
    probe.csi_num = 0;
#endif
    probe.width = 1080;
    probe.height = 1280;
    probe.fps = 120;
    probe.mirror = 0;
    k_vicap_sensor_info sensor{};
    rc = kd_mpi_sensor_adapt_get(&probe, &sensor);
    result("adaptive_get", rc);
    std::printf(
        "INFO probe csi=%d name=%s type=%d size=%ux%u fps=%u hdr=%d dtype=%d csi_num=%d lanes=%d\n",
        probe.csi_num, sensor.sensor_name == nullptr ? "(null)" : sensor.sensor_name,
        static_cast<int>(sensor.sensor_type), sensor.width, sensor.height, sensor.fps,
        static_cast<int>(sensor.hdr_mode), static_cast<int>(sensor.data_type), sensor.csi_num,
        sensor.mipi_lanes);
    std::fflush(stdout);
    if (rc != 0) return finish(state, "failed_probe");
    if (last < 2) return finish(state, "stop_after_probe");
    step("probe", "get_sensor_info");
    rc = kd_mpi_vicap_get_sensor_info(sensor.sensor_type, &sensor);
    result("get_sensor_info", rc);
    std::printf("INFO sensor size=%ux%u fps=%u dtype=%d lanes=%d\n", sensor.width, sensor.height,
                sensor.fps, static_cast<int>(sensor.data_type), sensor.mipi_lanes);
    std::fflush(stdout);

    /* --------------------------------------------------------------- dev */
    step("dev", "begin");
    k_vicap_dev_attr dev{};
    dev.acq_win.width = 1080;
    dev.acq_win.height = 1280;
    dev.mode = VICAP_WORK_ONLINE_MODE;
    dev.dev_enable = K_TRUE;
    dev.input_type = VICAP_INPUT_TYPE_SENSOR;
    if (options.sdk_variant) {
        dev.buffer_num = 6;
        dev.buffer_size = align_up(1080ULL * 1280ULL * 2U, 4096U);
    } else {
        dev.buffer_num = 0;
        dev.buffer_size = 0;
    }
    dev.buffer_pool_id = VB_INVALID_POOLID;
    dev.dw_enable = K_FALSE;
    dev.cpature_frame = 0;
    dev.mirror = VICAP_MIRROR_NONE;
    dev.sensor_info = sensor;
    dev.pipe_ctrl.data = 0xFFFFFFFFU;
    dev.pipe_ctrl.bits.ae_enable = 0;
    dev.pipe_ctrl.bits.af_enable = 0;
    dev.pipe_ctrl.bits.ahdr_enable = 0;
    dev.pipe_ctrl.bits.awb_enable = 0;
    dev.pipe_ctrl.bits.wb_enable = 0;
    dev.pipe_ctrl.bits.dnr3_enable = 0;
    std::printf(
        "INFO dev acq=%ux%u mode=%d enable=%d in=%d buf=%u/%u pipe=0x%08x "
        "sensor(type=%d size=%ux%u fps=%u dtype=%d csi=%d lanes=%d)\n",
        dev.acq_win.width, dev.acq_win.height, static_cast<int>(dev.mode),
        static_cast<int>(dev.dev_enable), static_cast<int>(dev.input_type), dev.buffer_num,
        dev.buffer_size, dev.pipe_ctrl.data, static_cast<int>(dev.sensor_info.sensor_type),
        dev.sensor_info.width, dev.sensor_info.height, dev.sensor_info.fps,
        static_cast<int>(dev.sensor_info.data_type), dev.sensor_info.csi_num,
        dev.sensor_info.mipi_lanes);
    std::fflush(stdout);
    rc = kd_mpi_vicap_set_dev_attr(kDev, dev);
    result("set_dev_attr", rc);
    if (rc != 0) return finish(state, "failed_dev");
    if (last < 3) return finish(state, "stop_after_dev");

    /* --------------------------------------------------------------- chn */
    step("chn", "begin");
    k_vicap_chn_attr chn{};
    chn.out_win.width = options.out_width;
    chn.out_win.height = options.out_height;
    chn.crop_win = dev.acq_win;
    chn.scale_win = chn.out_win;
    chn.crop_enable = K_FALSE;
    chn.scale_enable = (options.out_width != dev.acq_win.width
                        || options.out_height != dev.acq_win.height) ? K_TRUE : K_FALSE;
    chn.chn_enable = K_TRUE;
    chn.pix_format = options.yuv ? PIXEL_FORMAT_YUV_SEMIPLANAR_420 : PIXEL_FORMAT_RGB_888;
    chn.buffer_num = 4;
    chn.buffer_size = align_up(
        options.yuv ? static_cast<std::uint64_t>(options.out_width) * options.out_height * 3U / 2U
                    : static_cast<std::uint64_t>(options.out_width) * options.out_height * 3U,
        4096U);
    chn.buffer_pool_id = VB_INVALID_POOLID;
    chn.alignment = 12;
    chn.fps = 0;
    std::printf(
        "INFO chn out=%ux%u crop=%ux%u@%u,%u scale=%ux%u fmt=%d crop_en=%d scale_en=%d en=%d "
        "buf=%u/%u align=%u fps=%u\n",
        chn.out_win.width, chn.out_win.height, chn.crop_win.width, chn.crop_win.height,
        chn.crop_win.h_start, chn.crop_win.v_start, chn.scale_win.width, chn.scale_win.height,
        static_cast<int>(chn.pix_format), static_cast<int>(chn.crop_enable),
        static_cast<int>(chn.scale_enable), static_cast<int>(chn.chn_enable), chn.buffer_num,
        chn.buffer_size, chn.alignment, chn.fps);
    std::fflush(stdout);
    rc = kd_mpi_vicap_set_chn_attr(kDev, kChn, chn);
    result("set_chn_attr", rc);
    if (rc != 0) return finish(state, "failed_chn");
    if (last < 4) return finish(state, "stop_after_chn");

    /* -------------------------------------------------------------- init */
    step("init", "begin");
    rc = kd_mpi_vicap_init(kDev);
    result("vicap_init", rc);
    if (rc != 0) return finish(state, "failed_init");
    state.initialized = true;
    if (last < 5) return finish(state, "stop_after_init");

    /* ------------------------------------------------------------ sensor */
    step("sensor", "begin");
    k_vicap_sensor_attr sensor_attr{};
    sensor_attr.dev_num = kDev;
    sensor_attr.chn_num = kChn;
    rc = kd_mpi_vicap_get_sensor_fd(&sensor_attr);
    result("get_sensor_fd", rc);
    std::printf("INFO sensor fd=%d\n", sensor_attr.sensor_fd);
    std::fflush(stdout);
    if (rc != 0 || sensor_attr.sensor_fd < 0) return finish(state, "failed_sensor_fd");
    k_sensor_mode mode{};
    step("sensor", "mode_get");
    rc = kd_mpi_sensor_mode_get(sensor_attr.sensor_fd, &mode);
    result("sensor_mode_get", rc);
    std::printf(
        "INFO sensor_mode index=%d fps=%u bit_width=%u one_line_exp_time=%.6f max_int_line=%u "
        "hdr=%d size=%ux%u mipi_csi_id=%d lanes=%d dtype=%d\n",
        static_cast<int>(mode.index), mode.fps, mode.bit_width, mode.ae_info.one_line_exp_time,
        mode.ae_info.max_integraion_line, static_cast<int>(mode.hdr_mode), mode.size.width,
        mode.size.height, static_cast<int>(mode.mipi_info.csi_id), mode.mipi_info.mipi_lanes,
        static_cast<int>(mode.mipi_info.data_type));
    std::fflush(stdout);
    if (last < 6) return finish(state, "stop_after_sensor");

    } /* end !skip_camera */

    /* --------------------------------------------------------------- 2D */
    const std::uint32_t block_bytes = align_up(1088ULL * 2ULL * 1280ULL, 4096U);
    step("2d_req", "begin");
    k_u32 channel = 0;
    rc = kd_mpi_nonai_2d_request_chn(&channel);
    result("2d_request_chn", rc);
    if (rc != 0) return finish(state, "failed_2d_req");
    state.channel = channel;
    state.block_bytes = block_bytes;

    step("2d_pool", "begin");
    k_vb_pool_config pool{};
    pool.blk_size = block_bytes;
    pool.blk_cnt = 4;
    pool.mode = options.pool_nocache ? VB_REMAP_MODE_NOCACHE : VB_REMAP_MODE_CACHED;
    const k_s32 pool_id = kd_mpi_vb_create_pool(&pool);
    result("2d_create_pool", pool_id);
    if (pool_id < 0) return finish(state, "failed_2d_pool");
    state.pool_id = pool_id;
    state.two_d_pool = true;
    std::printf("INFO pool id=%d blk_size=%u blk_cnt=4 mode=%s\n", static_cast<int>(pool_id),
                block_bytes, options.pool_nocache ? "nocache" : "cached");
    std::fflush(stdout);

    step("2d_attach", "begin");
    rc = kd_mpi_nonai_2d_attach_vb_pool(channel, static_cast<k_u32>(pool_id));
    result("2d_attach_pool", rc);
    if (rc != 0) return finish(state, "failed_2d_attach");

    /* 驱动要求 attach 在 create_chn 之前。 */
    step("2d_chn", "begin");
    k_nonai_2d_chn_attr attr{};
    attr.dst_fmt = PIXEL_FORMAT_RGB_565;
    attr.mode = K_NONAI_2D_CALC_MODE_CSC;
    rc = kd_mpi_nonai_2d_create_chn(channel, &attr);
    result("2d_create_chn", rc);
    if (rc != 0) return finish(state, "failed_2d_chn");
    state.two_d_created = true;

    for (std::uint32_t i = 0; i < 4U; ++i) {
        step("2d_map", "begin");
        const k_vb_blk_handle block = (static_cast<k_u32>(pool_id) << 16U) | i;
        const std::uint64_t physical = kd_mpi_vb_handle_to_phyaddr(block);
        void* address = nullptr;
        if (physical != 0)
            address = kd_mpi_sys_mmap_cached(physical, block_bytes);
        std::printf("INFO 2d_map index=%u handle=%x phys=%llx addr=%p\n", i,
                    static_cast<unsigned>(block), static_cast<unsigned long long>(physical), address);
        std::fflush(stdout);
        if (address == nullptr) return finish(state, "failed_2d_map");
        state.mappings[i] = address;
    }

    step("2d_start", "begin");
    rc = kd_mpi_nonai_2d_start_chn(channel);
    result("2d_start_chn", rc);
    if (rc != 0) return finish(state, "failed_2d_start");
    state.two_d_started = true;
    if (options.skip_camera) return finish(state, "2d_only_done");
    if (last < 9) return finish(state, "stop_after_2d_start");

    /* 开流放到 2D 就绪之后：与应用（FrameOwner::initialize）的失败回滚顺序一致。 */
    step("start", "begin");
    rc = kd_mpi_vicap_start_stream(kDev);
    result("start_stream", rc);
    if (rc != 0) return finish(state, "failed_start");
    state.streaming = true;
    if (last < 7) return finish(state, "stop_after_start");

    step("frame", "begin");
    k_video_frame_info info{};
    rc = kd_mpi_vicap_dump_frame(kDev, kChn, VICAP_DUMP_YUV, &info, 1000);
    result("dump_frame", rc);
    if (rc == 0) {
        std::printf(
            "INFO frame width=%u height=%u stride0=%u fmt=%d phys0=%llx pts=%llu pool=%u\n",
            info.v_frame.width, info.v_frame.height, info.v_frame.stride[0],
            static_cast<int>(info.v_frame.pixel_format),
            static_cast<unsigned long long>(info.v_frame.phys_addr[0]),
            static_cast<unsigned long long>(info.v_frame.pts), info.pool_id);
        std::fflush(stdout);
        rc = kd_mpi_vicap_dump_release(kDev, kChn, &info);
        result("dump_release", rc);
    }
    if (last < 8) return finish(state, "stop_after_frame");

    /* 真实转换：VICAP 出一帧 → 送 2D → 取回 RGB565。 */
    step("2d_convert", "begin");
    k_video_frame_info raw{};
    rc = kd_mpi_vicap_dump_frame(kDev, kChn, VICAP_DUMP_YUV, &raw, 1000);
    result("convert_dump", rc);
    if (rc != 0) return finish(state, "failed_convert_dump");
    rc = kd_mpi_nonai_2d_send_frame(channel, &raw, 1000);
    result("convert_send", rc);
    if (rc != 0) {
        (void)kd_mpi_vicap_dump_release(kDev, kChn, &raw);
        return finish(state, "failed_convert_send");
    }
    (void)kd_mpi_vicap_dump_release(kDev, kChn, &raw);
    k_video_frame_info out{};
    rc = kd_mpi_nonai_2d_get_frame(channel, &out, 1000);
    result("convert_get", rc);
    if (rc != 0) return finish(state, "failed_convert_get");
    std::printf("INFO converted width=%u height=%u stride0=%u fmt=%d phys0=%llx\n",
                out.v_frame.width, out.v_frame.height, out.v_frame.stride[0],
                static_cast<int>(out.v_frame.pixel_format),
                static_cast<unsigned long long>(out.v_frame.phys_addr[0]));
    std::fflush(stdout);
    rc = kd_mpi_nonai_2d_release_frame(channel, &out);
    result("convert_release", rc);
    if (last < 10) return finish(state, "stop_after_2d_convert");

    /* ---------------------------------------------------------- teardown */
    step("teardown", "begin");
    return finish(state, "done");
}
