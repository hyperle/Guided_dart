#pragma once

#include <algorithm>
#include <cstdarg>
#include <chrono>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <expected>
#include <thread>
#include <utility>

#include "camera/interface.hpp"

#include <fcntl.h>
#include <unistd.h>

#include "k_vb_comm.h"
#include "mpi_sensor_api.h"
#include "mpi_sys_api.h"
#include "mpi_vb_api.h"
#include "mpi_vicap_api.h"

namespace dart::camera::k230 {

/* 相机 bring-up 的同步追踪：写文件而不是控制台。
 * 起因：驱动出错时会以极高频率往控制台打印，用户态对 stderr 的写入会被一起堵住，
 * 于是"返回码打印"看不到、现场看起来像挂死。写文件不受控制台流量影响。 */
inline void camera_trace(const char* format, ...) noexcept {
    const int fd = ::open("/data/app/camera_trace.log", O_WRONLY | O_CREAT | O_APPEND, 0666);
    if (fd < 0)
        return;
    char buffer[256];
    va_list args;
    va_start(args, format);
    const int length = std::vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    if (length > 0) {
        const auto size = static_cast<std::size_t>(std::min<int>(length, sizeof(buffer) - 1));
        (void)::write(fd, buffer, size);
    }
    (void)::close(fd);
}

/* SC132GS 原生模式。几何在编译期固定：ISP 不缩放、不裁剪，
 * 因此 acq_win == out_win，pixel_aspect 为 1。 */
inline constexpr std::uint32_t kSensorWidth = 1080U;
inline constexpr std::uint32_t kSensorHeight = 1280U;
inline constexpr std::uint32_t kSensorFps = 120U;
/* ISP 实际写行的跨度按 16 像素对齐（1080 → 1088，RGB888 每行 3264 字节），
 * 但**不要把对齐后的值传给 VICAP**：通道的 buffer_size 要按"未对齐的几何"
 * 申报，由内核自己调整到它想要的大小并回读（板端日志会打印
 * "chn0 adjusted buffer_size: old=... new=..."）。板上实测：直接传对齐后的
 * 0x3fc000 会让内核在创建通道缓冲池时空指针崩溃（__vb_create_pool），
 * 而传 1080*1280*3（=0x3f4800）由内核调整到 0x3fc000 后一切正常。
 *
 * 通道缓冲（kChannelBuffers 块）是**内核自己建的池**：板上实测（board_pool_probe，
 * 2026-11-30）`chn.buffer_pool_id` 被驱动忽略——传外部池时驱动仍另建一个同尺寸
 * 的池，帧全部落在内核池里，外部池白占 32.6 MB。因此本类不再建池，改为
 * "拿到帧的物理地址后惰性映射一次"，见 map_frame()。 */
inline constexpr std::uint32_t kPitchPixels = (kSensorWidth + 15U) & ~15U;
inline constexpr std::uint32_t kRgb888PitchBytes = kPitchPixels * 3U;
/* 通道块字节数：内核按对齐行宽申报的块大小，也是 mmap 的长度上界。 */
inline constexpr std::uint32_t kFrameBytes = kPitchPixels * 3U * kSensorHeight;
/* 通道块数 = "帧在途"的容量：识别线程手上的 + 录像手上的 + 驱动正在写的。
 * 一块 ≈ 4.18 MB（MMZ 69 MB 与用户页池里的主要项），每多一块就多 4.18 MB 的
 * 映射（用户页池实测只有 ~45.9 MB）。板上实测：4 块时相机交付只有 90 fps，
 * 因为识别线程平均要占住一块 7.4 ms，驱动没有足够可写的块。 */
inline constexpr std::uint32_t kChannelBuffers = 6U;

/* VICAP 交出的一帧。CPU 侧读像素要走 map_frame()：物理地址 → 缓存映射。 */
struct RawFrame {
    k_video_frame_info info{};
};

/* 进程内唯一的 VICAP 所有者。所有 kd_mpi_vicap_* 调用都只出现在本文件。
 *
 * 线程约定：create/start/dump/release/stop 由采集线程串行调用，内部不加锁；
 * create 与 stop 允许在装配线程上执行，但必须早于 / 晚于采集线程运行的时间窗。
 */
class Vicap {
public:
    /* 打开媒体缓冲子系统（VB）。VB 是进程级资源，必须在任何池被创建之前初始化；
     * 它由本类独占，但初始化时机要早于 2D 输出池的申请——板端结论：
     * 在 kd_mpi_vicap_init 之后再调用 kd_mpi_vb_create_pool 会在内核里空指针崩溃
     * （__vb_create_pool 里 g_vb_pools 已被释放），而"VB → 2D 池 → VICAP init"的顺序
     * 可以反复跑通。因此 VB 初始化从 create() 里拆出来单独暴露。 */
    static std::expected<void, Status> open_pools() {
        if (vb_initialized_)
            return {};
        /* 电源轨由 SDK 驱动在 vicap_init 里接管（见 enable_power_rail 的说明），
         * 这里只初始化媒体缓冲区。 */
        if (!enable_power_rail())
            return std::unexpected(Status{DART_E_HARDWARE, 0});
        k_vb_config vb{};
        vb.max_pool_cnt = 64;
        k_s32 configured = kd_mpi_vb_set_config(&vb);
        if (configured != 0) {
            /* VB 是内核级资源：上一个进程异常退出时它可能仍处于初始化状态
             * （板上实测：再来一次就是 native=-1610317806 / "VB is initialized!"）。
             * 本应用是唯一的相机使用者（单 payload 策略），所以这里显式回收一次再重试，
             * 让"崩溃后重启"不必整板断电。 */
            camera_trace("[camera] vb reclaim (set_config rc=%d)\n", static_cast<int>(configured));
            (void)kd_mpi_vb_exit();
            configured = kd_mpi_vb_set_config(&vb);
            if (configured != 0)
                return std::unexpected(hardware(configured));
        }
        const k_s32 started = kd_mpi_vb_init();
        if (started != 0) {
            (void)kd_mpi_vb_exit();
            return std::unexpected(hardware(started));
        }
        vb_initialized_ = true;
        return {};
    }

    /* 释放进程级 VB。只能由调用过 open_pools() 的装配层在相机彻底销毁后调用。 */
    static void close_pools() noexcept {
        if (vb_initialized_) {
            (void)kd_mpi_vb_exit();
            vb_initialized_ = false;
        }
    }

    /* 编译期决定的模式 → 显式探测一次（与 SDK sample 同序）。 */
    static std::expected<Vicap, Status> create() {
        if (device_open_)
            return std::unexpected(Status{DART_E_BUSY, 0});
        auto pools = open_pools();
        if (!pools)
            return std::unexpected(pools.error());

        /* 与已验证通过的板端探针（tests/hardware/board/camera_bringup.cpp）逐句对齐。 */
        k_vicap_probe_config probe{};
#ifdef CONFIG_MPP_SENSOR_DEFAULT_CSI
        probe.csi_num = CONFIG_MPP_SENSOR_DEFAULT_CSI;
#else
# error "K230 VICAP backend requires the SDK configured CSI port"
#endif
        probe.width = kSensorWidth;
        probe.height = kSensorHeight;
        probe.fps = kSensorFps;
        probe.mirror = 0;
        k_vicap_sensor_info sensor{};
        k_s32 rc = kd_mpi_sensor_adapt_get(&probe, &sensor);
        if (rc != 0) {
            close_pools();
            return std::unexpected(hardware(rc));
        }
        rc = kd_mpi_vicap_get_sensor_info(sensor.sensor_type, &sensor);
        if (rc != 0) {
            close_pools();
            return std::unexpected(hardware(rc));
        }

        Vicap self;
        self.sensor_type_ = sensor.sensor_type;

        k_vicap_dev_attr dev{};
        dev.acq_win.width = kSensorWidth;
        dev.acq_win.height = kSensorHeight;
        dev.mode = VICAP_WORK_ONLINE_MODE;
        dev.dev_enable = K_TRUE;
        dev.input_type = VICAP_INPUT_TYPE_SENSOR;
        dev.buffer_num = 0;
        dev.buffer_size = 0;
        dev.buffer_pool_id = VB_INVALID_POOLID;
        configure_pipe(&dev.pipe_ctrl);
        dev.dw_enable = K_FALSE;
        dev.cpature_frame = 0;
        dev.mirror = VICAP_MIRROR_NONE;
        dev.sensor_info = sensor;
        camera_trace("[camera] dev acq=%ux%u pipe=0x%08x\n", dev.acq_win.width,
                     dev.acq_win.height, dev.pipe_ctrl.data);
        /* 显式钉住 ISP 参数数据库的解析模式：官方文档
         * 《K230 VICAP SENSOR 参数分区参考》说明 `kd_mpi_vicap_set_database_parse_mode`
         * 默认 0 = xml/auto.json/manual.json，1 = 参数分区二进制（快速启动用）。
         * 这里显式设成 0 并记返回码：否则"到底读的是哪份参数"只能靠猜
         * （踩过一次：改了 /bin 的 manual.json 不生效，因为 ISP 只在**开机**时
         * 解析这些文件，且默认模式被改过时无从察觉）。 */
        rc = kd_mpi_vicap_set_database_parse_mode(VICAP_DEV_ID_0, VICAP_DATABASE_PARSE_XML_JSON);
        camera_trace("[camera] parse_mode=xml_json rc=%d\n", static_cast<int>(rc));
        trace_scene(sensor.database_name);
        rc = kd_mpi_vicap_set_dev_attr(VICAP_DEV_ID_0, dev);
        camera_trace("[camera] set_dev_attr rc=%d\n", static_cast<int>(rc));
        if (rc != 0) {
            close_pools();
            return std::unexpected(hardware(rc));
        }

        /* 通道缓冲由驱动自建（buffer_pool_id = VB_INVALID_POOLID）：板上实测外部池
         * 会被忽略、帧仍落在驱动池里（board_pool_probe）。buffer_size 按未对齐几何
         * 申报，由内核对齐到 1088 行宽并回读。 */
        k_vicap_chn_attr chn{};
        chn.out_win.width = kSensorWidth;
        chn.out_win.height = kSensorHeight;
        chn.crop_win = dev.acq_win;
        chn.scale_win = chn.out_win;
        chn.crop_enable = K_FALSE;
        chn.scale_enable = K_FALSE;
        chn.chn_enable = K_TRUE;
        chn.pix_format = PIXEL_FORMAT_RGB_888;
        chn.buffer_num = kChannelBuffers;
        chn.buffer_size = kSensorWidth * kSensorHeight * 3U;
        chn.buffer_pool_id = VB_INVALID_POOLID;
        chn.alignment = 12;
        chn.fps = 0;
        camera_trace("[camera] chn out=%ux%u buf=%u/%u\n", chn.out_win.width, chn.out_win.height,
                     chn.buffer_num, chn.buffer_size);
        rc = kd_mpi_vicap_set_chn_attr(VICAP_DEV_ID_0, VICAP_CHN_ID_0, chn);
        camera_trace("[camera] set_chn_attr rc=%d\n", static_cast<int>(rc));
        if (rc != 0) {
            close_pools();
            return std::unexpected(hardware(rc));
        }

        self.initialized_ = true;
        rc = kd_mpi_vicap_init(VICAP_DEV_ID_0);
        camera_trace("[camera] init rc=%d\n", static_cast<int>(rc));
        if (rc != 0) {
            (void)kd_mpi_vicap_deinit(VICAP_DEV_ID_0);
            self.initialized_ = false;
            close_pools();
            return std::unexpected(hardware(rc));
        }
        device_open_ = true;
        return self;
    }

    Vicap(Vicap&& other) noexcept
        : initialized_(std::exchange(other.initialized_, false))
        , streaming_(std::exchange(other.streaming_, false))
        , sensor_fd_(std::exchange(other.sensor_fd_, -1))
        , sensor_type_(other.sensor_type_)
        , mapped_(other.mapped_)
        , mapped_count_(std::exchange(other.mapped_count_, 0U)) {
        other.mapped_ = {};
    }

    Vicap& operator=(Vicap&& other) noexcept {
        if (this == &other)
            return *this;
        destroy();
        initialized_ = std::exchange(other.initialized_, false);
        streaming_ = std::exchange(other.streaming_, false);
        sensor_fd_ = std::exchange(other.sensor_fd_, -1);
        sensor_type_ = other.sensor_type_;
        mapped_ = other.mapped_;
        mapped_count_ = std::exchange(other.mapped_count_, 0U);
        other.mapped_ = {};
        return *this;
    }

    Vicap(const Vicap&) = delete;
    Vicap& operator=(const Vicap&) = delete;
    ~Vicap() { destroy(); }

    /* 取传感器 fd。init 之后即可用，不需要先开流：这样曝光/增益配置可以排在
     * 开流之前，任何一步失败都在"未开流"状态下回滚，不会留下一边出帧一边拆 VB
     * 的坏状态（板上实测那样会把整块板子拖到刷屏死机）。 */
    std::expected<void, Status> acquire_sensor_fd() {
        if (!initialized_)
            return std::unexpected(Status{DART_E_STATE, 0});
        if (sensor_fd_ >= 0)
            return {};
        k_vicap_sensor_attr sensor_attr{};
        sensor_attr.dev_num = VICAP_DEV_ID_0;
        sensor_attr.chn_num = VICAP_CHN_ID_0;
        const k_s32 rc = kd_mpi_vicap_get_sensor_fd(&sensor_attr);
        if (rc != 0)
            return std::unexpected(hardware(rc));
        if (sensor_attr.sensor_fd < 0)
            return std::unexpected(Status{DART_E_STATE, sensor_attr.sensor_fd});
        sensor_fd_ = sensor_attr.sensor_fd;
        return {};
    }

    std::expected<void, Status> start() {
        if (!initialized_ || streaming_)
            return std::unexpected(Status{DART_E_STATE, 0});
        camera_trace("[camera] start_stream begin\n");
        const k_s32 rc = kd_mpi_vicap_start_stream(VICAP_DEV_ID_0);
        camera_trace("[camera] start_stream rc=%d\n", static_cast<int>(rc));
        if (rc != 0)
            return std::unexpected(hardware(rc));
        streaming_ = true;
        return {};
    }

    /* 有界取帧：预算内没有帧返回 DART_E_TIMEOUT。 */
    std::expected<RawFrame, Status> dump(std::chrono::milliseconds budget) {
        if (!streaming_)
            return std::unexpected(Status{DART_E_STATE, 0});
        RawFrame frame{};
        /* 与 SDK sample_vicap_sensor 对 RGB888 通道一致：RAW dump。 */
        const k_s32 rc = kd_mpi_vicap_dump_frame(
            VICAP_DEV_ID_0, VICAP_CHN_ID_0, VICAP_DUMP_RAW, &frame.info,
            static_cast<k_s32>(budget.count()));
        if (rc == K_ERR_VICAP_BUF_EMPTY || rc == K_ERR_VICAP_NOTREADY)
            return std::unexpected(Status{DART_E_TIMEOUT, rc});
        if (rc != 0)
            return std::unexpected(hardware(rc));
        return frame;
    }

    std::expected<void, Status> release(const RawFrame& frame) {
        const k_s32 rc =
            kd_mpi_vicap_dump_release(VICAP_DEV_ID_0, VICAP_CHN_ID_0, &frame.info);
        return rc == 0 ? std::expected<void, Status>{} : std::unexpected(hardware(rc));
    }

    std::expected<void, Status> stop() {
        if (!streaming_)
            return {};
        const k_s32 rc = kd_mpi_vicap_stop_stream(VICAP_DEV_ID_0);
        if (rc != 0)
            return std::unexpected(hardware(rc));
        streaming_ = false;
        sensor_fd_ = -1;
        return {};
    }

    /* 传感器文件描述符：VICAP 初始化 ISP 时才创建，曝光/增益经它下发。 */
    int sensor_fd() const noexcept { return sensor_fd_; }
    /* 停流失败导致拆解被放弃时为 true：此时 VB 仍处于初始化状态，本进程内
     * 不应再尝试 create()。 */
    static bool teardown_aborted() noexcept { return teardown_aborted_; }
    k_vicap_sensor_type sensor_type() const noexcept { return sensor_type_; }
    std::uint32_t frame_bytes() const noexcept { return kFrameBytes; }

    /* 把 dump 帧的物理地址映射成 CPU 可读地址，并按需失效数据缓存。
     *
     * 通道缓冲归驱动所有，本对象不持有池：因此每个新出现的块物理地址第一次
     * 出现时才 mmap 一次（块数 ≤ kChannelBuffers，最多 4 次），之后一直复用，
     * 热路径上只有一次线性查找 + 一次 dcache 失效。
     *
     * 为什么要失效：映射是 cached 的，DMA 写进来的像素不会进 CPU 缓存；
     * 不失效就会读到上一帧甚至更早的陈旧内容（板上表现是"画面灰住/不更新"）。
     * 只失效这一帧的整块（4.18 MB ≈ 130k cache line），实测约几十微秒。
     */
    const std::byte* map_frame(std::uint64_t physical) noexcept {
        Mapped* entry = nullptr;
        for (std::uint32_t i = 0; i < mapped_count_; ++i) {
            if (mapped_[i].physical == physical) {
                entry = &mapped_[i];
                break;
            }
        }
        if (entry == nullptr) {
            if (mapped_count_ >= kChannelBuffers) {
                camera_trace("[camera] too many channel blocks physi=0x%llx\n",
                             static_cast<unsigned long long>(physical));
                return nullptr;
            }
            void* address = kd_mpi_sys_mmap_cached(physical, kFrameBytes);
            const int cached_errno = errno;
            if (address == nullptr || address == reinterpret_cast<void*>(-1))
                address = kd_mpi_sys_mmap(physical, kFrameBytes);
            if (address == nullptr || address == reinterpret_cast<void*>(-1)) {
                camera_trace("[camera] map failed phys=0x%llx cached_errno=%d plain_errno=%d\n",
                             static_cast<unsigned long long>(physical), cached_errno, errno);
                return nullptr;
            }
            camera_trace("[camera] mapped phys=0x%llx at block=%u\n",
                         static_cast<unsigned long long>(physical), mapped_count_);
            entry = &mapped_[mapped_count_++];
            entry->physical = physical;
            entry->address = address;
        }
        /* 数据缓存失效按物理区间做，长度取整块：帧起点始终是块起点。 */
        if (kd_mpi_sys_mmz_invalidate_cache(physical, entry->address, kFrameBytes) != 0) {
            camera_trace("[camera] invalidate failed phys=0x%llx\n",
                         static_cast<unsigned long long>(physical));
        }
        return static_cast<const std::byte*>(entry->address);
    }

private:
    Vicap() = default;

    /* 相机电源轨：**不要在本仓库里操作 EN 引脚。**
     *
     * 板级事实：EN 是 GPIO2、高有效，同时给适配器的 3.3 V/1.8 V LDO 供电
     * （见 SDK boards/k230d_rtos_dart_v1/SC132GS.md）。但这条引脚由 SDK 的
     * SC132GS 驱动在 kd_mpi_vicap_init 的上电时序里独占驱动，并用
     * kd_pin_get_ddr()/kd_pin_read() 回读校验引脚状态。
     *
     * 板上实测：应用侧只要用 drv_fpioa/drv_gpio 配置过 GPIO2（哪怕只是拉高），
     * 驱动的引脚校验就会失败、传感器不上电，
     * kd_mpi_vicap_start_stream() 于是永久等待并持续刷 "VB not initialized"；
     * 不去碰 EN 的跑法每次都正常。所以电源一切交给驱动。
     */
    static bool enable_power_rail() noexcept { return true; }

    static Status hardware(int native) noexcept { return Status{DART_E_HARDWARE, native}; }

    /* 把 ISP 实际会用到的那份参数文件的关键值写进 trace：
     *   database_name —— 驱动给的文件路径（就是它被解析的那一份）
     *   Bls           —— 黑电平 [r,gr,gb,b]
     *   CManualWb     —— 手动白平衡增益 [R,Gr,Gb,B]
     * 只做最小字符串扫描，不引 JSON 依赖。板上实测（2026-11-30）：
     * 改这份文件的 CManualWb 并**重启**后，画面通道比从 R/G=1.105 B/G=2.403
     * 变成 R/G=1.836 B/G=0.629，与改动方向一致 → 这份文件确实是生效的那份，
     * 但只在开机时加载。所以每次启动都把它记下来，避免再靠画面反推。 */
    static void trace_scene(const char* database_name) noexcept {
        if (database_name == nullptr) {
            camera_trace("[camera] scene database=<null>\n");
            return;
        }
        /* 驱动给的 `database_name` 是**不含扩展名的基名**（板上实测
         * "sc132gs-1080x1280"），VICAP 自己拼 `_manual.json` / `_auto.json` / `.xml`。
         * 因此这里也要自己拼，才能读到真正被解析的那几份。 */
        camera_trace("[camera] scene database=%s\n", database_name);
        char path[160];
        std::snprintf(path, sizeof(path), "/bin/%s_manual.json", database_name);
        trace_scene_file(path);
        std::snprintf(path, sizeof(path), "/bin/%s_auto.json", database_name);
        trace_auto_enabled(path);
    }

    static void trace_auto_enabled(const char* path) noexcept {
        const int fd = ::open(path, O_RDONLY);
        if (fd < 0) {
            camera_trace("[camera] scene %s=missing\n", path);
            return;
        }
        (void)::close(fd);
        camera_trace("[camera] scene auto_file=%s present=1\n", path);
    }

    static void trace_scene_file(const char* path) noexcept {
        const int fd = ::open(path, O_RDONLY);
        if (fd < 0) {
            camera_trace("[camera] scene %s=missing errno=%d\n", path, errno);
            return;
        }
        /* 分块扫描：线程栈只有十几 KiB，把整个文件读进栈上缓冲会把栈打穿
         * （板上实测：64 KiB 栈缓冲让 read 直接返回 -1）。块间留 160 字节重叠，
         * 保证跨块的关键字也能完整取到。 */
        constexpr std::size_t kChunk = 4096U;
        constexpr std::size_t kOverlap = 160U;
        char chunk[kChunk + kOverlap + 1];
        std::size_t carry_bytes = 0;
        bool manual_found = false, bls_found = false;
        for (;;) {
            const auto read_bytes = ::read(fd, chunk + carry_bytes, kChunk);
            if (read_bytes <= 0)
                break;
            const std::size_t total = carry_bytes + static_cast<std::size_t>(read_bytes);
            chunk[total] = '\0';
            if (!manual_found && trace_float_array(chunk, "CManualWb", "gain"))
                manual_found = true;
            if (!bls_found && trace_float_array(chunk, "Bls", "bls"))
                bls_found = true;
            if (manual_found && bls_found)
                break;
            carry_bytes = total < kOverlap ? total : kOverlap;
            std::memmove(chunk, chunk + total - carry_bytes, carry_bytes);
            if (carry_bytes == total)
                break; /* 文件小于一块且没匹配到：不会再有新内容 */
        }
        (void)::close(fd);
        camera_trace("[camera] scene manual_file=%s present=1\n", path);
        if (!manual_found)
            camera_trace("[camera] scene CManualWb=missing\n");
        if (!bls_found)
            camera_trace("[camera] scene Bls=missing\n");
    }

    /* 在 text 里找 "<class>" 之后最近的 "<field>":[ ... ]，命中就记一行并返回 true。 */
    static bool trace_float_array(const char* text, const char* klass, const char* field) noexcept {
        const char* at = std::strstr(text, klass);
        if (at == nullptr)
            return false;
        const char* value = std::strstr(at, field);
        if (value == nullptr)
            return false;
        const char* begin = std::strchr(value, '[');
        const char* closing = begin == nullptr ? nullptr : std::strchr(begin, ']');
        if (begin == nullptr || closing == nullptr || closing - begin > 96)
            return false;
        char numbers[128];
        const std::size_t length = static_cast<std::size_t>(closing - begin + 1);
        std::memcpy(numbers, begin, length);
        numbers[length] = '\0';
        camera_trace("[camera] scene %s.%s=%s\n", klass, field, numbers);
        return true;
    }

    static std::uint32_t align_up(std::uint64_t bytes) noexcept {
        constexpr std::uint64_t kAlignment = 4096U;
        return static_cast<std::uint32_t>((bytes + kAlignment - 1U) & ~(kAlignment - 1U));
    }

    /* ISP 各处理块的使能。基线是 SDK sample_vicap_sensor：先全 1，再只关掉
     * 会让识别失去可复现性的块。
     *
     * 保留位（bit 28:31）必须是 1：重构时曾按"保留位清零更干净"改成逐位赋值，
     * 板端表现为 kd_mpi_vicap_init 在创建通道缓冲池时内核空指针崩溃
     * （__vb_create_pool）。这里整字写 1 再清位，不再推断保留位含义。
     *
     * **WB/AWB 必须关闭**：这两位打开后 ISP 改走 auto.json 的自适应参数，
     * manual.json 里标定好的固定增益 CManualWb 就被覆盖（K230 ISP 初始化配置指南：
     * "当模块自适应功能使能时，ISP 将按该模块自适应功能的设置进行运行"）。
     * 11-30 曾把这两位打开、画面确实回到中性，但那也证明自适应会顶掉标定值；
     * 白平衡只留一处真值（ISP 参数文件的 CManualWb，见 camera/README.md）。
     * AE 关闭：曝光由应用按固定值下发，阈值与亮度都可复现；
     * 3DNR 关闭：它会把历史帧混进运动目标。 */
    static void configure_pipe(k_vicap_isp_pipe_ctrl* pipe) noexcept {
        pipe->data = 0xFFFFFFFFU;
        pipe->bits.ae_enable = 0;
        pipe->bits.af_enable = 0;
        pipe->bits.ahdr_enable = 0;
        /* 固定增益生效的前提，理由见函数头。 */
        pipe->bits.awb_enable = 0;
        pipe->bits.wb_enable = 0;
        pipe->bits.dnr3_enable = 0;
    }

    /* 编译期决定的模式 → 显式探测一次，并要求返回值与请求完全一致。
     * 不做"探到什么算什么"，也不再纠正到别的模式。 */
    static std::expected<k_vicap_sensor_info, Status> probe_sensor() noexcept {
        k_vicap_probe_config probe{};
#ifdef CONFIG_MPP_SENSOR_DEFAULT_CSI
        probe.csi_num = CONFIG_MPP_SENSOR_DEFAULT_CSI;
#else
# error "K230 VICAP backend requires the SDK configured CSI port"
#endif
        probe.width = kSensorWidth;
        probe.height = kSensorHeight;
        probe.fps = kSensorFps;
        probe.mirror = 0;

        k_vicap_sensor_info sensor{};
        const k_s32 rc = kd_mpi_sensor_adapt_get(&probe, &sensor);
        if (rc != 0)
            return std::unexpected(hardware(rc));

        /* 只记录、不再拒绝：板上没有可靠的"型号/ID 对不上"判据，严格比较
         * 宽高/帧率/HDR/RAW10/CSI 反而会把可用配置挡在门外（用户已确认接线与型号）。
         * 几何差异由后续 set_dev_attr/set_chn_attr 的返回码暴露。 */
        return sensor;
    }

    void destroy() noexcept {
        /* 停流失败时不拆 VB/deinit：VB 被拆掉而 CSI 仍在出帧时，驱动会以每秒
         * 数百条的 "VB not initialized" 刷屏并把整块板子拖到 msh 都收不到命令
         * （板上实测，只能断电恢复）。这种状态下宁可泄漏一份 VB，也不要拆。
         * 判定失败用 teardown_aborted() 报告给调用方。 */
        if (streaming_) {
            const k_s32 stopped = kd_mpi_vicap_stop_stream(VICAP_DEV_ID_0);
            camera_trace("[camera] stop_stream rc=%d\n", static_cast<int>(stopped));
            if (stopped != 0) {
                teardown_aborted_ = true;
                return;
            }
            streaming_ = false;
            sensor_fd_ = -1;
        }
        if (initialized_) {
            (void)kd_mpi_vicap_deinit(VICAP_DEV_ID_0);
            initialized_ = false;
            device_open_ = false;
        }
        sensor_fd_ = -1;
        for (std::uint32_t i = 0; i < mapped_count_; ++i) {
            if (mapped_[i].address != nullptr)
                (void)kd_mpi_sys_munmap(mapped_[i].address, kFrameBytes);
            mapped_[i] = Mapped{};
        }
        mapped_count_ = 0;
        /* 注意：这里**不**动进程级的 VB。
         * Vicap 是值类型，create() 的返回值被移动后，那个"被移动过的临时对象"
         * 也会执行析构→destroy()；如果在这里无条件 vb_exit()，VB 会在建流之前
         * 就被拆掉，板端表现就是 kd_mpi_vicap_start_stream() 卡死并持续刷
         * "VB not initialized"。VB 的生死由持有 open_pools() 的装配层用
         * close_pools() 管理。 */
    }

    bool initialized_ = false;
    bool streaming_ = false;
    int sensor_fd_ = -1;
    k_vicap_sensor_type sensor_type_{};
    /* 通道块的物理地址 → CPU 映射，按需建立、进程内常驻（最多 kChannelBuffers 项）。 */
    struct Mapped {
        std::uint64_t physical = 0;
        void* address = nullptr;
    };
    std::array<Mapped, kChannelBuffers> mapped_{};
    std::uint32_t mapped_count_ = 0;
    /* VB 是进程级资源，由唯一的 VICAP 所有者负责初始化与退出。 */
    inline static bool vb_initialized_ = false;
    inline static bool teardown_aborted_ = false;
    inline static bool device_open_ = false;
};

} // namespace dart::camera::k230
