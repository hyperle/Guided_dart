#pragma once

#include <chrono>
#include <cstdint>
#include <expected>
#include <utility>

#include "camera/interface.hpp"

#include "k_vb_comm.h"
#include "mpi_sensor_api.h"
#include "mpi_vb_api.h"
#include "mpi_vicap_api.h"

namespace dart::camera::k230 {

/* SC132GS 原生模式。几何在编译期固定：ISP 不缩放、不裁剪，
 * 因此 acq_win == out_win，pixel_aspect 为 1。 */
inline constexpr std::uint32_t kSensorWidth = 1080U;
inline constexpr std::uint32_t kSensorHeight = 1280U;
inline constexpr std::uint32_t kSensorFps = 120U;
/* ISP 按 16 像素对齐写行：1080 → 1088，RGB888 行跨度 3264 字节。 */
inline constexpr std::uint32_t kPitchPixels = (kSensorWidth + 15U) & ~15U;
inline constexpr std::uint32_t kRgb888PitchBytes = kPitchPixels * 3U;
inline constexpr std::uint32_t kChannelBuffers = 4U;

/* VICAP 交出的一帧。只保留 SDK 的原样描述：像素经 DMA 物理地址交给 2D 引擎，
 * CPU 不读它，因此这里既不需要映射，也不需要 cache 失效。 */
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
    static std::expected<Vicap, Status> create() {
        if (vb_initialized_)
            return std::unexpected(Status{DART_E_BUSY, 0});

        k_vb_config vb{};
        vb.max_pool_cnt = 64;
        k_s32 rc = kd_mpi_vb_set_config(&vb);
        if (rc != 0)
            return std::unexpected(hardware(rc));
        rc = kd_mpi_vb_init();
        if (rc != 0) {
            (void)kd_mpi_vb_exit();
            return std::unexpected(hardware(rc));
        }
        vb_initialized_ = true;

        auto sensor = probe_sensor();
        if (!sensor) {
            (void)kd_mpi_vb_exit();
            vb_initialized_ = false;
            return std::unexpected(sensor.error());
        }

        Vicap self;
        self.sensor_type_ = sensor->sensor_type;

        k_vicap_dev_attr dev{};
        dev.acq_win.width = kSensorWidth;
        dev.acq_win.height = kSensorHeight;
        /* 在线模式：MIPI 直接进 ISP，RAW 不落 DDR。离线模式每帧要写回再读，
         * 板端实测会因此在 DDR 带宽上丢帧。 */
        dev.mode = VICAP_WORK_ONLINE_MODE;
        dev.input_type = VICAP_INPUT_TYPE_SENSOR;
        dev.dev_enable = K_TRUE;
        dev.buffer_num = 0;
        dev.buffer_size = 0;
        dev.buffer_pool_id = VB_INVALID_POOLID;
        configure_pipe(&dev.pipe_ctrl);
        dev.dw_enable = K_FALSE;
        dev.cpature_frame = 0;
        dev.mirror = VICAP_MIRROR_NONE;
        dev.sensor_info = *sensor;
        rc = kd_mpi_vicap_set_dev_attr(VICAP_DEV_ID_0, dev);
        if (rc != 0) {
            self.destroy();
            return std::unexpected(hardware(rc));
        }

        /* 不裁剪、不缩放：输出就是传感器原生几何，因此 acq_win == out_win。 */
        k_vicap_chn_attr channel{};
        channel.out_win.width = kSensorWidth;
        channel.out_win.height = kSensorHeight;
        channel.crop_enable = K_FALSE;
        channel.scale_enable = K_FALSE;
        channel.chn_enable = K_TRUE;
        channel.pix_format = PIXEL_FORMAT_RGB_888;
        channel.buffer_num = kChannelBuffers;
        channel.buffer_size = align_up(kRgb888PitchBytes * kSensorHeight);
        channel.buffer_pool_id = VB_INVALID_POOLID; /* 由 VICAP 自己建池 */
        channel.alignment = 12;                     /* 4096 字节对齐 */
        channel.fps = 0;
        rc = kd_mpi_vicap_set_chn_attr(VICAP_DEV_ID_0, VICAP_CHN_ID_0, channel);
        if (rc != 0) {
            self.destroy();
            return std::unexpected(hardware(rc));
        }

        /* 即使 init 失败也可能需要 deinit，所以先置位再回滚。 */
        self.initialized_ = true;
        rc = kd_mpi_vicap_init(VICAP_DEV_ID_0);
        if (rc != 0) {
            self.destroy();
            return std::unexpected(hardware(rc));
        }
        return self;
    }

    Vicap(Vicap&& other) noexcept
        : initialized_(std::exchange(other.initialized_, false))
        , streaming_(std::exchange(other.streaming_, false))
        , sensor_fd_(std::exchange(other.sensor_fd_, -1))
        , sensor_type_(other.sensor_type_) {}

    Vicap& operator=(Vicap&& other) noexcept {
        if (this == &other)
            return *this;
        destroy();
        initialized_ = std::exchange(other.initialized_, false);
        streaming_ = std::exchange(other.streaming_, false);
        sensor_fd_ = std::exchange(other.sensor_fd_, -1);
        sensor_type_ = other.sensor_type_;
        return *this;
    }

    Vicap(const Vicap&) = delete;
    Vicap& operator=(const Vicap&) = delete;
    ~Vicap() { destroy(); }

    std::expected<void, Status> start() {
        if (!initialized_ || streaming_)
            return std::unexpected(Status{DART_E_STATE, 0});

        k_vicap_sensor_attr sensor_attr{};
        sensor_attr.dev_num = VICAP_DEV_ID_0;
        sensor_attr.chn_num = VICAP_CHN_ID_0;
        k_s32 rc = kd_mpi_vicap_get_sensor_fd(&sensor_attr);
        if (rc != 0)
            return std::unexpected(hardware(rc));
        if (sensor_attr.sensor_fd < 0)
            return std::unexpected(Status{DART_E_STATE, sensor_attr.sensor_fd});
        sensor_fd_ = sensor_attr.sensor_fd;

        rc = kd_mpi_vicap_start_stream(VICAP_DEV_ID_0);
        if (rc != 0) {
            sensor_fd_ = -1;
            return std::unexpected(hardware(rc));
        }
        streaming_ = true;
        return {};
    }

    /* 有界取帧：预算内没有帧返回 DART_E_TIMEOUT。 */
    std::expected<RawFrame, Status> dump(std::chrono::milliseconds budget) {
        if (!streaming_)
            return std::unexpected(Status{DART_E_STATE, 0});
        RawFrame frame{};
        const k_s32 rc = kd_mpi_vicap_dump_frame(
            VICAP_DEV_ID_0, VICAP_CHN_ID_0, VICAP_DUMP_YUV, &frame.info,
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
    k_vicap_sensor_type sensor_type() const noexcept { return sensor_type_; }

private:
    Vicap() = default;

    static Status hardware(int native) noexcept { return Status{DART_E_HARDWARE, native}; }

    static std::uint32_t align_up(std::uint64_t bytes) noexcept {
        constexpr std::uint64_t kAlignment = 4096U;
        return static_cast<std::uint32_t>((bytes + kAlignment - 1U) & ~(kAlignment - 1U));
    }

    /* ISP 各处理块的使能。旧实现写的是 pipe_ctrl.data = 0xffffffff 再关掉 6 个块；
     * 这里改成逐位显式赋值，使能集合与旧行为一致（只有 reserved 四位从 1 变成 0），
     * 目的是让"在用哪些块"变成可审阅的事实。 */
    static void configure_pipe(k_vicap_isp_pipe_ctrl* pipe) noexcept {
        pipe->data = 0;
        /* 会跨帧改变画面的块保持关闭：AE 会覆盖固定曝光，AWB/WB 让色调跟随场景，
         * 3DNR 把历史帧混进运动目标，AF/HDR 在这颗传感器上不存在。 */
        pipe->bits.ae_enable = 0;
        pipe->bits.af_enable = 0;
        pipe->bits.ahdr_enable = 0;
        pipe->bits.awb_enable = 0;
        pipe->bits.wb_enable = 0;
        pipe->bits.dnr3_enable = 0;
        /* 其余处理块保持与旧实现一致的全部使能。 */
        pipe->bits.demosaic_enable = 1;
        pipe->bits.dpcc_enable = 1;
        pipe->bits.dpf_enable = 1;
        pipe->bits.lsc_enable = 1;
        pipe->bits.dg_enable = 1;
        pipe->bits.cproc_enable = 1;
        pipe->bits.ccm_enable = 1;
        pipe->bits.gc_enable = 1;
        pipe->bits.ge_enable = 1;
        pipe->bits.ee_enable = 1;
        pipe->bits.cnr_enable = 1;
        pipe->bits.ynr_enable = 1;
        pipe->bits.dnr2_enable = 1;
        pipe->bits.dci_enable = 1;
        pipe->bits.gtm_enable = 1;
        pipe->bits.wdr_enable = 1;
        pipe->bits.lut3d_enable = 1;
        pipe->bits.pdaf_enable = 1;
        pipe->bits.rgbir_enable = 1;
        pipe->bits.roi_enable = 1;
        /* TODO(板端复核)：compress 与 expand 同时使能在语义上冲突；wdr/pdaf/rgbir/
         * lut3d/roi 对线性非 PDAF 的 Bayer 传感器未必有意义。沿用旧值，改动需板端验证。 */
        pipe->bits.compress_enable = 1;
        pipe->bits.expand_enable = 1;
        /* reserved 位保持 0：旧实现把它们置 1，换 SDK 版本后可能变成实义。 */
        pipe->bits.reserved_enable = 0;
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

        /* 返回的 CSI 枚举从 1 开始（VICAP_CSI0/1/2），请求值从 0 开始。 */
        const bool matches = sensor.width == kSensorWidth && sensor.height == kSensorHeight
            && sensor.fps == kSensorFps && sensor.hdr_mode == VICAP_LINERA_MODE
            && sensor.data_type == VICAP_CSI_DATA_TYPE_RAW10
            && static_cast<std::uint32_t>(sensor.csi_num) == probe.csi_num + 1U;
        if (!matches)
            return std::unexpected(Status{DART_E_UNSUPPORTED, 0});
        return sensor;
    }

    void destroy() noexcept {
        (void)stop();
        if (initialized_) {
            (void)kd_mpi_vicap_deinit(VICAP_DEV_ID_0);
            initialized_ = false;
        }
        sensor_fd_ = -1;
        if (vb_initialized_) {
            (void)kd_mpi_vb_exit();
            vb_initialized_ = false;
        }
    }

    bool initialized_ = false;
    bool streaming_ = false;
    int sensor_fd_ = -1;
    k_vicap_sensor_type sensor_type_{};
    /* VB 是进程级资源，由唯一的 VICAP 所有者负责初始化与退出。 */
    inline static bool vb_initialized_ = false;
};

} // namespace dart::camera::k230
