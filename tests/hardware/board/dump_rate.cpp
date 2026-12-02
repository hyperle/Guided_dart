/* dump_rate —— VICAP 裸 dump 帧率测量
 *
 * 目的：区分"传感器实际出帧速率"与"采集线程处理开销"。
 * 板端问题：dart_app 采集交付约 45 fps，怀疑 sensor 实际不是 120 fps 输出。
 *
 * 流程：按产品类同样的 dev/chn 配置（ONLINE、RGB888、1080x1280、4 缓冲）初始化
 * VICAP，start_stream 后连续 dump 若干帧（不转换、不 sleep、立即 release），
 * 统计帧间隔、帧率；再测一次"dump + release 全速"吞吐。
 *
 * 用法（板端 msh）：
 *   /sdcard/app/board_dump_rate                100 帧
 *   /sdcard/app/board_dump_rate --frames 200
 *   /sdcard/app/board_dump_rate --seconds 5     按时间跑
 */

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include <unistd.h>

#include "k_module.h"
#include "k_sys_comm.h"
#include "k_vb_comm.h"
#include "k_video_comm.h"
#include "mpi_sensor_api.h"
#include "mpi_sys_api.h"
#include "mpi_vb_api.h"
#include "mpi_vicap_api.h"

namespace {

using Clock = std::chrono::steady_clock;

constexpr std::uint32_t kWidth = 1080;
constexpr std::uint32_t kHeight = 1280;
constexpr k_vicap_dev kDev = VICAP_DEV_ID_0;
constexpr k_vicap_chn kChn = VICAP_CHN_ID_0;

double ms_since(Clock::time_point begin) noexcept {
    return std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
}

int run(int frames, int seconds) noexcept {
    auto bail = [](int code) noexcept {
        (void)kd_mpi_vb_exit();
        return code;
    };
    k_vb_config vb{};
    vb.max_pool_cnt = 64;
    if (kd_mpi_vb_set_config(&vb) != 0) {
        (void)kd_mpi_vb_exit();
        if (kd_mpi_vb_set_config(&vb) != 0) {
            std::printf("LEVEL=ERROR stage=vb_set_config\n");
            return 1;
        }
    }
    if (kd_mpi_vb_init() != 0) {
        std::printf("LEVEL=ERROR stage=vb_init\n");
        return 1;
    }

    /* --- 与产品类相同的 VICAP 配置（参考 vicap.hpp create） --- */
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
    k_s32 rc = kd_mpi_sensor_adapt_get(&probe, &sensor);
    if (rc != 0) {
        std::printf("LEVEL=ERROR stage=adapt_get rc=%d\n", rc);
        return bail(1);
    }
    rc = kd_mpi_vicap_get_sensor_info(sensor.sensor_type, &sensor);
    if (rc != 0) {
        std::printf("LEVEL=ERROR stage=get_sensor_info rc=%d\n", rc);
        return bail(1);
    }
    std::printf("INFO sensor type=%d size=%ux%u fps=%u lanes=%d dtype=%d\n",
                static_cast<int>(sensor.sensor_type), sensor.width, sensor.height, sensor.fps,
                sensor.mipi_lanes, static_cast<int>(sensor.data_type));

    {
        k_vicap_dev_attr dev{};
        dev.acq_win.width = kWidth;
        dev.acq_win.height = kHeight;
        dev.mode = VICAP_WORK_ONLINE_MODE;
        dev.dev_enable = K_TRUE;
        dev.input_type = VICAP_INPUT_TYPE_SENSOR;
        dev.buffer_num = 0;
        dev.buffer_size = 0;
        dev.buffer_pool_id = VB_INVALID_POOLID;
        dev.pipe_ctrl.data = 0xFFFFFFFFU;
        dev.pipe_ctrl.bits.ae_enable = 0;
        dev.pipe_ctrl.bits.af_enable = 0;
        dev.pipe_ctrl.bits.ahdr_enable = 0;
        dev.pipe_ctrl.bits.awb_enable = 0;
        dev.pipe_ctrl.bits.wb_enable = 0;
        dev.pipe_ctrl.bits.dnr3_enable = 0;
        dev.dw_enable = K_FALSE;
        dev.cpature_frame = 0;
        dev.mirror = VICAP_MIRROR_NONE;
        dev.sensor_info = sensor;
        rc = kd_mpi_vicap_set_dev_attr(kDev, dev);
        if (rc != 0) {
            std::printf("LEVEL=ERROR stage=set_dev_attr rc=%d\n", rc);
            return bail(1);
        }
    }
    {
        k_vicap_chn_attr chn{};
        chn.out_win.width = kWidth;
        chn.out_win.height = kHeight;
        chn.crop_win.width = kWidth;
        chn.crop_win.height = kHeight;
        chn.scale_win = chn.out_win;
        chn.crop_enable = K_FALSE;
        chn.scale_enable = K_FALSE;
        chn.chn_enable = K_TRUE;
        chn.pix_format = PIXEL_FORMAT_RGB_888;
        chn.buffer_num = 4;
        chn.buffer_size = kWidth * kHeight * 3U;
        chn.buffer_pool_id = VB_INVALID_POOLID;
        chn.alignment = 12;
        chn.fps = 0;
        rc = kd_mpi_vicap_set_chn_attr(kDev, kChn, chn);
        if (rc != 0) {
            std::printf("LEVEL=ERROR stage=set_chn_attr rc=%d\n", rc);
            return bail(1);
        }
    }
    rc = kd_mpi_vicap_init(kDev);
    if (rc != 0) {
        std::printf("LEVEL=ERROR stage=vicap_init rc=%d\n", rc);
        return bail(1);
    }
    rc = kd_mpi_vicap_start_stream(kDev);
    if (rc != 0) {
        std::printf("LEVEL=ERROR stage=start_stream rc=%d\n", rc);
        (void)kd_mpi_vicap_deinit(kDev);
        return bail(1);
    }

    /* 预热：dump 一帧并释放（与产品类的 warmup 一致）。 */
    {
        k_video_frame_info warm{};
        if (kd_mpi_vicap_dump_frame(kDev, kChn, VICAP_DUMP_YUV, &warm, 500) == 0) {
            std::printf("INFO warmup w=%u h=%u stride0=%u fmt=%d phys0=0x%llx virt0=0x%llx\n",
                        warm.v_frame.width, warm.v_frame.height, warm.v_frame.stride[0],
                        static_cast<int>(warm.v_frame.pixel_format),
                        static_cast<unsigned long long>(warm.v_frame.phys_addr[0]),
                        static_cast<unsigned long long>(warm.v_frame.virt_addr[0]));
            (void)kd_mpi_vicap_dump_release(kDev, kChn, &warm);
        } else {
            std::printf("INFO warmup no frame\n");
        }
    }

    /* 连续 dump：记录相邻两帧的间隔（这是 sensor 实际出帧速率的上界）。 */
    std::vector<double> intervals;
    intervals.reserve(256);
    int got = 0, timeouts = 0;
    const auto begin_all = Clock::now();
    auto last = Clock::now();
    for (;;) {
        if (frames > 0 && got >= frames)
            break;
        if (seconds > 0 && ms_since(begin_all) >= seconds * 1000.0)
            break;
        k_video_frame_info frame{};
        const auto t0 = Clock::now();
        const k_s32 ret = kd_mpi_vicap_dump_frame(kDev, kChn, VICAP_DUMP_YUV, &frame, 200);
        if (ret != 0) {
            ++timeouts;
            continue;
        }
        ++got;
        const auto t1 = Clock::now();
        if (got > 1)
            intervals.push_back(ms_since(last));
        last = t1;
        (void)kd_mpi_vicap_dump_release(kDev, kChn, &frame);
    }
    const double elapsed = ms_since(begin_all);

    /* 间隔统计。 */
    double mean = 0.0, worst = 0.0, best = 0.0;
    if (!intervals.empty()) {
        for (const double value : intervals) {
            mean += value;
            worst = std::max(worst, value);
            best = best == 0.0 ? value : std::min(best, value);
        }
        mean /= static_cast<double>(intervals.size());
    }
    std::printf(
        "RESULT stage=dump frames=%d timeouts=%d elapsed_ms=%.1f fps=%.1f "
        "interval_mean_ms=%.2f interval_max_ms=%.2f interval_min_ms=%.2f\n",
        got, timeouts, elapsed, elapsed > 0.0 ? got * 1000.0 / elapsed : 0.0, mean, worst, best);

    (void)kd_mpi_vicap_stop_stream(kDev);
    (void)kd_mpi_vicap_deinit(kDev);
    (void)kd_mpi_vb_exit();
    return got > 0 ? 0 : 1;

    return bail(1);
}

} // namespace

int main(int argc, char** argv) {
    int frames = 100;
    int seconds = 0;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--frames") == 0 && i + 1 < argc) {
            frames = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--seconds") == 0 && i + 1 < argc) {
            seconds = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "-h") == 0 || std::strcmp(argv[i], "--help") == 0) {
            std::printf("usage: %s [--frames N] [--seconds N]\n", argv[0]);
            return 0;
        }
    }
    if (frames <= 0 && seconds <= 0)
        return 2;
    return run(frames, seconds);
}
