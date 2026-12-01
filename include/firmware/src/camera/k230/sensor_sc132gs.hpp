#pragma once

#include <cstdint>
#include <cstring>
#include <expected>

#include "camera/interface.hpp"

#include "k_vicap_comm.h"
#include "mpi_sensor_api.h"

namespace dart::camera::k230 {

/* SC132GS 的曝光与增益。只走 MPI sensor 接口（驱动持有寄存器与时序缓存），
 * 不碰 VICAP，也不改帧长——因此改曝光不改变帧率，时间戳语义稳定。
 */
class SensorSc132gs {
public:
    /* 区间全部以**微秒**表述（行换算在 set()/range() 内部完成）。 */
    struct Range {
        std::uint32_t min_us = 1U;
        std::uint32_t max_us = 0U;
        std::uint32_t min_gain_milli = 1000U;
        std::uint32_t max_gain_milli = 28546U; /* 驱动模拟增益上限 28.546875x */
    };

    /* 这次设置不会改变帧长/帧率；消费方可据此判断时间戳是否需要重标定。 */
    static constexpr bool kChangesFrameTiming = false;

    static std::expected<SensorSc132gs, Status>
        create(int sensor_fd, k_vicap_sensor_type sensor_type) {
        if (sensor_fd < 0)
            return std::unexpected(Status{DART_E_ARGUMENT, sensor_fd});
        return SensorSc132gs{sensor_fd, sensor_type};
    }

    /* 读驱动上报的时序信息，失败（比如传感器还没初始化）返回错误。 */
    std::expected<Range, Status> range() const {
        k_sensor_mode mode{};
        std::memset(&mode, 0, sizeof(mode));
        mode.sensor_type = sensor_type_;
        const k_s32 rc = kd_mpi_sensor_mode_get(sensor_fd_, &mode);
        if (rc != 0)
            return std::unexpected(hardware(rc));
        if (!(mode.ae_info.one_line_exp_time > 0.0F) || mode.ae_info.max_integraion_line == 0U)
            return std::unexpected(Status{DART_E_UNSUPPORTED, 0});

        Range range{};
        range.min_us = round_to_us(mode.ae_info.one_line_exp_time, 1U);
        range.max_us = round_to_us(mode.ae_info.one_line_exp_time, mode.ae_info.max_integraion_line);
        return range;
    }

    /* 一次下发曝光（**微秒**）与增益。任一步失败返回厂商码；
     * 回读与实际申请值不一致时返回 DART_E_HARDWARE 并带上实际生效的微秒数。
     *
     * 微秒 → 行的换算：驱动只接受整行（内部再按 1/16 行量化），所以这里先夹到
     * [1, max_integration_line] 行，再按行换算回秒下发；回读同样换回微秒，
     * 因此调用方看到的永远是物理量与真实生效值。
     */
    std::expected<void, Status> set(std::uint32_t exposure_us, std::uint32_t gain_milli) {
        k_sensor_mode mode{};
        std::memset(&mode, 0, sizeof(mode));
        mode.sensor_type = sensor_type_;
        k_s32 rc = kd_mpi_sensor_mode_get(sensor_fd_, &mode);
        if (rc != 0)
            return std::unexpected(hardware(rc));
        const float one_line = mode.ae_info.one_line_exp_time;
        if (!(one_line > 0.0F) || mode.ae_info.max_integraion_line == 0U)
            return std::unexpected(Status{DART_E_UNSUPPORTED, 0});

        /* 微秒 → 行：向上取整到行，再夹进驱动区间。 */
        const std::uint32_t max_lines = mode.ae_info.max_integraion_line;
        std::uint32_t lines = static_cast<std::uint32_t>(
            static_cast<float>(exposure_us) / (one_line * 1e6F) + 0.5F);
        if (lines == 0U)
            lines = 1U;
        if (lines > max_lines)
            lines = max_lines;

        k_sensor_intg_time requested{};
        std::memset(&requested, 0, sizeof(requested));
        requested.intg_time[0] = static_cast<float>(lines) * one_line;
        rc = kd_mpi_sensor_intg_time_set(sensor_fd_, requested);
        if (rc != 0)
            return std::unexpected(hardware(rc));

        /* 回读证明设置真的落到传感器了。驱动按 1/16 行量化，允许半行误差；
         * 超出时不再把整台相机判为故障（那会让逐帧改曝光的用法一碰就停流），
         * 而是把实际生效值报给调用方。
         */
        k_sensor_intg_time applied{};
        std::memset(&applied, 0, sizeof(applied));
        rc = kd_mpi_sensor_intg_time_get(sensor_fd_, &applied);
        if (rc != 0)
            return std::unexpected(hardware(rc));
        const std::uint32_t applied_us = round_to_us(one_line, round_to_lines(applied.intg_time[0], one_line));
        const float error = applied.intg_time[0] - requested.intg_time[0];
        const bool within_half_line = error <= one_line * 0.5F && error >= -one_line * 0.5F;
        exposure_us_ = applied_us;
        if (!within_half_line)
            return std::unexpected(
                Status{DART_E_HARDWARE, static_cast<std::int32_t>(applied_us)});

        if (gain_milli != 0U) {
            if (gain_milli < Range{}.min_gain_milli || gain_milli > Range{}.max_gain_milli)
                return std::unexpected(
                    Status{DART_E_ARGUMENT, static_cast<std::int32_t>(gain_milli)});
            k_sensor_gain gain{};
            std::memset(&gain, 0, sizeof(gain));
            gain.gain[0] = static_cast<float>(gain_milli) / 1000.0F;
            rc = kd_mpi_sensor_again_set(sensor_fd_, gain);
            if (rc != 0)
                return std::unexpected(hardware(rc));
            gain_milli_ = gain_milli;
        }
        return {};
    }

    std::uint32_t exposure_us() const noexcept { return exposure_us_; }
    std::uint32_t gain_milli() const noexcept { return gain_milli_; }

private:
    SensorSc132gs(int sensor_fd, k_vicap_sensor_type sensor_type) noexcept
        : sensor_fd_(sensor_fd)
        , sensor_type_(sensor_type) {}

    static Status hardware(int native) noexcept { return Status{DART_E_HARDWARE, native}; }

    /* 行数 × 单行时长 → 微秒（四舍五入）。 */
    static std::uint32_t round_to_us(float one_line_seconds, std::uint32_t lines) noexcept {
        if (!(one_line_seconds > 0.0F))
            return 0U;
        const float us = static_cast<float>(lines) * one_line_seconds * 1e6F;
        return us > 0.0F ? static_cast<std::uint32_t>(us + 0.5F) : 0U;
    }

    static std::uint32_t round_to_lines(float seconds, float one_line_seconds) noexcept {
        if (!(one_line_seconds > 0.0F))
            return 0U;
        const float lines = seconds / one_line_seconds;
        return lines > 0.0F ? static_cast<std::uint32_t>(lines + 0.5F) : 0U;
    }

    int sensor_fd_ = -1;
    k_vicap_sensor_type sensor_type_{};
    std::uint32_t exposure_us_ = 0;
    std::uint32_t gain_milli_ = 0;
};

} // namespace dart::camera::k230
