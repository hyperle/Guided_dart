#include "src/component.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <new>

#include "logging/csv_writer.hpp"
#include "src/control/predictor.hpp"

namespace dart::component {

using dart::control::Pose;
using dart::control::PoseControl;
using dart::control::Preditor;

/* 观测采样步长：每 N 个控制拍落一行（控制拍 333 Hz，N=11 即约 30 行/秒）。
 * 采样点在控制拍上，四路输出同一拍算完，不存在跨线程读快照的撕裂。 */
bool ServoConfig::valid() const noexcept {
    if (!std::isfinite(max_delta_us) || max_delta_us < 0.0F || target_timeout.count() <= 0
        || !std::isfinite(aim.x) || !std::isfinite(aim.y) || aim.x < 0.0F || aim.y < 0.0F)
        return false;
    return std::ranges::all_of(channels, [this](const auto& channel) {
        const double initial = channel.initial_pulse_us;
        const double limit = max_delta_us;
        if (!std::isfinite(initial) || !std::isfinite(channel.horizontal_us_per_pixel)
            || !std::isfinite(channel.vertical_us_per_pixel)
            || (initial - limit) * 1000.0 < 1.0
            || (initial + limit) * 1000.0 > pwm::kPeriodNs)
            return false;
        return true;
    });
}

class ServoHelper final {
public:
    explicit ServoHelper(ServoConfig::Channel config) noexcept : config_(config) {}
    double output(
        double vertical, double horizontal, double roll_correction,
        double target_limit) const noexcept {
        const double target_increment = vertical * config_.vertical_us_per_pixel
                                      + horizontal * config_.horizontal_us_per_pixel;
        // The configured limit applies only to image-target correction. Roll
        // compensation is a separate control term and intentionally remains
        // outside this clamp.
        const double limited_target = std::clamp(target_increment, -target_limit, target_limit);
        return config_.initial_pulse_us + limited_target + roll_correction;
    }

private:
    ServoConfig::Channel config_;
};

class DutyMapping final : public wire::Component {
public:
    DutyMapping(const ServoConfig& config, logging::CsvWriter* samples, wire::PoseSource& pose,
                wire::TargetSource& target, pwm::IPwm& pwm_device, ServoStatus& status,
                wire::ErrorHandler& errors) noexcept
        : wire::Component("servo", 333.0, errors), config_(config), samples_(samples),
          pose_(pose), target_(target), pwm_(pwm_device), status_(status),
          servos_{ServoHelper{config.channels[0]}, ServoHelper{config.channels[1]},
                  ServoHelper{config.channels[2]}, ServoHelper{config.channels[3]}} {}

    ~DutyMapping() override { stop(); }

private:
    bool on_initialize() noexcept override {
        status_.writes = status_.stale_targets = 0;
        status_.native_error = 0;
        status_.operation = "none";
        for (std::size_t i = 0; i < output_.size(); ++i)
            output_[i] = config_.channels[i].initial_pulse_us;
        for (std::size_t i = 0; i < output_.size(); ++i)
            status_.pulse_us[i] = output_[i];
        if (const auto started = pwm_.start(output_); !started) {
            record_error(started.error());
            return fail("pwm", "start failed", started.error().code);
        }
        applied_ = output_;
        status_.active = true;
        return true;
    }

    bool on_step() noexcept override {
        const auto pose_snapshot = pose_.read();
        const auto target_snapshot = target_.read();
        wire::Point target = target_snapshot.point;
        const auto age = std::chrono::steady_clock::now() - target_snapshot.published_at;
        const bool target_fresh = age < config_.target_timeout;
        if (!target_fresh) {
            target = {-1.0F, -1.0F};
            ++status_.stale_targets;
        }

        if (pose_snapshot.valid) {
            pose_state_.update(
                pose_snapshot.pose.attitude_rpy_rad[0], pose_snapshot.pose.attitude_rpy_rad[1],
                pose_snapshot.pose.attitude_rpy_rad[2], pose_snapshot.pose.velocity_m_s[0],
                pose_snapshot.pose.velocity_m_s[1], pose_snapshot.pose.velocity_m_s[2]);
        } else {
            pose_state_.update(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        }
        controller_.update(pose_state_);

        const auto increment = pose_snapshot.valid
            ? predictor_.update(target.x, target.y, pose_state_)
            : Preditor::no_prediction(target.x, target.y, config_.aim.x, config_.aim.y);
        for (std::size_t i = 0; i < output_.size(); ++i)
            output_[i] = static_cast<float>(servos_[i].output(
                increment.vertical_increment, increment.horizontal_increment,
                controller_.get_stability(), config_.max_delta_us));

        /* 只有实际变化才写 HAL：每周期无条件写会把 4 个通道的寄存器写满 333 Hz，
         * 而控制量在目标稳定时几乎不变。 */
        if (output_ != applied_) {
            if (const auto written = pwm_.write(output_); !written) {
                record_error(written.error());
                return fail("pwm", "write failed", written.error().code);
            }
            applied_ = output_;
            for (std::size_t i = 0; i < output_.size(); ++i)
                status_.pulse_us[i] = output_[i];
            ++status_.writes;
        }

        /* 观测采样：每 N 拍把四路增量按行交给有界 CSV，写盘在它自己的线程里。 */
        ++steps_;
        if (samples_ != nullptr && steps_ % 11 == 0)
            write_sample(pose_snapshot.valid, target_fresh);
        return true;
    }

    void write_sample(bool pose_valid, bool target_valid) noexcept {
        const auto now_us = std::chrono::duration_cast<std::chrono::microseconds>(
                                std::chrono::steady_clock::now().time_since_epoch())
                                .count();
        char line[192];
        const int size = std::snprintf(
            line, sizeof(line), "%lld,%llu,%d,%d,%.1f,%.1f,%.1f,%.1f\n",
            static_cast<long long>(now_us), static_cast<unsigned long long>(steps_),
            pose_valid ? 1 : 0, target_valid ? 1 : 0,
            static_cast<double>(output_[0] - config_.channels[0].initial_pulse_us),
            static_cast<double>(output_[1] - config_.channels[1].initial_pulse_us),
            static_cast<double>(output_[2] - config_.channels[2].initial_pulse_us),
            static_cast<double>(output_[3] - config_.channels[3].initial_pulse_us));
        if (size > 0 && static_cast<std::size_t>(size) < sizeof(line))
            samples_->row("%s", line);
    }

    void on_shutdown() noexcept override {
        status_.active = false;
        if (const auto stopped = pwm_.stop(); !stopped) {
            record_error(stopped.error());
            (void)fail("pwm", "stop failed", stopped.error().code);
        }
    }

    void record_error(const pwm::Error& error) noexcept {
        status_.operation = error.operation;
        status_.channel = error.channel;
        status_.native_error = error.code;
    }

    ServoConfig config_;
    logging::CsvWriter* samples_ = nullptr;
    wire::PoseSource& pose_;
    wire::TargetSource& target_;
    pwm::IPwm& pwm_;
    ServoStatus& status_;
    std::array<ServoHelper, pwm::kChannelCount> servos_;
    Preditor predictor_;
    Pose pose_state_;
    PoseControl controller_;
    pwm::Pulses output_{}, applied_{};
    std::uint64_t steps_ = 0;
};

std::unique_ptr<wire::Component> create_servo(
    const ServoConfig& config, logging::CsvWriter* samples, wire::PoseSource& pose,
    wire::TargetSource& target, pwm::IPwm& pwm_device, ServoStatus& status,
    wire::ErrorHandler& errors) noexcept {
    if (!config.valid())
        return {};
    auto* component = new (std::nothrow)
        DutyMapping(config, samples, pose, target, pwm_device, status, errors);
    if (component == nullptr)
        return {};
    return std::unique_ptr<wire::Component>{component};
}

} // namespace dart::component
