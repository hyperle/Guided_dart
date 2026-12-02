#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>

#include "camera/interface.hpp"
#include "pwm/interface.hpp"
#include "recorder/config.hpp"
#include "src/detector/detect.hpp"
#include "src/recorder/record.hpp"
#include "streaming/interface.hpp"
#include "system/write_control.hpp"
#include "wire/blackboard.hpp"
#include "wire/component.hpp"

namespace dart::logging {
class CsvWriter;
} // namespace dart::logging

// Entry-facing component surface. Factories are declared here once instead of
// giving every component its own header; the component classes stay private to
// their translation units.
namespace dart::component {

struct ServoConfig {
    struct Channel {
        float initial_pulse_us;
        float horizontal_us_per_pixel;
        float vertical_us_per_pixel;
    };
    // Physical CH1..4, preserving the component's four-surface mapping.
    std::array<Channel, pwm::kChannelCount> channels{{
        {1445.0F, -1.0F, 1.0F},
        {1490.0F, -1.0F, -1.0F},
        {1150.0F, 1.0F, -1.0F},
        {1475.0F, 1.0F, 1.0F},
    }};
    // Limit the combined image-target correction only; roll compensation is unbounded.
    float max_delta_us = 150.0F;
    wire::Point aim{320.0F, 240.0F};
    std::chrono::milliseconds target_timeout{200};
    bool valid() const noexcept;
};

struct ServoStatus {
    std::atomic<std::uint64_t> writes{0}, stale_targets{0};
    std::atomic<bool> active{false};
    std::array<std::atomic<float>, pwm::kChannelCount> pulse_us{};
    std::atomic<const char*> operation{"none"};
    std::atomic<int> channel{-1}, native_error{0};
};

struct DetectorStatus {
    std::atomic<std::uint64_t> frames{0}, targets{0}, publishes{0};
    std::atomic<std::uint32_t> span_high_water{0};
    std::atomic<int> error{0}; // DetectionError code, zero when clean.
};

// Diagnostics consumer: runs on the detector thread while the frame is held.
using ResultObserver = void (*)(void* context, const camera::FrameView& view,
                                const detection::DetectResult* result) noexcept;

/* 组件的两部分：执行骨架与它的下游接收端口。router 只拿端口，不碰组件。 */
struct RecorderInstance {
    std::unique_ptr<wire::Component> component{};
    camera::FrameOfferPort* port = nullptr;
};
struct StreamingInstance {
    std::unique_ptr<wire::Component> component{};
    camera::FrameOfferPort* port = nullptr;
};
struct DetectorInstance {
    std::unique_ptr<wire::Component> component{};
    camera::FrameConsumer* consumer = nullptr;
};

/* detector 是帧的必经环节：它持有唯一的消费端口，处理完把帧交给 release 端口。 */
DetectorInstance create_detector(
    const detection::Detect::Config& config, camera::FrameReleasePort& release,
    wire::TargetSink& target, DetectorStatus& status, wire::ErrorHandler& errors,
    ResultObserver observer = nullptr, void* observer_context = nullptr) noexcept;

RecorderInstance create_recorder(
    const recorder::Config& config, recorder::RecorderStatus& status,
    platform::WriteControl* writes, wire::ErrorHandler& errors) noexcept;

/* 舵机观测 CSV 的表头；行格式写在 control/servo.cpp，两侧同属一份 schema。
 * 增量以各通道自己的零位（`ServoConfig::Channel::initial_pulse_us`）为基准。 */
inline constexpr const char* kServoSampleHeader =
    "now_us,step,pose_valid,target_valid,d1_us,d2_us,d3_us,d4_us\n";

std::unique_ptr<wire::Component> create_servo(
    const ServoConfig& config, logging::CsvWriter* samples, wire::PoseSource& pose,
    wire::TargetSource& target, pwm::IPwm& pwm_device, ServoStatus& status,
    wire::ErrorHandler& errors) noexcept;

StreamingInstance create_streaming(
    const char* config_path, const char* pause_path, std::uint32_t width,
    std::uint32_t height, streaming::TransportFactory transport,
    wire::ErrorHandler& errors) noexcept;

} // namespace dart::component
