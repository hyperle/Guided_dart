#pragma once

#include <expected>
#include <memory>

#include "camera/interface.hpp"
#include "camera/k230/camera.hpp"
#include "imu/interface.hpp"
#include "logging/logger.hpp"
#include "pwm/interface.hpp"
#include "recorder/encoding/video_encoder.hpp"
#include "streaming/interface.hpp"

namespace dart::board {

struct ImuDeviceConfig {
    int bus = -1;
    int chip_select = -2;
    bool ignore_device_id = false;
};

std::unique_ptr<recorder::IVideoEncoder> create_video_encoder() noexcept;
std::unique_ptr<streaming::ITransport> create_wifi_transport() noexcept;
std::expected<std::unique_ptr<pwm::IPwm>, pwm::Error> create_pwm() noexcept;
std::expected<std::unique_ptr<camera::ICamera>, camera::CameraError> create_camera(
    const dart::camera::k230::Camera<4>::Config& config) noexcept;
std::unique_ptr<imu::IImu> create_imu_device(
    const ImuDeviceConfig& config, logging::Logger& log) noexcept;

} // namespace dart::board
