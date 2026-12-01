#pragma once

#include <expected>
#include <memory>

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

/* 逐帧 JPEG（硬件 VENC MJPEG）编码器。录制格式为 kJpeg 时使用。 */
std::unique_ptr<recorder::IVideoEncoder> create_jpeg_encoder() noexcept;
std::unique_ptr<streaming::ITransport> create_wifi_transport() noexcept;
std::expected<std::unique_ptr<pwm::IPwm>, pwm::Error> create_pwm() noexcept;
std::unique_ptr<imu::IImu> create_imu_device(
    const ImuDeviceConfig& config, logging::Logger& log) noexcept;

} // namespace dart::board
