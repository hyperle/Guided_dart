#include "board/k230.hpp"

#include <expected>
#include <memory>
#include <utility>

#ifdef DART_APP_VIDEO_K230
# include "recorder/k230/h264.hpp"
#endif
#ifdef DART_APP_IMU_K230
# include "imu/k230/iim42652.hpp"
# include "spi/iim42652.h"
#endif
#ifdef DART_APP_PWM_K230
# include "pwm/k230/output.hpp"
#endif
#ifdef DART_APP_WIFI_K230
# include "streaming/k230/transport.hpp"
#endif
#include "camera/k230/camera.hpp"
#include "logging/logger.hpp"
#include "streaming/interface.hpp"

namespace dart::board {

std::unique_ptr<recorder::IVideoEncoder> create_video_encoder() noexcept {
#ifdef DART_APP_VIDEO_K230
    return recorder::k230::create_h264_encoder();
#else
    return {};
#endif
}

std::unique_ptr<streaming::ITransport> create_wifi_transport() noexcept {
#ifdef DART_APP_WIFI_K230
    return std::unique_ptr<streaming::ITransport>{new (std::nothrow) streaming::k230::Transport};
#else
    return nullptr;
#endif
}

std::expected<std::unique_ptr<pwm::IPwm>, pwm::Error> create_pwm() noexcept {
#ifdef DART_APP_PWM_K230
    auto* device = new (std::nothrow) pwm::k230::Output;
    if (device == nullptr)
        return std::unexpected(pwm::Error{"allocate", -1, -1});
    return std::unique_ptr<pwm::IPwm>{device};
#else
    return std::unexpected(pwm::Error{"backend_unavailable", -1, -1});
#endif
}

std::expected<std::unique_ptr<camera::ICamera>, camera::CameraError>
    create_camera(const dart::camera::k230::Camera<4>::Config& config) noexcept {
    auto created = camera::k230::Camera<4>::create(config);
    if (!created)
        return std::unexpected(created.error());
    return std::unique_ptr<camera::ICamera>{std::move(created.value())};
}

std::unique_ptr<imu::IImu> create_imu_device(
    const ImuDeviceConfig& config, logging::Logger& log) noexcept {
#ifdef DART_APP_IMU_K230
    dart_iim42652_config_t device_config{};
    device_config.bus = config.bus;
    device_config.chip_select_pin = config.chip_select;
    device_config.bus_hz = 1'000'000;
    device_config.timeout_ms = 20;
    device_config.output_data_rate = 0x06;
    // The 32.768 kHz CLKIN is not reaching the device; keep the internal clock.
    device_config.use_external_clock = 0;
    device_config.skip_device_id_check = config.ignore_device_id;
    auto* device = new (std::nothrow) imu::k230::Iim42652{device_config};
    if (device == nullptr)
        return nullptr;
    const auto initialized = device->initialize();
    const auto& diagnostic = device->initialization_diagnostic();
    log.line(logging::Tag::kImu,
             "level=%s module=imu op=initialize result=%s id_read=%u expected_id=0x6f "
             "observed_id=0x%02x\n",
             initialized ? "INFO" : "ERROR", initialized ? "ok" : "failed",
             diagnostic.device_id_read, diagnostic.observed_device_id);
    if (!initialized) {
        delete device;
        return nullptr;
    }
    return std::unique_ptr<imu::IImu>{device};
#else
    (void)config;
    log.line(logging::Tag::kImu, "level=ERROR module=imu op=initialize result=backend_unavailable\n");
    return nullptr;
#endif
}

} // namespace dart::board
