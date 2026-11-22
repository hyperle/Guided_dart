#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <expected>

#include "board/k230.hpp"
#include "recorder/config.hpp"
#include "src/component.hpp"
#include "src/detector/detect.hpp"

namespace dart::app {

class Arguments final {
public:
    std::uint32_t seconds = 0; /* 0 = run until a signal */
    bool wifi_on = false;
    char wifi_config[512] = "/data/app/wifi.conf";
    char wifi_pause_file[512] = "/sdcard/app/control/stream.pause";
    bool vision_on = true;
    bool pwm_on = true;
    component::ServoConfig servo{};
    bool aim_explicit = false;
    std::uint32_t servo_timeout_ms = 200;
    bool record_on = true;
    bool record_auto = false;
    std::uint32_t record_trigger_accel = 0;
    std::uint32_t record_trigger_ms = 0;
    std::uint32_t record_duration_ms = 0;
    std::uint32_t record_fps = recorder::Config{}.fps;
    std::uint32_t record_queue = recorder::Config{}.queue_slots;
    std::uint32_t record_timeout_ms = 0;
    std::uint32_t record_keep = 0;
    recorder::ImageFormat record_format = recorder::ImageFormat::kPgm;
    char rec_dir[512] = "/data/app/records";
    char det_csv[512] = "";
    char log_path[512] = "/data/app/logs/dart_app.log";
    bool log_console = false;
    bool imu_on = false;
    bool imu_ignore_id = false;
    int imu_bus = -1;
    int imu_cs = -2; /* -2 = unset; -1 = HAL default chip select. */
    char imu_log[512] = "/data/app/logs/imu.log";
    std::uint32_t status_ms = 1000;
    std::uint32_t acquire_ms = 200;
    std::uint32_t max_acquire_errors = 8;
    std::uint32_t threshold = 50;
    detection::Detect::Config detect{};
    dart::camera::k230::Camera<4>::Config camera{};

    struct DetectParameter {
        char name[48] = "";
        double value = 0.0;
    };
    static constexpr std::size_t kMaxDetectParameters = 32;
    std::array<DetectParameter, kMaxDetectParameters> detect_parameters{};
    std::size_t detect_count = 0;

    // Failure is an exit code; help returns 0, invalid arguments return 2.
    static std::expected<Arguments, int> parse(int argc, char* argv[]);
};

recorder::Config recording_config(
    const Arguments& args, std::uint32_t width, std::uint32_t height) noexcept;

} // namespace dart::app
