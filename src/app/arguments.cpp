#include "src/app/arguments.hpp"

#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <expected>
#include <string_view>

#include "pwm/interface.hpp"
#include "recorder/config.hpp"
#include "src/component.hpp"
#include "src/detector/detect.hpp"

namespace dart::app {

constexpr std::string_view kDefaultLog = "/data/app/logs/dart_app.log";
constexpr std::string_view kDefaultRecordDir = "/data/app/records";

std::int64_t parse_int(std::string_view text) noexcept {
    char buf[32];
    char* end = nullptr;
    long value;
    if (text.empty() || text.size() >= sizeof(buf))
        return -1;
    std::memcpy(buf, text.data(), text.size());
    buf[text.size()] = '\0';
    errno = 0;
    value = std::strtol(buf, &end, 10);
    if (errno != 0 || end == buf || *end != '\0' || value < 0)
        return -1;
    return static_cast<std::int64_t>(value);
}

bool parse_on_off(std::string_view text, bool& out) noexcept {
    if (text == "on" || text == "1" || text == "true") {
        out = true;
        return true;
    }
    if (text == "off" || text == "0" || text == "false") {
        out = false;
        return true;
    }
    return false;
}

bool copy_path(char* out, std::size_t cap, std::string_view text) noexcept {
    if (text.size() >= cap)
        return false;
    std::memcpy(out, text.data(), text.size());
    out[text.size()] = '\0';
    return true;
}

template <std::size_t N>
bool parse_floats(std::string_view text, std::array<float, N>& out) noexcept {
    for (std::size_t i = 0; i < N; ++i) {
        const auto comma = text.find(',');
        const auto part = text.substr(0, comma);
        if (part.empty() || part.size() >= 48
            || part.find_first_of(" \t\r\n") != std::string_view::npos)
            return false;
        char buffer[48]{};
        std::memcpy(buffer, part.data(), part.size());
        char* end = nullptr;
        errno = 0;
        const float number = std::strtof(buffer, &end);
        if (errno != 0 || end == buffer || *end != '\0' || !std::isfinite(number))
            return false;
        out[i] = number;
        if (i + 1 == N)
            return comma == std::string_view::npos;
        if (comma == std::string_view::npos)
            return false;
        text.remove_prefix(comma + 1);
    }
    return false;
}

void usage(const char* argv0) {
    std::printf("usage: %s [options]\n\n", argv0);
    std::printf("  --seconds N      bound the run in seconds; 0 = until SIGINT/SIGTERM\n");
    std::printf("  --wifi on|off    JPEG Wi-Fi upload (default off)\n");
    std::printf("  --wifi-config P  Wi-Fi profile path (default /data/app/wifi.conf)\n");
    std::printf("  --wifi-pause-file P  upload pause marker\n");
    std::printf("  --vision on|off  detection switch (default on)\n");
    std::printf("  --pwm on|off     four-servo output (default on; disabled without vision)\n");
    std::printf("  --aim X,Y        fixed pixel aim (default the actual frame center)\n");
    std::printf("  --servo-initial A,B,C,D   initial pulse widths us\n");
    std::printf("  --servo-max-delta N       image correction limit us\n");
    std::printf("  --servo-horizontal A,B,C,D / --servo-vertical A,B,C,D  gains us/px\n");
    std::printf("  --servo-timeout-ms N      stale target timeout (default 200)\n");
    std::printf("  --record on|off|auto      recording policy (default on)\n");
    std::printf("  --rec-trigger-accel N / --rec-trigger-ms N / --rec-duration-ms N\n");
    std::printf("  --rec-fps N / --rec-queue N / --rec-timeout-ms N / --rec-keep N\n");
    std::printf("  --rec-format F   h264 | pgm | png | pngs | dbv | pbm\n");
    std::printf("  --rec-dir DIR    recording root (default %.*s)\n",
                static_cast<int>(kDefaultRecordDir.size()), kDefaultRecordDir.data());
    std::printf("  --det-csv PATH   detection CSV; off disables it (default off)\n");
    std::printf("  --threshold N    binary threshold for pbm/dbv recording (default 50)\n");
    std::printf("  --detect K=V     detection parameter, repeatable (max %zu)\n",
                Arguments::kMaxDetectParameters);
    std::printf("  --log PATH       structured file log; off disables it\n");
    std::printf("  --log-console on|off  mirror to stderr (default off)\n");
    std::printf("  --status-ms N    status line interval (default 1000)\n");
    std::printf("  --imu on|off     IMU sampling service (default off)\n");
    std::printf("  --imu-bus N / --imu-cs N / --imu-log PATH / --imu-ignore-id on|off\n");
    std::printf("  --acquire-ms N / --max-acquire-errors N   frame owner policy\n");
    std::printf("  --exp LINES      fixed exposure lines (default 400; 0 keeps sensor value)\n");
    std::printf("  --gain X         analog gain x1000 (default 0 keeps sensor value)\n");
    std::printf("  --raw-layout F   packed10-lsb | le16-lsb | le16-msb | mipi10\n");
    std::printf("  --camera-format F  auto | rgb565 | y8\n");
    std::printf("  --camera-size S    auto | WxH\n");
    std::printf("  -h, --help       show this help\n");
}

std::expected<Arguments, int> Arguments::parse(int argc, char* argv[]) {
    Arguments args;
    args.camera.initial_exposure_lines = 400;
    args.det_csv[0] = '\0';

    for (int i = 1; i < argc; ++i) {
        const std::string_view a{argv[i]};
        const auto need_value = [&](std::string_view& value) {
            if (i + 1 >= argc)
                return false;
            value = std::string_view{argv[++i]};
            return true;
        };

        if (a == "-h" || a == "--help") {
            usage(argv[0]);
            return std::unexpected<int>(0);
        }
        std::string_view value;
        if (a == "--servo-max-delta") {
            std::array<float, 1> number{};
            if (!need_value(value) || !parse_floats(value, number) || number[0] < 0.0F) {
                std::fprintf(stderr, "%s: --servo-max-delta needs a non-negative value\n", argv[0]);
                return std::unexpected<int>(2);
            }
            args.servo.max_delta_us = number[0];
            continue;
        }
        if (a == "--aim" || a == "--servo-initial" || a == "--servo-horizontal"
            || a == "--servo-vertical") {
            std::array<float, 4> numbers{};
            std::array<float, 2> point{};
            if (!need_value(value)
                || !(a == "--aim" ? parse_floats(value, point) : parse_floats(value, numbers))) {
                std::fprintf(stderr, "%s: %.*s needs comma-separated values\n", argv[0],
                             static_cast<int>(a.size()), a.data());
                return std::unexpected<int>(2);
            }
            if (a == "--aim") {
                args.servo.aim = {point[0], point[1]};
                args.aim_explicit = true;
            } else {
                for (std::size_t channel = 0; channel < numbers.size(); ++channel) {
                    auto& config = args.servo.channels[channel];
                    if (a == "--servo-initial")
                        config.initial_pulse_us = numbers[channel];
                    else if (a == "--servo-horizontal")
                        config.horizontal_us_per_pixel = numbers[channel];
                    else
                        config.vertical_us_per_pixel = numbers[channel];
                }
            }
            continue;
        }
        if (a == "--imu-bus" || a == "--imu-cs") {
            if (!need_value(value)) {
                std::fprintf(stderr, "%s: %.*s needs a value\n", argv[0],
                             static_cast<int>(a.size()), a.data());
                return std::unexpected<int>(2);
            }
            const auto n = a == "--imu-cs" && value == "-1" ? -1 : parse_int(value);
            if ((n < 0 && !(a == "--imu-cs" && value == "-1"))
                || n > (a == "--imu-bus" ? 2 : 63)) {
                std::fprintf(stderr, "%s: %.*s is out of range\n", argv[0],
                             static_cast<int>(a.size()), a.data());
                return std::unexpected<int>(2);
            }
            if (a == "--imu-bus")
                args.imu_bus = static_cast<int>(n);
            else
                args.imu_cs = static_cast<int>(n);
            continue;
        }
        if (a == "--detect") {
            const auto separator = need_value(value) ? value.find('=') : std::string_view::npos;
            std::array<float, 1> number{};
            const auto key = value.substr(0, separator);
            if (separator == std::string_view::npos || separator == 0
                || args.detect_count == args.detect_parameters.size()
                || !copy_path(args.detect_parameters[args.detect_count].name,
                              sizeof(args.detect_parameters[args.detect_count].name), key)
                || !parse_floats(value.substr(separator + 1), number)
                || !detection::Detect::set_parameter(args.detect, key, number[0])) {
                std::fprintf(stderr, "%s: --detect %.*s is invalid\n", argv[0],
                             static_cast<int>(value.size()), value.data());
                return std::unexpected<int>(2);
            }
            args.detect_parameters[args.detect_count++].value = number[0];
            continue;
        }
        if (a == "--camera-format" || a == "--camera-size" || a == "--raw-layout"
            || a == "--exp" || a == "--gain" || a == "--ae") {
            if (a == "--ae") {
                std::fprintf(stderr, "%s: --ae is not supported; use --exp/--gain\n", argv[0]);
                return std::unexpected<int>(2);
            }
            if (!need_value(value)) {
                std::fprintf(stderr, "%s: %.*s needs a value\n", argv[0],
                             static_cast<int>(a.size()), a.data());
                return std::unexpected<int>(2);
            }
            using Format = camera::k230::OutputFormat;
            using Layout = camera::k230::Raw10Layout;
            if (a == "--camera-format") {
                if (value == "auto")
                    args.camera.output_format = Format::kAuto;
                else if (value == "rgb565")
                    args.camera.output_format = Format::kRgb565;
                else if (value == "y8")
                    args.camera.output_format = Format::kY8;
                else {
                    std::fprintf(stderr, "%s: --camera-format needs auto|rgb565|y8\n", argv[0]);
                    return std::unexpected<int>(2);
                }
            } else if (a == "--camera-size") {
                if (value == "auto") {
                    args.camera.output_width = args.camera.output_height = 0;
                } else {
                    const auto separator = value.find('x');
                    const auto width = separator == std::string_view::npos
                        ? -1 : parse_int(value.substr(0, separator));
                    const auto height = separator == std::string_view::npos
                        ? -1 : parse_int(value.substr(separator + 1));
                    if (width <= 0 || height <= 0 || width > 3840 || height > 2160) {
                        std::fprintf(stderr, "%s: --camera-size needs auto or WxH\n", argv[0]);
                        return std::unexpected<int>(2);
                    }
                    args.camera.output_width = static_cast<std::uint32_t>(width);
                    args.camera.output_height = static_cast<std::uint32_t>(height);
                }
            } else if (a == "--raw-layout") {
                if (value == "le16-lsb")
                    args.camera.raw10_layout = Layout::kLe16Lsb;
                else if (value == "le16-msb")
                    args.camera.raw10_layout = Layout::kLe16Msb;
                else if (value == "mipi10")
                    args.camera.raw10_layout = Layout::kMipi;
                else if (value == "packed10-lsb")
                    args.camera.raw10_layout = Layout::kPackedLsb;
                else {
                    std::fprintf(stderr, "%s: --raw-layout needs packed10-lsb|le16-lsb|le16-msb|mipi10\n",
                                 argv[0]);
                    return std::unexpected<int>(2);
                }
            } else if (a == "--exp") {
                const auto lines = parse_int(value);
                if (lines < 0 || lines > UINT32_MAX) {
                    std::fprintf(stderr, "%s: --exp needs a non-negative line count\n", argv[0]);
                    return std::unexpected<int>(2);
                }
                args.camera.initial_exposure_lines = static_cast<std::uint32_t>(lines);
            } else {
                const std::string text{value};
                char* end = nullptr;
                const double gain = std::strtod(text.c_str(), &end);
                if (text.empty() || end != text.c_str() + text.size()
                    || !(gain == 0.0 || (gain >= 1.0 && gain <= 64.0))) {
                    std::fprintf(stderr, "%s: --gain needs 0 or 1..64\n", argv[0]);
                    return std::unexpected<int>(2);
                }
                args.camera.analog_gain_milli = static_cast<std::uint32_t>(gain * 1000.0 + 0.5);
            }
            continue;
        }
        if (a == "--seconds" || a == "--rec-fps" || a == "--rec-timeout-ms"
            || a == "--rec-keep" || a == "--rec-queue" || a == "--threshold"
            || a == "--status-ms" || a == "--acquire-ms" || a == "--max-acquire-errors"
            || a == "--rec-trigger-accel" || a == "--rec-trigger-ms"
            || a == "--rec-duration-ms" || a == "--servo-timeout-ms") {
            if (!need_value(value)) {
                std::fprintf(stderr, "%s: %.*s needs a value\n", argv[0],
                             static_cast<int>(a.size()), a.data());
                return std::unexpected<int>(2);
            }
            const auto n = parse_int(value);
            if (n < 0 || n > UINT32_MAX) {
                std::fprintf(stderr, "%s: %.*s needs a non-negative integer\n", argv[0],
                             static_cast<int>(a.size()), a.data());
                return std::unexpected<int>(2);
            }
            if (a == "--servo-timeout-ms")
                args.servo_timeout_ms = static_cast<std::uint32_t>(n);
            else if (a == "--rec-trigger-accel")
                args.record_trigger_accel = static_cast<std::uint32_t>(n);
            else if (a == "--rec-trigger-ms")
                args.record_trigger_ms = static_cast<std::uint32_t>(n);
            else if (a == "--rec-duration-ms")
                args.record_duration_ms = static_cast<std::uint32_t>(n);
            else if (a == "--seconds")
                args.seconds = static_cast<std::uint32_t>(n);
            else if (a == "--rec-timeout-ms") {
                if (n > 60'000) {
                    std::fprintf(stderr, "%s: --rec-timeout-ms must be 0..60000\n", argv[0]);
                    return std::unexpected<int>(2);
                }
                args.record_timeout_ms = static_cast<std::uint32_t>(n);
            } else if (a == "--rec-fps") {
                if (n == 0 || n > 1'000'000) {
                    std::fprintf(stderr, "%s: --rec-fps must be 1..1000000\n", argv[0]);
                    return std::unexpected<int>(2);
                }
                args.record_fps = static_cast<std::uint32_t>(n);
            } else if (a == "--rec-queue") {
                if (n == 0 || n > 64) {
                    std::fprintf(stderr, "%s: --rec-queue must be 1..64\n", argv[0]);
                    return std::unexpected<int>(2);
                }
                args.record_queue = static_cast<std::uint32_t>(n);
            } else if (a == "--rec-keep") {
                args.record_keep = static_cast<std::uint32_t>(n);
            } else if (a == "--threshold") {
                args.threshold = static_cast<std::uint32_t>(n);
            } else if (a == "--status-ms") {
                args.status_ms = static_cast<std::uint32_t>(n);
            } else if (a == "--acquire-ms") {
                args.acquire_ms = static_cast<std::uint32_t>(n);
            } else {
                args.max_acquire_errors = static_cast<std::uint32_t>(n);
            }
            continue;
        }
        if (a == "--vision" || a == "--record" || a == "--imu" || a == "--imu-ignore-id"
            || a == "--pwm" || a == "--wifi") {
            if (!need_value(value)) {
                std::fprintf(stderr, "%s: %.*s needs a value\n", argv[0],
                             static_cast<int>(a.size()), a.data());
                return std::unexpected<int>(2);
            }
            bool flag = false;
            if (a == "--record" && value == "auto") {
                args.record_on = args.record_auto = true;
                continue;
            }
            if (!parse_on_off(value, flag)) {
                std::fprintf(stderr, "%s: %.*s needs on|off\n", argv[0],
                             static_cast<int>(a.size()), a.data());
                return std::unexpected<int>(2);
            }
            if (a == "--wifi")
                args.wifi_on = flag;
            else if (a == "--vision")
                args.vision_on = flag;
            else if (a == "--pwm")
                args.pwm_on = flag;
            else if (a == "--imu")
                args.imu_on = flag;
            else if (a == "--imu-ignore-id")
                args.imu_ignore_id = flag;
            else {
                args.record_on = flag;
                args.record_auto = false;
            }
            continue;
        }
        if (a == "--rec-format") {
            if (!need_value(value)) {
                std::fprintf(stderr, "%s: --rec-format needs a value\n", argv[0]);
                return std::unexpected<int>(2);
            }
            if (value == "pgm")
                args.record_format = recorder::ImageFormat::kPgm;
            else if (value == "pbm")
                args.record_format = recorder::ImageFormat::kPbm;
            else if (value == "dbv")
                args.record_format = recorder::ImageFormat::kDbv;
            else if (value == "png")
                args.record_format = recorder::ImageFormat::kPng;
            else if (value == "h264")
                args.record_format = recorder::ImageFormat::kH264;
            else if (value == "pngs")
                args.record_format = recorder::ImageFormat::kPngStream;
            else {
                std::fprintf(stderr, "%s: --rec-format needs h264|dbv|png|pngs|pgm|pbm\n", argv[0]);
                return std::unexpected<int>(2);
            }
            continue;
        }
        if (a == "--rec-dir" || a == "--det-csv" || a == "--log" || a == "--log-console"
            || a == "--imu-log" || a == "--wifi-config" || a == "--wifi-pause-file") {
            if (!need_value(value)) {
                std::fprintf(stderr, "%s: %.*s needs a value\n", argv[0],
                             static_cast<int>(a.size()), a.data());
                return std::unexpected<int>(2);
            }
            if (a == "--log-console") {
                if (!parse_on_off(value, args.log_console)) {
                    std::fprintf(stderr, "%s: --log-console needs on|off\n", argv[0]);
                    return std::unexpected<int>(2);
                }
            } else if (a == "--wifi-pause-file") {
                if (value.empty() || !copy_path(args.wifi_pause_file, sizeof(args.wifi_pause_file), value)) {
                    std::fprintf(stderr, "%s: --wifi-pause-file path is invalid\n", argv[0]);
                    return std::unexpected<int>(2);
                }
            } else if (a == "--wifi-config") {
                if (value.empty() || !copy_path(args.wifi_config, sizeof(args.wifi_config), value)) {
                    std::fprintf(stderr, "%s: --wifi-config path is invalid\n", argv[0]);
                    return std::unexpected<int>(2);
                }
            } else if (a == "--imu-log") {
                if (value.empty() || !copy_path(args.imu_log, sizeof(args.imu_log), value)) {
                    std::fprintf(stderr, "%s: --imu-log path is invalid\n", argv[0]);
                    return std::unexpected<int>(2);
                }
            } else if (a == "--rec-dir") {
                if (!copy_path(args.rec_dir, sizeof(args.rec_dir), value)) {
                    std::fprintf(stderr, "%s: --rec-dir path is too long\n", argv[0]);
                    return std::unexpected<int>(2);
                }
            } else if (a == "--det-csv") {
                if (value == "off") {
                    args.det_csv[0] = '\0';
                } else if (!copy_path(args.det_csv, sizeof(args.det_csv), value)) {
                    std::fprintf(stderr, "%s: --det-csv path is too long\n", argv[0]);
                    return std::unexpected<int>(2);
                }
            } else if (value == "off") {
                args.log_path[0] = '\0';
            } else if (value.empty() || !copy_path(args.log_path, sizeof(args.log_path), value)) {
                std::fprintf(stderr, "%s: --log path is invalid\n", argv[0]);
                return std::unexpected<int>(2);
            }
            continue;
        }
        std::fprintf(stderr, "%s: unknown option %.*s (-h for usage)\n", argv[0],
                     static_cast<int>(a.size()), a.data());
        return std::unexpected<int>(2);
    }

    if (!args.servo.valid() || args.servo_timeout_ms == 0) {
        std::fprintf(stderr, "%s: invalid servo configuration or timeout\n", argv[0]);
        return std::unexpected<int>(2);
    }
    if (args.aim_explicit && (args.servo.aim.x < 0.0F || args.servo.aim.y < 0.0F)) {
        std::fprintf(stderr, "%s: --aim coordinates must be non-negative\n", argv[0]);
        return std::unexpected<int>(2);
    }
    if (args.record_auto
        && (!args.imu_on || args.record_trigger_accel == 0 || args.record_trigger_ms == 0)) {
        std::fprintf(stderr, "%s: --record auto needs IMU and trigger parameters\n", argv[0]);
        return std::unexpected<int>(2);
    }
    if (args.imu_on && (args.imu_bus < 0 || args.imu_cs < -1)) {
        std::fprintf(stderr, "%s: --imu on needs --imu-bus and --imu-cs\n", argv[0]);
        return std::unexpected<int>(2);
    }
    if (args.record_keep > 9999) {
        std::fprintf(stderr, "%s: --rec-keep must be 0..9999\n", argv[0]);
        return std::unexpected<int>(2);
    }
    if (args.status_ms == 0)
        args.status_ms = 1000;
    if (args.acquire_ms == 0)
        args.acquire_ms = 200;
    if (args.threshold > 255) {
        std::fprintf(stderr, "%s: --threshold must be 0..255\n", argv[0]);
        return std::unexpected<int>(2);
    }
    return args;
}

recorder::Config recording_config(
    const Arguments& args, std::uint32_t width, std::uint32_t height) noexcept {
    recorder::Config config{};
    config.width = width;
    config.height = height;
    config.fps = args.record_fps;
    config.queue_slots = args.record_queue;
    config.frame_timeout = std::chrono::milliseconds{args.record_timeout_ms};
    config.keep_sessions = args.record_keep;
    config.image_format = args.record_format;
    config.pbm_threshold = static_cast<std::uint8_t>(args.threshold);
    config.output_directory = args.rec_dir;
    const std::string_view directory{args.rec_dir};
    if (directory == "/data" || directory.starts_with("/data/"))
        config.max_storage_bytes = recorder::Config::kMaxStorageBytes;
    config.video_encoder_factory = nullptr;
    return config;
}

} // namespace dart::app
