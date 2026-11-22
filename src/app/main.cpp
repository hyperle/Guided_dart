#include "src/app/arguments.hpp"

#include <array>
#include <chrono>
#include <cstdio>
#include <memory>
#include <thread>

#include "board/k230.hpp"
#include "camera/frame_owner.hpp"
#include "imu/owner.hpp"
#include "logging/csv_writer.hpp"
#include "logging/logger.hpp"
#include "src/app/recording_trigger.hpp"
#include "src/component.hpp"
#include "system/launcher_exit.hpp"
#include "system/run_control.hpp"
#include "system/write_control.hpp"
#include "wire/latest_slot.hpp"

namespace dart::app {

using Clock = std::chrono::steady_clock;

class AppErrorHandler final : public wire::ErrorHandler {
public:
    explicit AppErrorHandler(logging::Logger& log) noexcept : log_(log) {}

    wire::Action report(const wire::ErrorInfo& error) noexcept override {
        log_.line(logging::Tag::kApp,
                  "level=ERROR module=%s op=%s detail=%s code=%d action=continue\n",
                  error.module, error.operation, error.detail, error.code);
        return wire::Action::kContinue;
    }

private:
    logging::Logger& log_;
};

const char* target_kind_text(detection::TargetKind kind) noexcept {
    switch (kind) {
    case detection::TargetKind::kArmor: return "armor";
    case detection::TargetKind::kLight: return "light";
    case detection::TargetKind::kNone: return "none";
    }
    return "none";
}

// Writes one CSV row per frame while the detector still holds the frame. The
// component owns no file I/O; the bounded writer runs its own thread.
class DetectionLog final {
public:
    bool open(const char* path, platform::WriteControl* writes) noexcept {
        return csv_.open(
            path,
            "sequence,received_us,source_pts,kind,valid,cx,cy,area,radius,quality,clipped,"
            "missed_frames,candidates,full_frame,rescanned,win_x0,win_y0,win_x1,win_y1\n",
            writes);
    }

    static void observe(
        void* context, const camera::FrameView& view,
        const detection::DetectResult* result) noexcept {
        auto* log = static_cast<DetectionLog*>(context);
        char line[384];
        if (result == nullptr) {
            std::snprintf(line, sizeof(line), "%llu,%lld,%llu,none,0,,,,,,,,,,,,,",
                          static_cast<unsigned long long>(view.sequence),
                          static_cast<long long>(view.received.count()),
                          static_cast<unsigned long long>(view.source_pts));
        } else {
            const auto& target = result->target;
            const auto& scan = result->scan;
            std::snprintf(
                line, sizeof(line),
                "%llu,%lld,%llu,%s,%d,%.1f,%.1f,%u,%.2f,%.3f,%d,%u,%u,%d,%d,%u,%u,%u,%u",
                static_cast<unsigned long long>(result->source.frame_id),
                static_cast<long long>(result->source.received.count()),
                static_cast<unsigned long long>(result->source.source_pts),
                target_kind_text(result->kind), target.valid ? 1 : 0,
                static_cast<double>(target.center.x), static_cast<double>(target.center.y),
                target.area, static_cast<double>(target.radius),
                static_cast<double>(target.quality), target.clipped ? 1 : 0,
                result->missed_frames, scan.candidates, scan.full_frame ? 1 : 0,
                scan.rescanned ? 1 : 0, scan.search_window.x, scan.search_window.y,
                scan.search_window.x + scan.search_window.width,
                scan.search_window.y + scan.search_window.height);
        }
        log->csv_.row("%s", line);
    }

    void close() noexcept { csv_.close(); }
    logging::CsvWriter& writer() noexcept { return csv_; }

private:
    logging::CsvWriter csv_;
};

platform::CameraFactory::Result create_camera_adapter(const void* context) noexcept {
    return board::create_camera(*static_cast<const dart::camera::k230::Camera<4>::Config*>(context));
}

void log_status(
    logging::Logger& log, const camera::FrameOwner& frames,
    const component::DetectorStatus& detector, const component::ServoStatus& servo,
    const recorder::RecorderStatus& recorder, const imu::Session::Stats& imu_stats) noexcept {
    const auto frame_stats = frames.stats();
    const auto recorder_stats = recorder.stats();
    log.begin_batch();
    log.line(logging::Tag::kApp,
             "level=INFO module=app op=status frames=%llu exhausted=%llu servo_writes=%llu "
             "rec_accepted=%llu rec_written=%llu imu_samples=%llu\n",
             static_cast<unsigned long long>(frame_stats.frames),
             static_cast<unsigned long long>(frame_stats.exhausted),
             static_cast<unsigned long long>(servo.writes.load()),
             static_cast<unsigned long long>(recorder_stats.accepted),
             static_cast<unsigned long long>(recorder_stats.written),
             static_cast<unsigned long long>(imu_stats.samples));
    log.line(logging::Tag::kVision,
             "level=INFO module=vision op=status frames=%llu targets=%llu error=%d "
             "span_high_water=%u\n",
             static_cast<unsigned long long>(detector.frames.load()),
             static_cast<unsigned long long>(detector.targets.load()),
             detector.error.load(),
             detector.span_high_water.load());
    log.line(logging::Tag::kRecord,
             "level=INFO module=recorder op=status accepted=%llu written=%llu busy=%llu "
             "timed_out=%llu stopped=%llu\n",
             static_cast<unsigned long long>(recorder_stats.accepted),
             static_cast<unsigned long long>(recorder_stats.written),
             static_cast<unsigned long long>(recorder_stats.busy),
             static_cast<unsigned long long>(recorder_stats.timed_out),
             static_cast<unsigned long long>(recorder_stats.stopped));
    log.end_batch();
}

} // namespace dart::app

int main(int argc, char* argv[]) {
    using namespace dart::app;
    using namespace dart;
    const auto parsed = Arguments::parse(argc, argv);
    if (!parsed)
        return parsed.error();
    const auto& args = *parsed;

    platform::RunControl control{args.seconds};
    platform::WriteControl writes;
    if (!writes.start())
        return 1;
    writes.request_recording(args.record_on && !args.record_auto);

    RecordingTrigger trigger{writes, static_cast<float>(args.record_trigger_accel),
                             args.record_trigger_ms, args.record_duration_ms};

    logging::Logger log{&writes};
    log.set_console(args.log_console);
    if (args.log_path[0] != '\0' && !log.open(args.log_path)) {
        std::fprintf(stderr, "[log] level=ERROR op=start result=failed action=exit\n");
        return 1;
    }

    AppErrorHandler errors{log};
    wire::TargetSlot target;

    platform::CameraFactory camera_factory{create_camera_adapter, &args.camera};
    camera::FrameOwner frames{
        camera_factory, camera::FrameOwnerConfig{args.acquire_ms, args.max_acquire_errors},
        errors};

    imu::OwnerConfig imu_config{};
    imu_config.writes = &writes;
    if (args.imu_log[0] != '\0')
        std::snprintf(imu_config.log_path, sizeof(imu_config.log_path), "%s", args.imu_log);
    if (args.record_auto) {
        imu_config.observer = &RecordingTrigger::observe;
        imu_config.observer_context = &trigger;
    }
    std::unique_ptr<imu::IImu> imu_device;
    if (args.imu_on)
        imu_device = board::create_imu_device(
            board::ImuDeviceConfig{args.imu_bus, args.imu_cs, args.imu_ignore_id}, log);
    imu::Owner imu{std::move(imu_device), imu_config, errors};

    const bool camera_ready = frames.initialize();
    if (!camera_ready)
        log.line(logging::Tag::kCamera,
                 "level=WARN module=camera op=init result=failed action=degraded\n");
    (void)imu.initialize();

    const auto& info = frames.frame_info();
    const bool vision_ready = camera_ready && detection::Detect::Supports(info.format);

    DetectionLog detection_log;
    const bool csv_open = args.det_csv[0] != '\0' && detection_log.open(args.det_csv, &writes);

    component::DetectorStatus detector_status{};
    component::ServoStatus servo_status{};
    recorder::RecorderStatus recorder_status{};

    std::unique_ptr<wire::Component> detector;
    std::unique_ptr<wire::Component> recorder;
    std::unique_ptr<wire::Component> streaming;
    std::unique_ptr<wire::Component> servo;

    if (camera_ready) {
        if (args.record_on) {
            auto config = recording_config(args, info.width, info.height);
            config.video_encoder_factory = &board::create_video_encoder;
            recorder = component::create_recorder(
                config, frames, recorder_status, &writes, errors);
            if (!recorder)
                log.line(logging::Tag::kRecord,
                         "level=ERROR module=recorder op=create result=failed "
                         "action=disable_record\n");
        }
        if (args.wifi_on && info.format == camera::PixelFormat::kY8) {
            streaming = component::create_streaming(
                args.wifi_config, args.wifi_pause_file, info.width, info.height,
                &board::create_wifi_transport, frames, errors);
            if (!streaming)
                log.line(logging::Tag::kWifi,
                         "level=ERROR module=wifi op=start result=failed action=disabled\n");
        } else if (args.wifi_on) {
            log.line(logging::Tag::kWifi,
                     "level=ERROR module=wifi op=start result=disabled reason=format\n");
        }
        if (args.vision_on && vision_ready) {
            auto detect_config = args.detect;
            detector = component::create_detector(
                detect_config, frames, target, detector_status, errors,
                &DetectionLog::observe, csv_open ? &detection_log : nullptr);
            if (!detector)
                log.line(logging::Tag::kVision,
                         "level=ERROR module=vision op=create result=failed action=disabled\n");
        } else if (args.vision_on) {
            log.line(logging::Tag::kVision,
                     "level=ERROR module=vision op=start result=disabled reason=format\n");
        }
    }

    std::unique_ptr<pwm::IPwm> pwm_device;
    if (camera_ready && args.pwm_on && args.vision_on && vision_ready) {
        auto created = board::create_pwm();
        if (created)
            pwm_device = std::move(*created);
        else
            log.line(logging::Tag::kServo,
                     "level=ERROR module=servo op=create result=disabled\n");
        if (pwm_device) {
            auto servo_config = args.servo;
            servo_config.target_timeout = std::chrono::milliseconds{args.servo_timeout_ms};
            if (!args.aim_explicit)
                servo_config.aim = {static_cast<float>(info.width) / 2.0F,
                                    static_cast<float>(info.height) / 2.0F};
            servo = component::create_servo(
                servo_config, imu, target, *pwm_device, servo_status, errors);
            if (!servo)
                log.line(logging::Tag::kServo,
                         "level=ERROR module=servo op=create result=failed action=disabled\n");
        }
    }

    std::array<wire::Component*, 4> components{
        detector.get(), recorder.get(), streaming.get(), servo.get()};
    for (auto* component : components) {
        if (component != nullptr)
            (void)component->initialize();
    }

    (void)frames.start();
    (void)imu.start();
    for (auto* component : components) {
        if (component != nullptr)
            (void)component->start();
    }

    log.line(logging::Tag::kApp,
             "level=INFO module=app op=start camera=%d vision=%d servo=%d recorder=%d "
             "wifi=%d imu=%d\n",
             camera_ready ? 1 : 0, detector != nullptr ? 1 : 0, servo != nullptr ? 1 : 0,
             recorder != nullptr ? 1 : 0, streaming != nullptr ? 1 : 0,
             imu.device_ready() ? 1 : 0);

    auto next_status = Clock::now();
    while (!control.finished()) {
        std::this_thread::sleep_for(std::chrono::milliseconds{20});
        if (Clock::now() < next_status)
            continue;
        log_status(log, frames, detector_status, servo_status, recorder_status, imu.stats());
        next_status = Clock::now() + std::chrono::milliseconds{args.status_ms};
    }

    for (auto it = components.rbegin(); it != components.rend(); ++it) {
        if (*it != nullptr)
            (*it)->stop();
    }
    imu.stop();
    frames.stop();
    log_status(log, frames, detector_status, servo_status, recorder_status, imu.stats());
    detection_log.close();
    log.line(logging::Tag::kApp, "level=INFO module=app op=stop reason=%s\n", control.reason());
    writes.stop();
    platform::notify_launcher_exit();
    return 0;
}
