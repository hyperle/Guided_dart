#include <string_view>

#include <array>
#include <chrono>
#include <cstdio>
#include <memory>
#include <thread>
#include <utility>

#include "board/k230.hpp"
#include "camera/interface.hpp"
#include "imu/owner.hpp"
#include "logging/csv_writer.hpp"
#include "logging/logger.hpp"
#include "src/app/config.hpp"
#include "src/app/recording_trigger.hpp"
#include "src/component.hpp"
#include "src/app/frame_router.hpp"
#include "system/launcher_exit.hpp"
#include "system/run_control.hpp"
#include "system/write_control.hpp"
#include "wire/latest_slot.hpp"

namespace dart::app {

using Clock = std::chrono::steady_clock;

/* 录像配置：几何与输出目录来自编译期常量，其余沿用 recorder::Config 的默认值。
 * 这里只做装配，不复制参数真值。 */
recorder::Config recording_config(std::uint32_t width, std::uint32_t height) noexcept {
    recorder::Config cfg{};
    cfg.width = width;
    cfg.height = height;
    cfg.output_directory = config::kRecordRoot;
    cfg.video_encoder_factory = &board::create_video_encoder;
    const std::string_view root{config::kRecordRoot};
    if (root == "/data" || root.starts_with("/data/"))
        cfg.max_storage_bytes = recorder::Config::kMaxStorageBytes;
    return cfg;
}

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

// 识别关闭时的空环节：帧不经过识别，直接进入转交策略，录像仍可用。
class PassthroughConsumer final : public camera::FrameConsumer {
public:
    explicit PassthroughConsumer(camera::FrameReleasePort& release) noexcept
        : release_(release) {}

    bool on_frame(camera::FrameLease&& lease) noexcept override {
        release_.release_frame(std::move(lease));
        return true;
    }

private:
    camera::FrameReleasePort& release_;
};

void log_status(
    logging::Logger& log, const camera::FrameSource& frames,
    const FrameRouter& router, const component::DetectorStatus& detector,
    const component::ServoStatus& servo, const recorder::RecorderStatus& recorder,
    const imu::Session::Stats& imu_stats) noexcept {
    const auto frame_stats = frames.stats();
    const auto router_stats = router.stats();
    const auto recorder_stats = recorder.stats();
    log.begin_batch();
    log.line(logging::Tag::kApp,
             "level=INFO module=app op=status frames=%llu timeouts=%llu exhausted=%llu "
             "dropped=%llu errors=%llu routed=%llu released=%llu servo_writes=%llu "
             "rec_accepted=%llu rec_written=%llu imu_samples=%llu\n",
             static_cast<unsigned long long>(frame_stats.frames),
             static_cast<unsigned long long>(frame_stats.timeouts),
             static_cast<unsigned long long>(frame_stats.exhausted),
             static_cast<unsigned long long>(frame_stats.dropped),
             static_cast<unsigned long long>(frame_stats.errors),
             static_cast<unsigned long long>(router_stats.routed),
             static_cast<unsigned long long>(router_stats.released),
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
             static_cast<unsigned long long>(detector.span_high_water.load()));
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

int main() {
    using namespace dart::app;
    using namespace dart;
    platform::RunControl control{config::kRunSeconds};
    platform::WriteControl writes;
    if (!writes.start())
        return 1;
    writes.request_recording(config::kEnableRecorder && !config::kEnableAutoRecord);

    RecordingTrigger trigger{writes, static_cast<float>(config::kTriggerAccel),
                             config::kTriggerMs, config::kTriggerDurationMs};

    logging::Logger log{&writes};
    log.set_console(config::kLogConsole);
    if (config::kLogPath[0] != '\0' && !log.open(config::kLogPath)) {
        std::fprintf(stderr, "[log] level=ERROR op=start result=failed action=exit\n");
        return 1;
    }

    AppErrorHandler errors{log};
    wire::TargetSlot target;

    // 1. 转交策略：注册顺序就是优先级（recorder 优先，其次 wifi）。
    FrameRouter router;

    component::DetectorStatus detector_status{};
    component::ServoStatus servo_status{};
    recorder::RecorderStatus recorder_status{};

    component::RecorderInstance recorder_instance{};
    component::StreamingInstance streaming_instance{};
    component::DetectorInstance detector_instance{};

    if (config::kEnableRecorder) {
        auto recording = recording_config(camera::kFrameInfo.width, camera::kFrameInfo.height);
        recorder_instance = component::create_recorder(recording, recorder_status, &writes, errors);
        if (recorder_instance.component && recorder_instance.port) {
            (void)router.attach(*recorder_instance.port);
        } else {
            log.line(logging::Tag::kRecord,
                     "level=ERROR module=recorder op=create result=failed "
                     "action=disable_record\n");
        }
    }

    if (config::kEnableWifi) {
        streaming_instance = component::create_streaming(
            config::kWifiConfig, config::kWifiPauseFile, camera::kFrameInfo.width,
            camera::kFrameInfo.height, &board::create_wifi_transport, errors);
        if (streaming_instance.component && streaming_instance.port) {
            (void)router.attach(*streaming_instance.port);
        } else {
            log.line(logging::Tag::kWifi,
                     "level=ERROR module=wifi op=start result=failed action=disabled\n");
        }
    }

    DetectionLog detection_log;
    const bool csv_open =
        config::kDetectionCsv[0] != '\0' && detection_log.open(config::kDetectionCsv, &writes);

    // 2. 识别：帧的必经环节，处理完把帧交给 router。
    if (config::kEnableVision) {
        detection::Detect::Config detect_config{};
        detector_instance = component::create_detector(
            detect_config, router, target, detector_status, errors, &DetectionLog::observe,
            csv_open ? &detection_log : nullptr);
        if (!detector_instance.component) {
            log.line(logging::Tag::kVision,
                     "level=ERROR module=vision op=create result=failed action=disabled\n");
        }
    }

    // 3. 采集：唯一的 VICAP / 2D 线程，交付给识别（或空环节）。
    std::unique_ptr<PassthroughConsumer> passthrough;
    camera::FrameConsumer* consumer = detector_instance.consumer;
    if (consumer == nullptr) {
        passthrough = std::make_unique<PassthroughConsumer>(router);
        consumer = passthrough.get();
    }

    /* 相机配置保持组件默认值：曝光/增益/超时/连续错误上限都在
     * camera::FrameOwnerConfig 里，装配层不覆盖。 */
    auto created_frames = camera::create_frame_owner(camera::FrameOwnerConfig{}, *consumer);
    if (!created_frames) {
        log.line(logging::Tag::kCamera,
                 "level=ERROR module=camera op=create result=failed code=%d native=%d "
                 "action=degraded\n",
                 created_frames.error().code, created_frames.error().native);
        return 1;
    }
    std::unique_ptr<camera::FrameSource> frames = std::move(*created_frames);

    std::unique_ptr<imu::IImu> imu_device;
    if (config::kEnableImu)
        imu_device = board::create_imu_device(
            board::ImuDeviceConfig{config::kImuBus, config::kImuCs, config::kImuIgnoreId}, log);
    imu::OwnerConfig imu_config{};
    imu_config.writes = &writes;
    if (config::kImuLogPath[0] != '\0')
        std::snprintf(
            imu_config.log_path, sizeof(imu_config.log_path), "%s", config::kImuLogPath);
    if (config::kEnableAutoRecord) {
        imu_config.observer = &RecordingTrigger::observe;
        imu_config.observer_context = &trigger;
    }
    imu::Owner imu{std::move(imu_device), imu_config, errors};

    std::unique_ptr<wire::Component> servo;
    std::unique_ptr<pwm::IPwm> pwm_device;
    if (config::kEnablePwm && detector_instance.component != nullptr) {
        auto created = board::create_pwm();
        if (created)
            pwm_device = std::move(*created);
        else
            log.line(logging::Tag::kServo,
                     "level=ERROR module=servo op=create result=disabled\n");
        if (pwm_device) {
            /* 组件默认值 + 编译期几何推导的瞄准点；没有第二处可配值。 */
            auto servo_config = component::ServoConfig{};
            servo_config.aim = {static_cast<float>(camera::kFrameInfo.width) / 2.0F,
                                static_cast<float>(camera::kFrameInfo.height) / 2.0F};
            servo = component::create_servo(
                servo_config, imu, target, *pwm_device, servo_status, errors);
            if (!servo)
                log.line(logging::Tag::kServo,
                         "level=ERROR module=servo op=create result=failed action=disabled\n");
        }
    }

    (void)imu.initialize();

    std::array<wire::Component*, 4> components{
        detector_instance.component.get(), recorder_instance.component.get(),
        streaming_instance.component.get(), servo.get()};
    for (auto* component : components) {
        if (component != nullptr)
            (void)component->initialize();
    }

    // 采集线程先起：它在池有空槽时取帧，随后由各组件各自消费。
    if (const auto started = frames->start(); !started) {
        log.line(logging::Tag::kCamera,
                 "level=ERROR module=camera op=start result=failed code=%d native=%d "
                 "action=exit\n",
                 started.error().code, started.error().native);
        return 1;
    }
    (void)imu.start();
    for (auto* component : components) {
        if (component != nullptr)
            (void)component->start();
    }

    log.line(logging::Tag::kApp,
             "level=INFO module=app op=start camera=1 vision=%d servo=%d recorder=%d "
             "wifi=%d imu=%d\n",
             detector_instance.component != nullptr ? 1 : 0, servo != nullptr ? 1 : 0,
             recorder_instance.component != nullptr ? 1 : 0,
             streaming_instance.component != nullptr ? 1 : 0, imu.device_ready() ? 1 : 0);

    auto next_status = Clock::now();
    while (!control.finished()) {
        std::this_thread::sleep_for(std::chrono::milliseconds{20});
        if (Clock::now() < next_status)
            continue;
        log_status(log, *frames, router, detector_status, servo_status, recorder_status,
                   imu.stats());
        next_status = Clock::now() + std::chrono::milliseconds{config::kStatusPeriodMs};
    }

    // 先停消费者（释放手上的租约），再停采集线程，最后析构相机。
    for (auto it = components.rbegin(); it != components.rend(); ++it) {
        if (*it != nullptr)
            (*it)->stop();
    }
    imu.stop();
    if (const auto stopped = frames->stop(); !stopped)
        log.line(logging::Tag::kCamera,
                 "level=ERROR module=camera op=stop result=failed code=%d native=%d\n",
                 stopped.error().code, stopped.error().native);
    log_status(log, *frames, router, detector_status, servo_status, recorder_status,
               imu.stats());
    detection_log.close();
    log.line(logging::Tag::kApp, "level=INFO module=app op=stop reason=%s\n", control.reason());
    writes.stop();
    platform::notify_launcher_exit();
    return 0;
}
