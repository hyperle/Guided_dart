#include "src/component.hpp"

#include <chrono>
#include <new>

namespace dart::component {

class Detector final : public wire::Component, public wire::FrameSink {
public:
    Detector(const detection::Detect::Config& config, wire::FrameSource& frames,
             wire::TargetSink& target, DetectorStatus& status, ResultObserver observer,
             void* observer_context, wire::ErrorHandler& errors) noexcept
        : wire::Component("detector", 0.0, errors), settings_(config), frames_(frames),
          target_(target), status_(status), observer_(observer), observer_context_(observer_context),
          detect_(config),
          track_(config.light, config.armor, config.track, config.roi) {}
    ~Detector() override { stop(); }

    void on_frame(const wire::FrameHandle& handle) noexcept override {
        std::lock_guard lock(frame_mutex_);
        pending_ = handle;
        frame_ready_.notify_one();
    }

private:
    bool on_initialize() noexcept override {
        const auto prepared = detect_.Prepare(frames_.frame_info());
        if (!prepared) {
            status_.error.store(static_cast<int>(prepared.error()));
            return fail("prepare", "detector prepare failed", static_cast<int>(prepared.error()));
        }
        track_.Reset();
        if (!subscription_.activate(frames_, *this))
            return fail("subscribe", "frame subscription failed", 0);
        return true;
    }

    bool on_step() noexcept override {
        wire::FrameHandle handle;
        {
            std::unique_lock lock(frame_mutex_);
            frame_ready_.wait_for(lock, kFrameWait, [this] {
                return pending_.valid() || stopping_.load(std::memory_order_acquire);
            });
            handle = pending_;
            pending_.reset();
        }
        if (!handle.valid())
            return true;
        ++status_.frames;

        auto detected = detect_.update(handle.view(), track_);
        if (!detected) {
            status_.error.store(static_cast<int>(detected.error()));
            return fail("detect", "detection failed", static_cast<int>(detected.error()));
        }
        status_.error.store(0);
        status_.span_high_water.store(detect_.span_high_water());

        wire::Point coordinate{-1.0F, -1.0F};
        if (detected->target.valid) {
            coordinate = wire::Point{detected->target.center.x, detected->target.center.y};
            ++status_.targets;
        }
        target_.publish(coordinate);
        ++status_.publishes;
        if (observer_ != nullptr)
            observer_(observer_context_, handle.view(), &*detected);
        return true;
    }

    void on_stop_request() noexcept override {
        stopping_.store(true, std::memory_order_release);
        std::lock_guard lock(frame_mutex_);
        frame_ready_.notify_one();
    }

    void on_shutdown() noexcept override {
        subscription_.reset();
        {
            std::lock_guard lock(frame_mutex_);
            pending_.reset();
        }
        track_.Reset();
    }

    static constexpr std::chrono::milliseconds kFrameWait{200};

    detection::Detect::Config settings_;
    wire::FrameSource& frames_;
    wire::TargetSink& target_;
    DetectorStatus& status_;
    ResultObserver observer_ = nullptr;
    void* observer_context_ = nullptr;
    detection::Detect detect_;
    detection::Track track_;
    wire::Subscription subscription_{};
    std::mutex frame_mutex_;
    std::condition_variable frame_ready_;
    wire::FrameHandle pending_{};
    std::atomic<bool> stopping_{false};
};

std::unique_ptr<wire::Component> create_detector(
    const detection::Detect::Config& config, wire::FrameSource& frames,
    wire::TargetSink& target, DetectorStatus& status, wire::ErrorHandler& errors,
    ResultObserver observer, void* observer_context) noexcept {
    auto* component = new (std::nothrow) Detector(
        config, frames, target, status, observer, observer_context, errors);
    if (component == nullptr)
        return {};
    return std::unique_ptr<wire::Component>{component};
}

} // namespace dart::component
