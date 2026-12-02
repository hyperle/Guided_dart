#include "src/component.hpp"

#include <chrono>
#include <new>

namespace dart::component {

class Detector final : public wire::Component, public camera::FrameConsumer {
public:
    Detector(const detection::Detect::Config& config, camera::FrameReleasePort& release,
             wire::TargetSink& target, DetectorStatus& status, ResultObserver observer,
             void* observer_context, wire::ErrorHandler& errors) noexcept
        : wire::Component("detector", 0.0, errors), settings_(config), release_(release),
          target_(target), status_(status), observer_(observer), observer_context_(observer_context),
          detect_(config),
          track_(config.light, config.armor, config.track, config.roi) {}
    ~Detector() override { stop(); }

    /* 采集线程调用：只入队，不做识别。
     *
     * 上一帧还没被取走时**用新帧替换它**（而不是拒绝新帧）：实时引导要的是最新
     * 画面，被挤掉的旧帧按正常归还路径还回池槽。板上实测这能把"因上一帧未取走
     * 而丢弃"的帧从 ~0.9% 降到 0（119 fps，采集侧已无丢帧）。
     * 替换下来的租约在锁外归还：release_frame 只入队，不会阻塞采集线程。 */
    bool on_frame(camera::FrameLease&& lease) noexcept override {
        camera::FrameLease superseded;
        {
            std::lock_guard lock(frame_mutex_);
            superseded = std::move(pending_);
            pending_ = std::move(lease);
        }
        if (superseded.valid())
            release_.release_frame(std::move(superseded));
        frame_ready_.notify_one();
        return true;
    }

private:
    bool on_initialize() noexcept override {
        const auto prepared = detect_.Prepare(camera::kFrameInfo);
        if (!prepared) {
            status_.error.store(static_cast<int>(prepared.error()));
            return fail("prepare", "detector prepare failed", static_cast<int>(prepared.error()));
        }
        track_.Reset();
        return true;
    }

    bool on_step() noexcept override {
        camera::FrameLease lease;
        {
            std::unique_lock lock(frame_mutex_);
            frame_ready_.wait_for(lock, kFrameWait, [this] {
                return pending_.valid() || stopping_.load(std::memory_order_acquire);
            });
            lease = std::move(pending_);
        }
        if (!lease.valid())
            return true;
        ++status_.frames;

        auto detected = detect_.update(lease.view(), track_);
        if (!detected) {
            status_.error.store(static_cast<int>(detected.error()));
            /* 失败也要把帧交还，否则池槽永久泄漏。 */
            release_.release_frame(std::move(lease));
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
            observer_(observer_context_, lease.view(), &*detected);
        /* 处理完把帧交给 router：它按 recorder 优先转交，都不接收就归还池槽。 */
        release_.release_frame(std::move(lease));
        return true;
    }

    void on_stop_request() noexcept override {
        stopping_.store(true, std::memory_order_release);
        std::lock_guard lock(frame_mutex_);
        frame_ready_.notify_one();
    }

    void on_shutdown() noexcept override {
        camera::FrameLease pending;
        {
            std::lock_guard lock(frame_mutex_);
            pending = std::move(pending_);
        }
        /* 还在手上的帧从这里交回，避免相机停流时报"仍有租约"。 */
        if (pending.valid())
            release_.release_frame(std::move(pending));
        track_.Reset();
    }

    static constexpr std::chrono::milliseconds kFrameWait{200};

    detection::Detect::Config settings_;
    camera::FrameReleasePort& release_;
    wire::TargetSink& target_;
    DetectorStatus& status_;
    ResultObserver observer_ = nullptr;
    void* observer_context_ = nullptr;
    detection::Detect detect_;
    detection::Track track_;
    std::mutex frame_mutex_;
    std::condition_variable frame_ready_;
    camera::FrameLease pending_{};
    std::atomic<bool> stopping_{false};
};

DetectorInstance create_detector(
    const detection::Detect::Config& config, camera::FrameReleasePort& release,
    wire::TargetSink& target, DetectorStatus& status, wire::ErrorHandler& errors,
    ResultObserver observer, void* observer_context) noexcept {
    DetectorInstance instance{};
    auto* component = new (std::nothrow) Detector(
        config, release, target, status, observer, observer_context, errors);
    if (component == nullptr)
        return instance;
    instance.consumer = component;
    instance.component = std::unique_ptr<wire::Component>{component};
    return instance;
}

} // namespace dart::component
