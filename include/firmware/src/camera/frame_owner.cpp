#include "camera/frame_owner.hpp"

#include <algorithm>
#include <chrono>
#include <thread>
#include <utility>

namespace dart::camera {

FrameOwner::FrameOwner(platform::CameraFactory factory, const FrameOwnerConfig& config,
                       wire::ErrorHandler& errors) noexcept
    : wire::Component("camera", 0.0, errors), factory_(factory), config_(config) {}

const FrameInfo& FrameOwner::frame_info() const noexcept {
    return info_;
}

bool FrameOwner::subscribe(wire::FrameSink& sink) noexcept {
    std::lock_guard lock(subscribers_mutex_);
    if (subscriber_count_ == subscribers_.size())
        return false;
    subscribers_[subscriber_count_++] = &sink;
    return true;
}

void FrameOwner::unsubscribe(wire::FrameSink& sink) noexcept {
    std::lock_guard lock(subscribers_mutex_);
    for (std::uint32_t i = 0; i < subscriber_count_; ++i) {
        if (subscribers_[i] != &sink)
            continue;
        subscribers_[i] = subscribers_[subscriber_count_ - 1];
        --subscriber_count_;
        return;
    }
}

FrameOwner::Stats FrameOwner::stats() const noexcept {
    return Stats{frames_.load(std::memory_order_relaxed),
                 exhausted_.load(std::memory_order_relaxed),
                 release_errors_.load(std::memory_order_relaxed)};
}

bool FrameOwner::on_initialize() noexcept {
    if (!factory_)
        return fail("camera", "factory unavailable", 0);
    auto created = factory_();
    if (!created)
        return fail("camera", "create failed", 0);
    camera_ = std::move(*created);
    if (!camera_)
        return fail("camera", "create failed", 0);
    info_ = camera_->frame_info();
    if (!camera_->start())
        return fail("camera", "start failed", 0);
    return true;
}

bool FrameOwner::on_step() noexcept {
    drain_releases();

    auto acquired = camera_->acquire(std::chrono::milliseconds{config_.acquire_timeout_ms});
    if (!acquired) {
        ++consecutive_errors_;
        if (consecutive_errors_ >= config_.max_acquire_errors)
            return fail("acquire", "camera acquire failed", 0);
        return true;
    }
    consecutive_errors_ = 0;

    if (acquired->status == AcquireStatus::kLeaseExhausted) {
        ++exhausted_;
        return true;
    }
    if (acquired->status != AcquireStatus::kFrame || !acquired->lease.valid())
        return true;

    std::int32_t slot = -1;
    for (std::uint32_t i = 0; i < entries_.size(); ++i) {
        if (!entries_[i].used) {
            slot = static_cast<std::int32_t>(i);
            break;
        }
    }
    if (slot < 0) {
        ++exhausted_;
        return true; // The lease destructor returns the frame to the camera.
    }

    auto& entry = entries_[static_cast<std::size_t>(slot)];
    entry.used = true;
    entry.control.references.store(0, std::memory_order_relaxed);
    entry.control.released.store(false, std::memory_order_relaxed);
    entry.lease = std::move(acquired->lease);
    const auto& view = entry.lease.view();
    publish(view, entry.control);
    ++frames_;
    return true;
}

void FrameOwner::publish(const FrameView& view, wire::FrameControl& control) noexcept {
    std::lock_guard lock(subscribers_mutex_);
    for (std::uint32_t i = 0; i < subscriber_count_; ++i) {
        wire::FrameHandle handle{view, &control};
        subscribers_[i]->on_frame(handle);
    }
}

void FrameOwner::drain_releases() noexcept {
    for (auto& entry : entries_) {
        if (!entry.used)
            continue;
        if (entry.control.references.load(std::memory_order_acquire) != 0
            || !entry.control.released.load(std::memory_order_acquire))
            continue;
        if (const auto released = entry.lease.release(); !released)
            ++release_errors_;
        entry.lease = FrameLease{};
        entry.used = false;
    }
}

void FrameOwner::on_shutdown() noexcept {
    // Subscribers already stopped and dropped their handles; drain before the
    // camera stops so it does not report outstanding leases.
    for (unsigned retry = 0; retry < 500; ++retry) {
        drain_releases();
        const bool outstanding = std::any_of(entries_.begin(), entries_.end(),
                                             [](const Entry& entry) { return entry.used; });
        if (!outstanding)
            break;
        std::this_thread::sleep_for(std::chrono::milliseconds{1});
    }
    if (camera_)
        (void)camera_->stop();
    camera_.reset();
}

} // namespace dart::camera
