#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <new>

#include "camera/frame_lease.hpp"
#include "recorder/config.hpp"
#include "src/recorder/record.hpp"

namespace dart::recorder {

class RecorderStatus;

/* Recorder-local queue. The router offers the newest frame on the detector thread;
 * the recorder thread takes it. A frame that is superseded before it is taken is
 * dropped and counted. Bounded CSV events use their own ring.
 */
class FrameChannel final {
public:
    struct Frame {
        camera::FrameLease handle{};
        FrameEvent event{};
        std::chrono::steady_clock::time_point queued_at{};
    };

    bool prepare(const Config& config, RecorderStatus& status) noexcept;
    /* 非阻塞尝试接收。返回 false 时没有移动租约，由转交方继续找下一个。 */
    bool offer(camera::FrameLease&& lease) noexcept;
    Frame take() noexcept;
    void complete() noexcept;
    bool quiescent() const noexcept;
    void open() noexcept;
    void close() noexcept;
    bool accepting() const noexcept;
    bool pop_event(FrameEvent& event) noexcept;
    void record_event(const FrameEvent& event) noexcept;

private:
    void enqueue_event(const FrameEvent& event) noexcept;

    Config config_{};
    Record::Sampler sampler_{};
    RecorderStatus* status_ = nullptr;
    mutable std::mutex mutex_, event_mutex_;
    Frame frame_{};
    std::unique_ptr<FrameEvent[]> events_{};
    std::uint32_t event_head_ = 0, event_tail_ = 0, event_count_ = 0;
    bool pending_ = false, held_ = false, accepting_ = false, prepared_ = false;
};

inline bool FrameChannel::prepare(const Config& config, RecorderStatus& status) noexcept {
    config_ = config;
    events_.reset(new (std::nothrow) FrameEvent[config.event_slots]);
    if (!events_)
        return false;
    sampler_ = Record::Sampler{config.fps};
    status_ = &status;
    event_head_ = event_tail_ = event_count_ = 0;
    prepared_ = true;
    return true;
}

inline bool FrameChannel::offer(camera::FrameLease&& lease) noexcept {
    if (!prepared_ || status_ == nullptr || !lease.valid())
        return false;

    const auto& view = lease.view();
    FrameEvent event{};
    event.input_index = status_->input_.fetch_add(1, std::memory_order_relaxed) + 1;
    const bool valid = view.valid();
    if (valid) {
        event.source_sequence = view.sequence;
        event.source_pts = view.source_pts;
        event.received_us = view.received.count();
        event.source_pts_timebase_validated = view.source_pts_timebase_validated;
    }

    std::unique_lock lock(mutex_, std::try_to_lock);
    if (!lock.owns_lock()) {
        event.decision = EventDecision::kBusy;
        ++status_->busy_;
        enqueue_event(event);
        return false;
    }
    if (!accepting_) {
        event.decision = EventDecision::kStopped;
        ++status_->stopped_;
        enqueue_event(event);
        return false;
    }
    if (!valid) {
        event.decision = EventDecision::kInvalidFrame;
        ++status_->invalid_;
        enqueue_event(event);
        return false;
    }
    if (!sampler_.due(view.received)) {
        event.decision = EventDecision::kDownsampled;
        ++status_->downsampled_;
        enqueue_event(event);
        return false;
    }
    if (status_->buffered_.load(std::memory_order_acquire) >= config_.queue_slots) {
        event.decision = EventDecision::kBufferFull;
        ++status_->busy_;
        ++status_->buffer_dropped_;
        enqueue_event(event);
        return false;
    }
    /* The newest frame wins: a still-pending frame is superseded and counted. */
    if (pending_)
        ++status_->busy_;
    event.decision = EventDecision::kAccepted;
    frame_ = Frame{std::move(lease), event, std::chrono::steady_clock::now()};
    pending_ = true;
    status_->queued_ = 1;
    status_->queue_high_water_ = 1;
    ++status_->accepted_;
    enqueue_event(event);
    return true;
}

inline FrameChannel::Frame FrameChannel::take() noexcept {
    std::lock_guard lock(mutex_);
    if (!pending_)
        return {};
    Frame result{std::move(frame_.handle), frame_.event, frame_.queued_at};
    frame_ = {};
    pending_ = false;
    held_ = true;
    status_->queued_ = 0;
    return result;
}

inline void FrameChannel::complete() noexcept {
    std::lock_guard lock(mutex_);
    held_ = false;
}

inline bool FrameChannel::quiescent() const noexcept {
    std::lock_guard lock(mutex_);
    return !pending_ && !held_;
}

inline void FrameChannel::open() noexcept {
    std::lock_guard lock(mutex_);
    sampler_.reset();
    accepting_ = true;
    status_->active_.store(true, std::memory_order_release);
}

inline void FrameChannel::close() noexcept {
    std::lock_guard lock(mutex_);
    accepting_ = false;
    status_->active_.store(false, std::memory_order_release);
}

inline bool FrameChannel::accepting() const noexcept { return accepting_; }

inline bool FrameChannel::pop_event(FrameEvent& event) noexcept {
    std::lock_guard lock(event_mutex_);
    if (event_count_ == 0)
        return false;
    event = events_[event_head_];
    event_head_ = (event_head_ + 1) % config_.event_slots;
    --event_count_;
    return true;
}

inline void FrameChannel::record_event(const FrameEvent& event) noexcept { enqueue_event(event); }

inline void FrameChannel::enqueue_event(const FrameEvent& event) noexcept {
    if (!prepared_)
        return;
    std::unique_lock lock(event_mutex_, std::try_to_lock);
    if (!lock.owns_lock() || event_count_ == config_.event_slots) {
        if (status_ != nullptr)
            ++status_->event_dropped_;
        return;
    }
    events_[event_tail_] = event;
    event_tail_ = (event_tail_ + 1) % config_.event_slots;
    ++event_count_;
}

} // namespace dart::recorder
