#include "src/recorder/frame_channel.hpp"

#include <new>
#include <utility>

namespace dart::recorder {

bool FrameChannel::prepare(const Config& config, RecorderStatus& status) noexcept {
    if (prepared_ && !quiescent())
        return false;
    events_.reset(new (std::nothrow) FrameEvent[config.event_slots]);
    if (!events_)
        return false;
    config_ = config;
    sampler_ = Record::Sampler{config.fps};
    status_ = &status;
    event_head_ = event_tail_ = event_count_ = 0;
    prepared_ = true;
    return true;
}

void FrameChannel::offer(wire::FrameHandle handle) noexcept {
    if (!prepared_ || status_ == nullptr)
        return;
    FrameEvent event{};
    event.input_index = status_->input_.fetch_add(1, std::memory_order_relaxed) + 1;
    const auto& view = handle.view();
    const bool valid = handle.valid() && view.valid();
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
        return;
    }
    if (!accepting_) {
        event.decision = EventDecision::kStopped;
        ++status_->stopped_;
        enqueue_event(event);
        return;
    }
    if (!valid) {
        event.decision = EventDecision::kInvalidFrame;
        ++status_->invalid_;
        enqueue_event(event);
        return;
    }
    if (!sampler_.due(view.received)) {
        event.decision = EventDecision::kDownsampled;
        ++status_->downsampled_;
        enqueue_event(event);
        return;
    }
    if (status_->buffered_.load(std::memory_order_acquire) >= config_.queue_slots) {
        event.decision = EventDecision::kBufferFull;
        ++status_->busy_;
        ++status_->buffer_dropped_;
        enqueue_event(event);
        return;
    }
    // The newest frame wins: a still-pending frame is superseded and counted.
    if (pending_)
        ++status_->busy_;
    event.decision = EventDecision::kAccepted;
    frame_ = Frame{std::move(handle), event, std::chrono::steady_clock::now()};
    pending_ = true;
    status_->queued_ = 1;
    status_->queue_high_water_ = 1;
    ++status_->accepted_;
    enqueue_event(event);
}

FrameChannel::Frame FrameChannel::take() noexcept {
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

void FrameChannel::complete() noexcept {
    std::lock_guard lock(mutex_);
    held_ = false;
}

bool FrameChannel::quiescent() const noexcept {
    std::lock_guard lock(mutex_);
    return !pending_ && !held_;
}

void FrameChannel::open() noexcept {
    std::lock_guard lock(mutex_);
    sampler_.reset();
    accepting_ = true;
    status_->active_.store(true, std::memory_order_release);
}

void FrameChannel::close() noexcept {
    std::lock_guard lock(mutex_);
    accepting_ = false;
    status_->active_.store(false, std::memory_order_release);
}

bool FrameChannel::accepting() const noexcept {
    return accepting_;
}

bool FrameChannel::pop_event(FrameEvent& event) noexcept {
    std::lock_guard lock(event_mutex_);
    if (event_count_ == 0)
        return false;
    event = events_[event_head_];
    event_head_ = (event_head_ + 1) % config_.event_slots;
    --event_count_;
    return true;
}

void FrameChannel::record_event(const FrameEvent& event) noexcept {
    enqueue_event(event);
}

void FrameChannel::enqueue_event(const FrameEvent& event) noexcept {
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
