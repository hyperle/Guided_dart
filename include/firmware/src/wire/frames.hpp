#pragma once

#include <atomic>

#include "camera/frame_view.hpp"
#include "camera/interface.hpp"

// Frame distribution contracts. One owner acquires frames and shares a
// reference-counted handle with any number of sinks; only the owner touches the
// camera release path, and only on its acquisition thread.
namespace dart::wire {

struct FrameControl {
    std::atomic<int> references{0};
    std::atomic<bool> released{false};
};

// Value handle: copying retains the frame, destruction releases one reference.
// The last reference marks the control block released; the owner recycles it and
// returns the underlying camera lease on the acquisition thread.
class FrameHandle {
public:
    FrameHandle() noexcept = default;
    FrameHandle(const camera::FrameView& view, FrameControl* control) noexcept
        : view_(view), control_(control) {
        retain();
    }
    FrameHandle(const FrameHandle& other) noexcept
        : view_(other.view_), control_(other.control_) {
        retain();
    }
    FrameHandle& operator=(const FrameHandle& other) noexcept {
        if (this != &other) {
            reset();
            view_ = other.view_;
            control_ = other.control_;
            retain();
        }
        return *this;
    }
    FrameHandle(FrameHandle&& other) noexcept : view_(other.view_), control_(other.control_) {
        other.control_ = nullptr;
    }
    FrameHandle& operator=(FrameHandle&& other) noexcept {
        if (this != &other) {
            reset();
            view_ = other.view_;
            control_ = other.control_;
            other.control_ = nullptr;
        }
        return *this;
    }
    ~FrameHandle() { reset(); }

    void reset() noexcept {
        if (control_ == nullptr)
            return;
        if (control_->references.fetch_sub(1, std::memory_order_acq_rel) == 1)
            control_->released.store(true, std::memory_order_release);
        control_ = nullptr;
        view_ = camera::FrameView{};
    }

    const camera::FrameView& view() const noexcept { return view_; }
    bool valid() const noexcept { return control_ != nullptr; }

private:
    void retain() noexcept {
        if (control_ != nullptr)
            control_->references.fetch_add(1, std::memory_order_relaxed);
    }

    camera::FrameView view_{};
    FrameControl* control_ = nullptr;
};

class FrameSink {
public:
    virtual ~FrameSink() = default;
    // Runs on the owner thread: copy or drop the handle without blocking.
    virtual void on_frame(const FrameHandle& handle) noexcept = 0;
};

class FrameSource {
public:
    virtual ~FrameSource() = default;
    virtual const camera::FrameInfo& frame_info() const noexcept = 0;
    // Subscriptions are taken during initialize and released during shutdown.
    virtual bool subscribe(FrameSink& sink) noexcept = 0;
    virtual void unsubscribe(FrameSink& sink) noexcept = 0;
};

class Subscription final {
public:
    Subscription() noexcept = default;
    Subscription(FrameSource& source, FrameSink& sink) noexcept {
        (void)activate(source, sink);
    }
    ~Subscription() { reset(); }
    Subscription(const Subscription&) = delete;
    Subscription& operator=(const Subscription&) = delete;
    Subscription(Subscription&& other) noexcept : source_(other.source_), sink_(other.sink_) {
        other.source_ = nullptr;
        other.sink_ = nullptr;
    }
    Subscription& operator=(Subscription&& other) noexcept {
        if (this != &other) {
            reset();
            source_ = other.source_;
            sink_ = other.sink_;
            other.source_ = nullptr;
            other.sink_ = nullptr;
        }
        return *this;
    }

    bool activate(FrameSource& source, FrameSink& sink) noexcept {
        if (source_ != nullptr || !source.subscribe(sink))
            return false;
        source_ = &source;
        sink_ = &sink;
        return true;
    }
    void reset() noexcept {
        if (source_ != nullptr)
            source_->unsubscribe(*sink_);
        source_ = nullptr;
        sink_ = nullptr;
    }
    bool valid() const noexcept { return source_ != nullptr; }

private:
    FrameSource* source_ = nullptr;
    FrameSink* sink_ = nullptr;
};

} // namespace dart::wire
