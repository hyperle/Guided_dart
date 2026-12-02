#pragma once

#include <chrono>
#include <mutex>

#include "wire/blackboard.hpp"

namespace dart::wire {

// Latest-value channel for the detector target: one publisher, any number of
// readers. Each reader gets a value snapshot; the lock covers one small copy.
class TargetSlot final : public TargetSink, public TargetSource {
public:
    void publish(Point point) noexcept override {
        std::lock_guard lock(mutex_);
        snapshot_.point = point;
        ++snapshot_.sequence;
        snapshot_.published_at = std::chrono::steady_clock::now();
    }

    TargetSnapshot read() const noexcept override {
        std::lock_guard lock(mutex_);
        return snapshot_;
    }

private:
    mutable std::mutex mutex_;
    TargetSnapshot snapshot_{};
};

} // namespace dart::wire
