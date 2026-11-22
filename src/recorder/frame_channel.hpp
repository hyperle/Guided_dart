#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>

#include "recorder/config.hpp"
#include "src/recorder/record.hpp"
#include "wire/frames.hpp"

namespace dart::recorder {

class RecorderStatus;

// Recorder-local queue. The frame owner offers the newest frame on its thread;
// the recorder thread takes it. A frame that is superseded before it is taken is
// dropped and counted. Bounded CSV events use their own ring.
class FrameChannel final {
public:
    struct Frame {
        wire::FrameHandle handle{};
        FrameEvent event{};
        std::chrono::steady_clock::time_point queued_at{};
    };

    bool prepare(const Config& config, RecorderStatus& status) noexcept;
    void offer(wire::FrameHandle handle) noexcept;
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

} // namespace dart::recorder
