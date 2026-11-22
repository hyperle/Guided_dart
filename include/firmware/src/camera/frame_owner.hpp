#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>

#include "camera/frame_lease.hpp"
#include "camera/interface.hpp"
#include "system/device_services.hpp"
#include "wire/component.hpp"
#include "wire/frames.hpp"

namespace dart::camera {

struct FrameOwnerConfig {
    std::uint32_t acquire_timeout_ms = 200;
    std::uint32_t max_acquire_errors = 8;
};

// Sole VICAP/VB owner: acquires frames on its own thread, shares reference
// counted views with subscribed sinks and returns leases to the camera on this
// same thread after the last handle is gone.
class FrameOwner final : public wire::Component, public wire::FrameSource {
public:
    static constexpr std::uint32_t kMaxSubscribers = 4;
    static constexpr std::uint32_t kMaxFrames = 8;

    FrameOwner(platform::CameraFactory factory, const FrameOwnerConfig& config,
               wire::ErrorHandler& errors) noexcept;
    ~FrameOwner() override { stop(); }

    const FrameInfo& frame_info() const noexcept override;
    bool subscribe(wire::FrameSink& sink) noexcept override;
    void unsubscribe(wire::FrameSink& sink) noexcept override;

    struct Stats {
        std::uint64_t frames = 0, exhausted = 0, release_errors = 0;
    };
    Stats stats() const noexcept;

    FrameOwner(const FrameOwner&) = delete;
    FrameOwner& operator=(const FrameOwner&) = delete;

private:
    bool on_initialize() noexcept override;
    bool on_step() noexcept override;
    void on_shutdown() noexcept override;

    void publish(const FrameView& view, wire::FrameControl& control) noexcept;
    void drain_releases() noexcept;

    platform::CameraFactory factory_;
    FrameOwnerConfig config_;
    std::unique_ptr<ICamera> camera_;
    FrameInfo info_{};
    struct Entry {
        wire::FrameControl control{};
        FrameLease lease{};
        bool used = false;
    };
    std::array<Entry, kMaxFrames> entries_{};
    std::array<wire::FrameSink*, kMaxSubscribers> subscribers_{};
    std::uint32_t subscriber_count_ = 0;
    std::mutex subscribers_mutex_;
    std::atomic<std::uint64_t> frames_{0}, exhausted_{0}, release_errors_{0};
    std::uint32_t consecutive_errors_ = 0;
};

} // namespace dart::camera
