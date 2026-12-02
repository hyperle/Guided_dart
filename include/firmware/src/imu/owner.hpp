#pragma once

#include <cstdint>
#include <memory>

#include "imu/interface.hpp"
#include "imu/session.hpp"
#include "system/write_control.hpp"
#include "wire/blackboard.hpp"
#include "wire/component.hpp"

namespace dart::imu {

struct OwnerConfig {
    char log_path[512]{};
    std::uint32_t period_us = 1000;
    bool initial_seed = true;
    std::uint64_t log_limit_bytes = Session::kDefaultLogLimitBytes;
    platform::WriteControl* writes = nullptr;
    Session::SampleObserver observer = nullptr;
    void* observer_context = nullptr;
};

// IMU service owner: owns the device and the sampling session, and exposes a
// latest-pose port. It has no worker of its own; the session runs the threads.
class Owner final : public wire::Component, public wire::PoseSource {
public:
    Owner(std::unique_ptr<IImu> device, const OwnerConfig& config,
          wire::ErrorHandler& errors) noexcept
        : wire::Component("imu", -1.0, errors), device_(std::move(device)), config_(config) {}
    ~Owner() override { stop(); }

    wire::PoseSnapshot read() const noexcept override;
    bool device_ready() const noexcept { return device_ != nullptr; }
    bool working() const noexcept;
    Session::Stats stats() const noexcept;

    Owner(const Owner&) = delete;
    Owner& operator=(const Owner&) = delete;

private:
    bool on_initialize() noexcept override;
    bool on_step() noexcept override { return true; }
    void on_shutdown() noexcept override { session_.reset(); }

    std::unique_ptr<IImu> device_;
    OwnerConfig config_;
    std::unique_ptr<Session> session_;
};

} // namespace dart::imu
