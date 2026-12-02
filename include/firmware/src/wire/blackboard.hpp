#pragma once

#include <chrono>
#include <cstdint>

// Wiring contracts shared by components and their implementations.
//
// This header is the bottom of the dependency graph: it only depends on the
// standard library. Components (src/) and device implementations
// (include/firmware/src/) may both include it, but nothing may include upward
// from here.
//
// Ports are the build-time wiring surface:
// - the application entry creates the implementations and injects references,
// - a publisher writes once and any number of readers takes a value snapshot,
// - no name strings, registries or runtime lookups are involved.
namespace dart::wire {

// Frame-pixel coordinate published by the detector and consumed by control.
struct Point {
    float x = 0.0F;
    float y = 0.0F;
};

// Narrow pose view consumed by control; the IMU estimator adapts to this.
struct Pose {
    float attitude_rpy_rad[3]{};
    float angular_velocity_rad_s[3]{};
    float linear_acceleration_m_s2[3]{};
    float velocity_m_s[3]{};
};

struct PoseSnapshot {
    Pose pose{};
    std::uint64_t sequence = 0;
    std::chrono::steady_clock::time_point published_at{};
    bool valid = false;
};

struct TargetSnapshot {
    Point point{};
    std::uint64_t sequence = 0;
    std::chrono::steady_clock::time_point published_at{};
};

// Latest-value reader. It returns a value snapshot, never a live reference, so
// readers of different rates never hold storage owned by the producer.
class PoseSource {
public:
    virtual ~PoseSource() = default;
    virtual PoseSnapshot read() const noexcept = 0;
};

// Non-blocking latest-value publisher; the implementation owns the storage and
// its synchronization policy.
class TargetSink {
public:
    virtual ~TargetSink() = default;
    virtual void publish(Point point) noexcept = 0;
};

class TargetSource {
public:
    virtual ~TargetSource() = default;
    virtual TargetSnapshot read() const noexcept = 0;
};

} // namespace dart::wire
