#include "imu/owner.hpp"

#include <new>

namespace dart::imu {

bool Owner::on_initialize() noexcept {
    if (device_ == nullptr)
        return true; // Disabled: an invalid snapshot is published.
    session_.reset(new (std::nothrow) Session(*device_));
    if (session_ == nullptr)
        return fail("initialize", "session allocation failed", 0);
    if (!session_->start(config_.log_path, config_.period_us, config_.initial_seed,
                         config_.log_limit_bytes, config_.writes, config_.observer,
                         config_.observer_context))
        return fail("start", "imu session start failed", 0);
    return true;
}

bool Owner::working() const noexcept {
    return session_ != nullptr && session_->imu_working();
}

wire::PoseSnapshot Owner::read() const noexcept {
    wire::PoseSnapshot snapshot{};
    if (!working())
        return snapshot;
    const auto estimate = session_->current();
    snapshot.pose.attitude_rpy_rad[0] = estimate.attitude_rpy_rad.x;
    snapshot.pose.attitude_rpy_rad[1] = estimate.attitude_rpy_rad.y;
    snapshot.pose.attitude_rpy_rad[2] = estimate.attitude_rpy_rad.z;
    snapshot.pose.angular_velocity_rad_s[0] = estimate.angular_velocity_rad_s.x;
    snapshot.pose.angular_velocity_rad_s[1] = estimate.angular_velocity_rad_s.y;
    snapshot.pose.angular_velocity_rad_s[2] = estimate.angular_velocity_rad_s.z;
    snapshot.pose.linear_acceleration_m_s2[0] = estimate.linear_acceleration_m_s2.x;
    snapshot.pose.linear_acceleration_m_s2[1] = estimate.linear_acceleration_m_s2.y;
    snapshot.pose.linear_acceleration_m_s2[2] = estimate.linear_acceleration_m_s2.z;
    snapshot.pose.velocity_m_s[0] = estimate.velocity_m_s.x;
    snapshot.pose.velocity_m_s[1] = estimate.velocity_m_s.y;
    snapshot.pose.velocity_m_s[2] = estimate.velocity_m_s.z;
    snapshot.sequence = estimate.generation;
    snapshot.published_at = std::chrono::steady_clock::now();
    snapshot.valid = estimate.has_reference_frame;
    return snapshot;
}

Session::Stats Owner::stats() const noexcept {
    return session_ != nullptr ? session_->stats() : Session::Stats{};
}

} // namespace dart::imu
