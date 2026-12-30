#include "gimbal_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace rm_aim {

std::optional<GimbalState> GimbalStateEstimator::update(
    const Eigen::Quaterniond& quat,
    std::uint64_t timestamp_ns)
{
    if (!quat.coeffs().allFinite() ||
        quat.squaredNorm() < 1e-12) {
        return std::nullopt;
    }

    const Eigen::Quaterniond q = quat.normalized();
    const Eigen::Matrix3d R = q.toRotationMatrix();

    const double yaw = std::atan2(
        R(1, 0),
        R(0, 0)
    );

    const double pitch = std::atan2(
        -R(2, 0),
        std::hypot(R(0, 0), R(1, 0))
    );


    if (!initialized_) {
        last_yaw_ = yaw;
        last_pitch_ = pitch;
        last_timestamp_ns_ = timestamp_ns;

        initialized_ = true;

        return std::nullopt;
    }
    if (timestamp_ns <= last_timestamp_ns_) {
        return std::nullopt;
    }

    const double dt =
        static_cast<double>(
            timestamp_ns - last_timestamp_ns_
        ) * 1e-9;

    const double delta_yaw = std::remainder(
        yaw - last_yaw_,
        2.0 * std::numbers::pi
    );

    const double delta_pitch =
        pitch - last_pitch_;

    GimbalState state;

    state.yaw = last_yaw_ + delta_yaw;
    state.pitch = pitch;

    state.yaw_vel = delta_yaw / dt;
    state.pitch_vel = delta_pitch / dt;

    last_yaw_ = state.yaw;
    last_pitch_ = state.pitch;
    last_timestamp_ns_ = timestamp_ns;

    return state;
}

void GimbalStateEstimator::reset()
{
    initialized_ = false;

    last_yaw_ = 0.0;
    last_pitch_ = 0.0;

    last_timestamp_ns_ = 0;
}

}  // namespace rm_aim
