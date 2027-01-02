#include "gimbal_estimator.hpp"

#include <cmath>

namespace rm_aim {

// 从四元数提取云台角度，用相邻两帧的角度差估算角速度。
bool GimbalStateEstimator::update(const Eigen::Quaterniond& quat,
                                  std::uint64_t timestamp_ns,
                                  GimbalState& state)
{
    if (!quat.coeffs().allFinite() || quat.squaredNorm() < 1e-12) {
        return false;
    }

    const Eigen::Matrix3d R = quat.normalized().toRotationMatrix();
    const double yaw = std::atan2(R(1, 0), R(0, 0));
    const double pitch = std::atan2(-R(2, 0), std::hypot(R(0, 0), R(1, 0)));

    // 第一帧只记录姿态，等下一帧才能算角速度。
    if (!initialized_) {
        last_yaw_ = yaw;
        last_pitch_ = pitch;
        last_timestamp_ns_ = timestamp_ns;
        initialized_ = true;
        return false;
    }
    if (timestamp_ns <= last_timestamp_ns_) {
        return false;
    }

    // 跨过 ±π 时取较短的转角。
    const double two_pi = 6.283185307179586;
    const double dt = (timestamp_ns - last_timestamp_ns_) * 1e-9;
    const double delta_yaw = std::remainder(yaw - last_yaw_, two_pi);

    state.yaw = last_yaw_ + delta_yaw;
    state.pitch = pitch;
    state.yaw_vel = delta_yaw / dt;
    state.pitch_vel = (pitch - last_pitch_) / dt;

    last_yaw_ = state.yaw;
    last_pitch_ = state.pitch;
    last_timestamp_ns_ = timestamp_ns;
    return true;
}

// 清除上一帧的姿态和时间戳。
void GimbalStateEstimator::reset()
{
    initialized_ = false;
    last_yaw_ = 0.0;
    last_pitch_ = 0.0;
    last_timestamp_ns_ = 0;
}

}  // namespace rm_aim
