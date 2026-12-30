#include "gimbal_controller.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace rm_aim {

GimbalController::GimbalController(
    const GimbalMpcConfig& config)
    : yaw_mpc_(config),
      pitch_mpc_(config),
      dt_(config.dt)
{
}
GimbalCommand GimbalController::update(
    const GimbalState& state,
    const std::vector<double>& yaw_refs,
    const std::vector<double>& pitch_refs)
{
    GimbalCommand cmd{};

    // 检查参考轨迹
    if (yaw_refs.empty() || pitch_refs.empty()) {
        return cmd;
    }

    // 检查实际状态
    if (!std::isfinite(state.yaw) ||
        !std::isfinite(state.pitch) ||
        !std::isfinite(state.yaw_vel) ||
        !std::isfinite(state.pitch_vel)) {
        return cmd;
    }

    double yaw_alpha = 0.0;
    double pitch_alpha = 0.0;

    // Yaw 轴求解
    const bool yaw_ok = yaw_mpc_.step(
        state.yaw,
        state.yaw_vel,
        yaw_refs,
        yaw_alpha
    );

    // Pitch 轴求解
    const bool pitch_ok = pitch_mpc_.step(
        state.pitch,
        state.pitch_vel,
        pitch_refs,
        pitch_alpha
    );

    if (!yaw_ok || !pitch_ok) {
        return cmd;
    }
    // 下一周期预测角度
    cmd.yaw = yaw_mpc_.predictedAngles()[0];
    cmd.pitch = pitch_mpc_.predictedAngles()[0];

    // 下一周期预测角速度
    cmd.yaw_vel =
        state.yaw_vel + yaw_alpha * dt_;

    cmd.pitch_vel =
        state.pitch_vel + pitch_alpha * dt_;

    // 检查输出是否合法
    if (!std::isfinite(cmd.yaw) ||
        !std::isfinite(cmd.pitch) ||
        !std::isfinite(cmd.yaw_vel) ||
        !std::isfinite(cmd.pitch_vel)) {
        return {};
    }

    cmd.valid = true;

    return cmd;
}

}  // namespace rm_aim
