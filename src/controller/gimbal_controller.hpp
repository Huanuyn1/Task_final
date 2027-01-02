#pragma once

#include "gimbal_mpc.hpp"
#include "gimbal_estimator.hpp"

#include <vector>

namespace rm_aim
{

struct GimbalCommand {
    double yaw = 0.0;
    double pitch = 0.0;

    double yaw_vel = 0.0;
    double pitch_vel = 0.0;

    bool valid = false;
};

class GimbalController
{
public:
    // 建立双轴 MPC 控制器。
    explicit GimbalController(const GimbalMpcConfig& config = GimbalMpcConfig{});

    // 计算下一步云台指令，任一轴求解失败时指令无效。
    GimbalCommand update(const GimbalState& state, const std::vector<double>& yaw_refs,
                         const std::vector<double>& pitch_refs);

private:
    GimbalAxisMpc yaw_mpc_;
    GimbalAxisMpc pitch_mpc_;

    double dt_;
};
} // namespace rm_aim
