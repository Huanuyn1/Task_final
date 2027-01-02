#pragma once
#include "robot_pose_estimator.hpp"
#include <vector>

namespace rm_aim {

// 只生成参考序列，实际状态反馈与求解仍由 GimbalController 负责。
class Planner {
public:
    // 按预测步数和每步时长初始化规划器。
    Planner(int horizon, double dt);

    // 设置目标处允许的对齐误差，单位为米。
    void setAlignTolerance(double tolerance);
    // 根据目标状态生成本轮参考轨迹。
    bool plan(const RobotState& state);

    const std::vector<double>& yaw() const { return yaw_; }  // 偏航参考角序列，单位为弧度。
    const std::vector<double>& pitch() const { return pitch_; }  // 俯仰参考角序列，单位为弧度。
    // 根据云台反馈判断是否满足对齐条件。
    bool aligned(double yaw, double pitch, double yaw_rate, double pitch_rate) const;

private:
    // 预测指定装甲板或高速旋转时的瞄点位置。
    Vec3 platePosition(const RobotState& s, int plate, double t) const;

    double dt_;
    std::vector<double> yaw_, pitch_;
    double range_ = 0;
    int plate_ = -1;

    bool crossing_ = false;
    double phaseError_ = 0;
    double approachSpeed_ = 0;
    double alignTolerance_ = 0.04;
};
}  // namespace rm_aim
