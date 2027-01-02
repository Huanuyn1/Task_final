#include "planner.hpp"
#include "trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rm_aim
{
namespace
{
// 选板与对齐检查的有效预测时间。仿真器自身的出膛延迟仍为 30 ms。
constexpr double delay = 0.024;
// 30 ms 机械延迟，加一帧 4 ms 的处理与传输预算。
constexpr double launchTime = 0.034;
constexpr double quarter = 1.5707963267948966; // 相邻装甲板相隔 90 度

// 预测 t 秒后的车心位置，扣除沿当前方向超出速度上限的位移。
Vec3 predictCenter(const RobotState& s, double t)
{
    Vec3 center = s.center + s.velocity * t + 0.5 * s.acceleration * t * t;
    const double speed = s.velocity.norm();
    if (speed < 0.01) return center;
    const Vec3 direction = s.velocity / speed;
    const double along = s.acceleration.dot(direction);
    if (along <= 0) return center;
    const double remaining = std::max(0.0, 5.0 - speed);
    const double excessTime = t - remaining / along;
    if (excessTime > 0) center -= 0.5 * along * excessTime * excessTime * direction;
    return center;
}

// 按预计命中时的朝向选板，分数接近时优先保留上一块板。
int selectPlate(const RobotState& s, double impact, double bearing, int previousPlate)
{
    int best = -1;
    double best_score = -2;
    for (int i = 0; i < kRobotArmorCount; ++i) {
        const double facing = std::cos(s.yaw + i * quarter + s.yawRate * impact +
                                       0.5 * s.yawAccel * impact * impact - bearing);
        double score = facing;
        if (i == previousPlate) score += 0.05; // 分数接近时继续跟上一块板
        if (score > best_score) {
            best_score = score;
            best = i;
        }
    }
    return best;
}
} // namespace

// 检查预测时长是否覆盖出膛延迟，并分配两轴参考序列。
Planner::Planner(int horizon, double dt) : dt_(dt)
{
    if (horizon < 2 || !(dt > 0 && dt <= delay && horizon * dt >= launchTime))
        throw std::invalid_argument("MPC horizon must cover Bevy launch delay");
    yaw_.resize(horizon);
    pitch_.resize(horizon);
}

// 设置允许的对齐误差，忽略非正值。
void Planner::setAlignTolerance(double tolerance)
{
    if (tolerance > 0.0) alignTolerance_ = tolerance;
}

// 计算 t 秒后的瞄点，高速旋转时取装甲板经过车身正面的交点。
Vec3 Planner::platePosition(const RobotState& s, int plate, double t) const
{
    const double angle = s.yaw + plate * quarter + s.yawRate * t + 0.5 * s.yawAccel * t * t;
    const Vec3 center = predictCenter(s, t);
    if (crossing_) {
        const double bearing = std::atan2(center.x(), center.z());
        return center - Vec3(s.radius * std::sin(bearing), s.armorHeight(plate),
                             s.radius * std::cos(bearing));
    }
    return center -
           Vec3(s.radius * std::sin(angle), s.armorHeight(plate), s.radius * std::cos(angle));
}

// 根据整车状态生成两轴参考轨迹，并计算发射时机所需的相位。
bool Planner::plan(const RobotState& input)
{
    RobotState s = input;
    // 平地车不会上下加速。板高已由两档几何约束确定。
    s.velocity.y() = 0;
    s.acceleration.y() = 0;
    const double speed = s.velocity.norm();
    const double spin = std::abs(s.yawRate);
    if (speed < 0.38) {
        s.velocity.setZero();
        s.acceleration.setZero();
    }
    // 转速较高时瞄准装甲板经过车心视线的交点，避免在两块板之间来回摆。
    if (spin > 6.5) crossing_ = true;
    if (spin < 5.0) crossing_ = false;
    if (spin < 0.4) {
        s.yawRate = 0;
        s.yawAccel = 0;
    }
    if (s.yawAccel > 20) s.yawAccel = 20;
    if (s.yawAccel < -20) s.yawAccel = -20;

    range_ = 0;
    const double initialRange = std::hypot(s.center.x(), s.center.z()) - s.radius;
    Flight initial;
    if (!solveFlight(initialRange, s.center.y(), initial)) return false;
    double flight = initial.seconds;
    const double impact = delay + flight;
    const Vec3 center = predictCenter(s, impact);
    const double bearing = std::atan2(center.x(), center.z());
    const int best = selectPlate(s, impact, bearing, plate_);
    if (best < 0) return false;

    // 一段 MPC 参考保持同一板号，避免换板跳变被差分为巨大角速度。
    double flightAtLaunch = flight;
    for (std::size_t k = 0; k < yaw_.size(); ++k) {
        const double launch = (k + 1) * dt_;
        bool converged = false;
        for (int iteration = 0; iteration < 8; ++iteration) {
            const Vec3 p = platePosition(s, best, launch + flight);
            if (!p.allFinite() || p.z() < 0.1) return false;
            const double r = std::hypot(p.x(), p.z());
            Flight solution;
            if (!solveFlight(r, p.y(), solution)) return false;
            const double delta = solution.seconds - flight;
            flight = solution.seconds;
            if (std::abs(delta) < 0.0001) {
                yaw_[k] = std::atan2(-p.x(), p.z());
                pitch_[k] = solution.pitch;
                converged = true;
                break;
            }
        }
        if (!converged) return false;
        if (launch <= launchTime)
            flightAtLaunch = flight;
        else if (launch - dt_ < launchTime) {
            const double fraction = (launchTime - launch + dt_) / dt_;
            flightAtLaunch += fraction * (flight - flightAtLaunch);
        }
    }
    // 单独计算实际发射时刻的相位。此处不使用 MPC 的参考前置。
    const double t = launchTime + flightAtLaunch;
    const Vec3 future = predictCenter(s, t);
    const double phase =
        s.yaw + s.yawRate * t + 0.5 * s.yawAccel * t * t - std::atan2(future.x(), future.z());
    phaseError_ = std::remainder(phase, quarter);
    // 估计入射法向速度，侧向掠过或目标快速远离时暂缓。
    const double normal = std::atan2(future.x(), future.z()) + phaseError_;
    const Vec3 velocity = s.velocity + s.acceleration * t;
    const double away = velocity.x() * std::sin(normal) + velocity.z() * std::cos(normal);
    const double speedAtHit = 22.0 * std::exp(-0.020 * std::hypot(future.x(), future.z()));
    approachSpeed_ = 0.966 * (speedAtHit * std::cos(phaseError_) - away);
    plate_ = best;
    range_ = std::hypot(center.x(), center.z());
    return true;
}

// 检查预计的对齐误差、装甲板相位和入射法向速度。
bool Planner::aligned(double yaw, double pitch, double yaw_rate, double pitch_rate) const
{
    if (range_ <= 0) return false;
    if (approachSpeed_ < 12.8) return false;
    const double window = range_ < 3.5 ? 0.105 : 0.165;
    if (crossing_ && std::abs(phaseError_) > window) return false;
    const double index = delay / dt_ - 1;
    const int i = static_cast<int>(index);
    const int j = std::min(i + 1, static_cast<int>(yaw_.size()) - 1);
    const double w = index - i;
    const double dy = yaw_[i] + w * (yaw_[j] - yaw_[i]) - (yaw + delay * yaw_rate);
    const double dp = pitch_[i] + w * (pitch_[j] - pitch_[i]) - (pitch + delay * pitch_rate);
    return range_ * std::hypot(dy, dp) < alignTolerance_;
}
} // namespace rm_aim
