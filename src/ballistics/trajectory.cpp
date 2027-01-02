#include "trajectory.hpp"

#include <cmath>

namespace rm_aim
{
namespace
{
constexpr double maxPitch = 0.7853981633974483; // 45 度
constexpr double speed = 22.0;
constexpr double gravity = 9.81;
constexpr double drag = 0.0200; // 已含质量因子，1/m

// 用水平距离作自变量，RK4 的最后一步恰好落在目标距离。
// slope = v_down/v_horizontal，inv = 1/v_horizontal。
struct State {
    double down, seconds, slope, inv;

    // 沿给定变化率将弹道状态推进一段水平距离。
    State advance(const State& d, double h) const
    {
        return {down + h * d.down, seconds + h * d.seconds, slope + h * d.slope, inv + h * d.inv};
    }
    // 计算各个状态量对水平距离的导数。
    State derivative() const
    {
        return {slope, inv, gravity * inv * inv, drag * inv * std::sqrt(1 + slope * slope)};
    }
};

// 用四阶 Runge–Kutta 法积分到指定水平距离。
State integrate(double distance, double slope)
{
    State s{0, 0, slope, std::sqrt(1 + slope * slope) / speed};
    const int steps = static_cast<int>(std::ceil(distance / 0.5));
    const double h = distance / steps;
    for (int i = 0; i < steps; ++i) {
        const State a = s.derivative();
        const State b = s.advance(a, h / 2).derivative();
        const State c = s.advance(b, h / 2).derivative();
        const State d = s.advance(c, h).derivative();
        s = s.advance(a, h / 6);
        s = s.advance(b, h / 3);
        s = s.advance(c, h / 3);
        s = s.advance(d, h / 6);
    }
    return s;
}
} // namespace

// 迭代求出满足目标高度的俯仰角和飞行时间，失败时返回 false。
bool solveFlight(double distance, double down, Flight& result)
{
    if (!std::isfinite(down) || !(distance > 0.05 && distance <= 12.0)) return false;

    // 在考核场地内从低伸弹道初值出发，用割线法消除高度误差。
    double slope = down / distance - gravity * distance / (2 * speed * speed);
    double previous = slope, previous_error = 0;
    for (int i = 0; i < 6; ++i) {
        if (!std::isfinite(slope) || std::abs(slope) > 1.5) return false;
        const State s = integrate(distance, slope);
        const double error = s.down - down;
        if (std::abs(error) < 1e-6) {
            const double pitch = std::atan(slope);
            if (std::abs(pitch) > maxPitch) return false;
            result.pitch = pitch;
            result.seconds = s.seconds;
            return true;
        }
        double next = slope - error / distance;
        if (i > 0 && std::abs(error - previous_error) > 1e-12)
            next = slope - error * (slope - previous) / (error - previous_error);
        previous = slope;
        previous_error = error;
        slope = next;
    }
    return false;
}
} // namespace rm_aim
