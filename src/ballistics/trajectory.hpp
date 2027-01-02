#pragma once

namespace rm_aim {

struct Flight {
    double pitch;    // Bevy 俯仰角，向下为正，rad
    double seconds;
};

// Bevy 无风模型。输入水平距离和向下的高度差，单位 m。
bool solveFlight(double distance, double down, Flight& result);

}  // namespace rm_aim
