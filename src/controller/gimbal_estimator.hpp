#pragma once

#include <Eigen/Geometry>

#include <cstdint>
#include <optional>

namespace rm_aim {

struct GimbalState {
    double yaw = 0.0;
    double pitch = 0.0;

    double yaw_vel = 0.0;
    double pitch_vel = 0.0;
};

class GimbalStateEstimator {
public:
    std::optional<GimbalState> update(
        const Eigen::Quaterniond& quat,
        std::uint64_t timestamp_ns
    );

    void reset();

private:
    bool initialized_ = false;

    double last_yaw_ = 0.0;
    double last_pitch_ = 0.0;

    std::uint64_t last_timestamp_ns_ = 0;
};

}  // namespace rm_aim
