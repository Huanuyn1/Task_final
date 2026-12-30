#pragma once

#include "gimbal_mpc.hpp"
#include "gimbal_estimator.hpp"

#include <vector>

namespace rm_aim {

struct GimbalCommand {
    double yaw = 0.0;
    double pitch = 0.0;

    double yaw_vel = 0.0;
    double pitch_vel = 0.0;

    bool valid = false;
};

class GimbalController {
    public:
        explicit GimbalController(
            const GimbalMpcConfig& config = GimbalMpcConfig{}
        );

        GimbalCommand update(
            const GimbalState& state,
            const std::vector<double>& yaw_refs,
            const std::vector<double>& pitch_refs
        );

    private:
        GimbalAxisMpc yaw_mpc_;
        GimbalAxisMpc pitch_mpc_;

        double dt_;
    };
}
