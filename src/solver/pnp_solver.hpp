#pragma once

#include <opencv2/core.hpp>
#include <vector>
#include <optional>
#include <Eigen/Core>
#include <Eigen/Geometry>

struct PnPResult {
    cv::Vec3d rvec{};
    cv::Vec3d tvec{};
    double reprojectionRmse = 0.0;
};

class PnPSolver {
public:
    PnPSolver(
        const cv::Mat& cameraMatrix,
        const cv::Mat& distortion,
        float width,
        float height
    );

    std::optional<PnPResult> solve(
        const std::vector<cv::Point2i>& imagePoints,
        const Eigen::Quaterniond& gimbalQuat
    ) const;

private:
    std::vector<PnPResult> solveCandidates(
        const std::vector<cv::Point2i>& imagePoints
    ) const;

    cv::Mat cameraMatrix_;
    cv::Mat distortion_;
    std::vector<cv::Point3f> objectPoints_;
};
