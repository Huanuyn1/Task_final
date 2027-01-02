#pragma once

#include <opencv2/core.hpp>
#include <vector>
#include <Eigen/Core>
#include <Eigen/Geometry>

struct PnPResult {
    cv::Vec3d rvec{};
    cv::Vec3d tvec{};
    double reprojectionRmse = 0.0;
};

class PnPSolver
{
public:
    // 保存相机标定参数和装甲板尺寸。
    PnPSolver(const cv::Mat& cameraMatrix, const cv::Mat& distortion, float width, float height);

    // 保留检测端的浮点角点，位姿求解和重投影误差使用同一组观测。
    bool solve(const std::vector<cv::Point2f>& imagePoints, const Eigen::Quaterniond& gimbalQuat,
               PnPResult& result) const;

    // 两档板高约束，直接返回水平坐标系位姿与加权像素误差。
    bool solveBevy(const std::vector<cv::Point2f>& points, const Eigen::Matrix3d& cameraToLevel,
                   Eigen::Vector3d& position, double& yaw, double& errorPx) const;

private:
    // 返回 IPPE 候选位姿及各自的重投影误差。
    std::vector<PnPResult> solveCandidates(const std::vector<cv::Point2f>& imagePoints) const;

    cv::Mat cameraMatrix_;
    cv::Mat distortion_;
    std::vector<cv::Point3f> objectPoints_;
};
