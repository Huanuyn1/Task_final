#include "pnp_solver.hpp"

#include <opencv2/calib3d.hpp>
#include <cmath>
#include <stdexcept>
#include <limits>
#include <numbers>

namespace {

std::vector<cv::Point3f> makeArmorPoints(
    float width,
    float height
) {
    const float halfWidth = width * 0.5f;
    const float halfHeight = height * 0.5f;

    return {
        {-halfWidth, -halfHeight, 0.0f},
        {-halfWidth, +halfHeight, 0.0f},
        {+halfWidth, +halfHeight, 0.0f},
        {+halfWidth, -halfHeight, 0.0f}
    };
}

}

PnPSolver::PnPSolver(
    const cv::Mat& cameraMatrix,
    const cv::Mat& distortion,
    float width,
    float height
)
    : cameraMatrix_(cameraMatrix.clone()),
      distortion_(distortion.clone()),
      objectPoints_(makeArmorPoints(width, height))
{
    if (cameraMatrix_.empty()) {
        throw std::invalid_argument("Camera matrix is empty");
    }

    if (cameraMatrix_.rows != 3 || cameraMatrix_.cols != 3) {
        throw std::invalid_argument("Camera matrix must be 3x3");
    }

    if (width <= 0.0f || height <= 0.0f) {
        throw std::invalid_argument("Invalid object dimensions");
    }
}

std::optional<PnPResult> PnPSolver::solve(
    const std::vector<cv::Point2i>& imagePoints,
    const Eigen::Quaterniond& gimbalQuat
) const
{
    // 1. 检查四元数是否合法
    if (!gimbalQuat.coeffs().allFinite() ||
        gimbalQuat.squaredNorm() < 1e-12) {
        return std::nullopt;
    }

    // 2. 获取 IPPE 候选解
    const auto candidates = solveCandidates(imagePoints);

    if (candidates.empty()) {
        return std::nullopt;
    }

    // 3. 云台坐标系 -> 世界坐标系
    const Eigen::Matrix3d R_WG =
        gimbalQuat.normalized().toRotationMatrix();

    // 4. OpenCV 相机坐标系 -> 云台坐标系
    const Eigen::Matrix3d R_GC = (
        Eigen::Matrix3d() <<
             0,  0,  1,
            -1,  0,  0,
             0, -1,  0
    ).finished();

    // 5. 相机坐标系 -> 世界坐标系
    const Eigen::Matrix3d R_WC = R_WG * R_GC;

    constexpr double expectedPitch =
        15.0 * std::numbers::pi / 180.0;

    double minError =
        std::numeric_limits<double>::infinity();

    std::optional<PnPResult> bestResult;

    // 6. 遍历候选解
    for (const auto& candidate : candidates) {
        cv::Matx33d R_CA;

        cv::Rodrigues(candidate.rvec, R_CA);

        // 提取局部 Z 轴，即板面内法向量
        const Eigen::Vector3d normalCamera(
            R_CA(0, 2),
            R_CA(1, 2),
            R_CA(2, 2)
        );

        // 7. 转换至世界坐标系
        const Eigen::Vector3d normalWorld =
            R_WC * normalCamera;

        if (!normalWorld.allFinite()) {
            continue;
        }

        // 8. 计算相对于水平面的有符号向下倾角
        const double pitch = std::atan2(
            -normalWorld.z(),
            std::hypot(
                normalWorld.x(),
                normalWorld.y()
            )
        );

        // 9. 计算与理论安装倾角的偏差
        const double error =
            std::abs(pitch - expectedPitch);

        // 10. 保留偏差最小的候选解
        if (error < minError) {
            minError = error;
            bestResult = candidate;
        }
    }


    return bestResult;
}
std::vector<PnPResult> PnPSolver::solveCandidates(
    const std::vector<cv::Point2i>& imagePoints
) const
{
    // 1. 检查输入点数量
    if (imagePoints.size() != 4) {
        return {};
    }

    // 2. 整数像素坐标转换为浮点坐标
    const std::vector<cv::Point2f> points2D(
        imagePoints.begin(),
        imagePoints.end()
    );

    // 3. 准备候选解容器
    std::vector<cv::Vec3d> rvecs;
    std::vector<cv::Vec3d> tvecs;

    // 4. 求解所有候选位姿
    const int count = cv::solvePnPGeneric(
        objectPoints_,
        points2D,
        cameraMatrix_,
        distortion_,
        rvecs,
        tvecs,
        false,
        cv::SOLVEPNP_IPPE
    );

    if (count <= 0) {
        return {};
    }

    // 5. 准备结果容器
    std::vector<PnPResult> results;
    results.reserve(count);

    // 6. 遍历所有候选解
    for (int i = 0; i < count; ++i) {

        // 将三维点重新投影到图像
        std::vector<cv::Point2f> projected;

        cv::projectPoints(
            objectPoints_,
            rvecs[i],
            tvecs[i],
            cameraMatrix_,
            distortion_,
            projected
        );

        // 计算重投影误差平方和
        double squaredError = 0.0;

        for (std::size_t j = 0; j < points2D.size(); ++j) {
            const cv::Point2f diff =
                points2D[j] - projected[j];

            squaredError += diff.dot(diff);
        }

        // 计算均方根误差
        const double rmse = std::sqrt(
            squaredError / points2D.size()
        );

        // 排除非有限数值
        if (!std::isfinite(rmse)) {
            continue;
        }

        // 封装候选结果
        results.push_back({
            rvecs[i],
            tvecs[i],
            rmse
        });
    }

    return results;
}
