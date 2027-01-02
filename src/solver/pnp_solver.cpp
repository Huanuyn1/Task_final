#include "pnp_solver.hpp"

#include <opencv2/calib3d.hpp>
#include <cmath>
#include <stdexcept>
#include <limits>

namespace
{

// 按检测端点的顺序生成装甲板的四个三维模型点。
std::vector<cv::Point3f> makeArmorPoints(float width, float height)
{
    const float halfWidth = width * 0.5f;
    const float halfHeight = height * 0.5f;

    return {{-halfWidth, -halfHeight, 0.0f},
            {-halfWidth, +halfHeight, 0.0f},
            {+halfWidth, +halfHeight, 0.0f},
            {+halfWidth, -halfHeight, 0.0f}};
}

} // namespace

// 检查相机内参和装甲板尺寸，保存求解所需的数据。
PnPSolver::PnPSolver(const cv::Mat& cameraMatrix, const cv::Mat& distortion, float width,
                     float height)
    : cameraMatrix_(cameraMatrix.clone()), distortion_(distortion.clone()),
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

// 结合云台姿态，从 IPPE 候选解中选出最符合安装倾角的位姿。
bool PnPSolver::solve(const std::vector<cv::Point2f>& imagePoints,
                      const Eigen::Quaterniond& gimbalQuat, PnPResult& result) const
{
    if (!gimbalQuat.coeffs().allFinite() || gimbalQuat.squaredNorm() < 1e-12) {
        return false;
    }

    const std::vector<PnPResult> candidates = solveCandidates(imagePoints);
    if (candidates.empty()) return false;

    Eigen::Matrix3d cameraToGimbal;
    cameraToGimbal << 0, 0, 1, -1, 0, 0, 0, -1, 0;
    const Eigen::Matrix3d gimbalToWorld = gimbalQuat.normalized().toRotationMatrix();
    const Eigen::Matrix3d cameraToWorld = gimbalToWorld * cameraToGimbal;

    // IPPE 可能返回两组解，选板面内倾角更接近 15 度的一组。
    const double expectedPitch = 15.0 * CV_PI / 180.0;
    double minError = std::numeric_limits<double>::infinity();
    bool found = false;
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        cv::Matx33d rotation;
        cv::Rodrigues(candidates[i].rvec, rotation);
        const Eigen::Vector3d normalCamera(rotation(0, 2), rotation(1, 2), rotation(2, 2));
        const Eigen::Vector3d normal = cameraToWorld * normalCamera;
        if (!normal.allFinite()) continue;

        const double pitch = std::atan2(-normal.z(), std::hypot(normal.x(), normal.y()));
        const double error = std::abs(pitch - expectedPitch);
        if (error < minError) {
            minError = error;
            result = candidates[i];
            found = true;
        }
    }
    return found;
}

// 用 IPPE 求平面位姿，并计算每组解的重投影均方根误差。
std::vector<PnPResult> PnPSolver::solveCandidates(const std::vector<cv::Point2f>& imagePoints) const
{
    std::vector<PnPResult> results;
    if (imagePoints.size() != 4) return results;

    std::vector<cv::Vec3d> rvecs, tvecs;
    const int count = cv::solvePnPGeneric(objectPoints_, imagePoints, cameraMatrix_, distortion_,
                                          rvecs, tvecs, false, cv::SOLVEPNP_IPPE);
    for (int i = 0; i < count; ++i) {
        std::vector<cv::Point2f> projected;
        cv::projectPoints(objectPoints_, rvecs[i], tvecs[i], cameraMatrix_, distortion_, projected);

        double squaredError = 0.0;
        for (int j = 0; j < 4; ++j) {
            const cv::Point2f diff = imagePoints[j] - projected[j];
            squaredError += diff.dot(diff);
        }

        PnPResult pose;
        pose.rvec = rvecs[i];
        pose.tvec = tvecs[i];
        pose.reprojectionRmse = std::sqrt(squaredError / 4.0);
        if (std::isfinite(pose.reprojectionRmse)) results.push_back(pose);
    }
    return results;
}
