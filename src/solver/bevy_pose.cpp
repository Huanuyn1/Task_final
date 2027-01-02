#include "pnp_solver.hpp"
#include <cmath>
#include <limits>

namespace {
// 将四条视线转到水平坐标系，Z 轴对准装甲板中心的水平方位。
struct Rays {
    double x[4], y[4];
    double meanY;
};

struct Fit {
    double range, angle, error, down;
};

// 在给定板高下拟合距离和偏航角，并计算拟合误差。
Fit fitHeight(const Rays& rays, double down)
{
    // 由灯条中心线标定出的间距，不是外框宽度。顺序为左上、左下、右下、右上。
    const double u[4] = {-0.06575, -0.06575, 0.06575, 0.06575};
    const double v[4] = {-0.0269, 0.0269, 0.0269, -0.0269};
    const double sign[4] = {-1, 1, 1, -1};
    const double tiltSin = 0.258819, tiltCos = 0.965926;
    double span = 0, slope = 0;
    for (int i = 0; i < 4; ++i) {
        span += rays.x[i] * u[i];
        slope -= rays.x[i] * v[i];
    }
    double angle = std::atan2(slope / (tiltSin*v[0]*v[0]), span / (u[0]*u[0]));
    Fit result{};
    // 固定高度后，深度可由竖直视角求出，只剩偏航角需要迭代。
    for (int iter = 0; iter < 5; ++iter) {
        const double s = std::sin(angle), c = std::cos(angle);
        double x[4], z[4], mean = 0;
        for (int i = 0; i < 4; ++i) {
            x[i] = c*u[i] - s*tiltSin*v[i];
            z[i] = -s*u[i] - c*tiltSin*v[i];
            mean += rays.y[i] * z[i] / 4;
        }
        const double range = (down - mean) / rays.meanY;
        double dx[4], dy[4], jx[4], jy[4];
        double offset = 0, skew = 0, skewJ = 0;
        for (int i = 0; i < 4; ++i) {
            dx[i] = x[i] - rays.x[i]*(range + z[i]);
            dy[i] = 0.5*(down + tiltCos*v[i] - rays.y[i]*(range + z[i]));
            jx[i] = z[i] + rays.x[i]*x[i];
            jy[i] = 0.5*rays.y[i]*x[i];
            offset += dx[i] / 4;
            skew += sign[i]*dx[i] / 4;
            skewJ += sign[i]*jx[i] / 4;
        }
        double error = 0, gradient = 0, curvature = 0;
        for (int i = 0; i < 4; ++i) {
            // 正对镜头时板宽对偏航不敏感，加大两根灯条共同倾斜的权重。
            dx[i] += 3*sign[i]*skew - offset;
            jx[i] += 3*sign[i]*skewJ;
            error += dx[i]*dx[i] + dy[i]*dy[i];
            gradient += dx[i]*jx[i] + dy[i]*jy[i];
            curvature += jx[i]*jx[i] + jy[i]*jy[i];
        }
        result = {range, angle, std::sqrt(error/4)/range, down};
        if (curvature < 1e-10 || std::abs(gradient) < 1e-7*curvature) break;
        angle -= gradient / curvature;
    }
    return result;
}
}

// 在两档板高中选拟合误差较小的一组，输出跟踪坐标系下的位置和偏航角。
bool PnPSolver::solveBevy(const std::vector<cv::Point2f>& points,
                          const Eigen::Matrix3d& cameraToLevel,
                          Eigen::Vector3d& position, double& yaw, double& errorPx) const
{
    if (points.size() != 4) return false;
    const double fx = cameraMatrix_.at<double>(0,0), fy = cameraMatrix_.at<double>(1,1);
    const double cx = cameraMatrix_.at<double>(0,2), cy = cameraMatrix_.at<double>(1,2);
    Eigen::Vector3d ray[4], center = Eigen::Vector3d::Zero();
    for (int i = 0; i < 4; ++i) {
        // 渲染像素的采样点位于像素中心。
        ray[i] = cameraToLevel * Eigen::Vector3d((points[i].x+0.5-cx)/fx,
                                                (points[i].y+0.5-cy)/fy, 1);
        center += ray[i];
    }
    const double bearing = std::atan2(center.x(), center.z());
    const double s = std::sin(bearing), c = std::cos(bearing);
    Rays rays{};
    for (int i = 0; i < 4; ++i) {
        const double depth = c*ray[i].z() + s*ray[i].x();
        if (depth < 0.1) return false;
        rays.x[i] = (c*ray[i].x() - s*ray[i].z()) / depth;
        rays.y[i] = ray[i].y() / depth;
        rays.meanY += rays.y[i]/4;
    }
    if (rays.meanY < 0.02) return false;
    // 相机与前后板、左右板的高度差，单位米。
    const Fit front = fitHeight(rays, 0.24468);
    const Fit side = fitHeight(rays, 0.23068);
    const Fit& best = front.error < side.error ? front : side;
    errorPx = best.error * fx;
    if (!(best.range > 0.5 && best.range < 9 && errorPx < 3.0 &&
          std::abs(best.angle) < 1.30)) return false;
    position = Eigen::Vector3d(s*best.range, best.down, c*best.range);
    yaw = bearing + best.angle;
    return true;
}
