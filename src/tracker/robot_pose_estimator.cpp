#include "robot_pose_estimator.hpp"

#include <Eigen/Cholesky>

#include <algorithm>
#include <cmath>
#include <limits>

namespace rm_aim {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kHalfPi = kPi / 2.0;
constexpr double kTwoPi = 2.0 * kPi;

constexpr int kIdxCenter = 0;
constexpr int kIdxVelocity = 3;
constexpr int kIdxYaw = 6;
constexpr int kIdxYawRate = 7;
constexpr int kIdxRadius = 8;
constexpr int kIdxHeightDiff = 9;  // d1, d2, d3 位于 9, 10, 11

bool isFinitePose(const ArmorPose& pose) {
    return pose.t.allFinite() && pose.R.allFinite() && std::isfinite(pose.reprojRmse);
}

}  // namespace

// ---------- RobotState ----------

double RobotState::armorHeight(int index) const {
    switch (index) {
        case 0: return 0.0;
        case 1: return heightDiff[0];
        case 2: return heightDiff[1];
        case 3: return heightDiff[2];
        default: return 0.0;
    }
}

std::array<double, 4> RobotState::armorHeights() const {
    return {0.0, heightDiff[0], heightDiff[1], heightDiff[2]};
}

std::array<double, 4> RobotState::adjacentHeightDiffs() const {
    const auto h = armorHeights();
    return {h[1] - h[0], h[2] - h[1], h[3] - h[2], h[0] - h[3]};
}

std::array<double, 2> RobotState::diagonalHeightDiffs() const {
    const auto h = armorHeights();
    return {h[2] - h[0], h[3] - h[1]};
}

// ---------- RobotPoseEkf ----------

RobotPoseEkf::RobotPoseEkf(const RobotPoseConfig& config) : config_(config) {
    Rmeas_.setZero();
    const double sxy2 = config_.sigmaPosXY * config_.sigmaPosXY;
    const double sy2 = config_.sigmaPosY * config_.sigmaPosY;
    const double sz2 = config_.sigmaPosZ * config_.sigmaPosZ;
    const double syaw2 = config_.sigmaYaw * config_.sigmaYaw;
    Rmeas_.diagonal() << sxy2, sy2, sz2, syaw2;
}

Mat3 RobotPoseEkf::rotationY(double yaw) {
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    Mat3 R;
    R << c, 0.0, s,
         0.0, 1.0, 0.0,
        -s, 0.0, c;
    return R;
}

double RobotPoseEkf::normalizeAngle(double angle) {
    angle = std::fmod(angle + kPi, kTwoPi);
    if (angle < 0.0) {
        angle += kTwoPi;
    }
    return angle - kPi;
}

double RobotPoseEkf::extractYaw(const Mat3& R) {
    // R = Ry(theta) 时，第三列（装甲板 Z 轴，指向板后）为 (sin theta, 0, cos theta)。
    // 装甲板绕自身 X 轴的固定安装俯仰不改变该列的 x/z 比值，因此不影响 yaw。
    return std::atan2(R(0, 2), R(2, 2));
}

double RobotPoseEkf::armorHeightByIndex(int armorIndex) const {
    return state_.armorHeight(armorIndex);
}

void RobotPoseEkf::predict(double dt) {
    if (!initialized_ || dt <= 0.0) {
        return;
    }

    // 名义状态外推：中心匀速平移 + yaw 匀速转动 + 半径/高度差缓变
    state_.center += state_.velocity * dt;
    state_.yaw = normalizeAngle(state_.yaw + state_.yawRate * dt);

    Mat12 F = Mat12::Identity();
    F.block<3, 3>(kIdxCenter, kIdxVelocity) = dt * Mat3::Identity();
    F(kIdxYaw, kIdxYawRate) = dt;

    // 连续白噪声加速度模型离散化
    Mat12 Q = Mat12::Zero();
    const double sa2 = config_.sigmaAccel * config_.sigmaAccel;
    const Mat3 I3 = Mat3::Identity();
    Q.block<3, 3>(kIdxCenter, kIdxCenter) = (sa2 * dt * dt * dt / 3.0) * I3;
    Q.block<3, 3>(kIdxCenter, kIdxVelocity) = (sa2 * dt * dt / 2.0) * I3;
    Q.block<3, 3>(kIdxVelocity, kIdxCenter) = (sa2 * dt * dt / 2.0) * I3;
    Q.block<3, 3>(kIdxVelocity, kIdxVelocity) = (sa2 * dt) * I3;

    const double sya2 = config_.sigmaYawAccel * config_.sigmaYawAccel;
    Q(kIdxYaw, kIdxYaw) = sya2 * dt * dt * dt / 3.0;
    Q(kIdxYaw, kIdxYawRate) = sya2 * dt * dt / 2.0;
    Q(kIdxYawRate, kIdxYaw) = sya2 * dt * dt / 2.0;
    Q(kIdxYawRate, kIdxYawRate) = sya2 * dt;

    Q(kIdxRadius, kIdxRadius) =
        config_.sigmaRadiusRandomWalk * config_.sigmaRadiusRandomWalk * dt;
    const double sh2 = config_.sigmaHeightRandomWalk * config_.sigmaHeightRandomWalk;
    for (int i = 0; i < 3; ++i) {
        Q(kIdxHeightDiff + i, kIdxHeightDiff + i) = sh2 * dt;
    }

    covariance_ = F * covariance_ * F.transpose() + Q;
    covariance_ = 0.5 * (covariance_ + covariance_.transpose()).eval();
}

void RobotPoseEkf::initialize(const ArmorPose& candidate) {
    // 第一块观测到的装甲板定义为编号 0（机器人 yaw 的零点也随之确定）。
    const double theta = extractYaw(candidate.R);
    const double s = std::sin(theta);
    const double c = std::cos(theta);
    const double r0 = config_.initRadius;

    state_.center = candidate.t + Vec3(r0 * s, 0.0, r0 * c);
    state_.velocity.setZero();
    state_.yaw = normalizeAngle(theta);
    state_.yawRate = 0.0;
    state_.radius = r0;
    state_.heightDiff = {0.0, 0.0, 0.0};

    // 初始化协方差：对 c = t + r*(sin theta, 0, cos theta) 做一阶误差传播。
    const double sxy2 = config_.sigmaPosXY * config_.sigmaPosXY;
    const double sy2 = config_.sigmaPosY * config_.sigmaPosY;
    const double sz2 = config_.sigmaPosZ * config_.sigmaPosZ;
    const double vy = config_.sigmaYaw * config_.sigmaYaw +
                      config_.initYawStd * config_.initYawStd;
    const double vr = config_.initRadiusStd * config_.initRadiusStd;

    const Vec3 radial(s, 0.0, c);         // center 对 radius 的导数 = (s, 0, c)
    const Vec3 dTheta(c, 0.0, -s);        // center 对 theta 的导数 = r*(c, 0, -s)

    covariance_.setZero();
    covariance_.block<3, 3>(kIdxCenter, kIdxCenter).diagonal() <<
        sxy2, sy2, sz2;
    covariance_.block<3, 3>(kIdxCenter, kIdxCenter) +=
        vr * radial * radial.transpose() +
        (r0 * r0 * vy) * dTheta * dTheta.transpose();
    covariance_.block<3, 3>(kIdxCenter, kIdxCenter).diagonal().array() +=
        config_.initPosStd * config_.initPosStd;

    // center 与 (yaw, radius) 的相关性
    covariance_.block<3, 1>(kIdxCenter, kIdxYaw) = r0 * vy * dTheta;
    covariance_.block<1, 3>(kIdxYaw, kIdxCenter) = r0 * vy * dTheta.transpose();
    covariance_.block<3, 1>(kIdxCenter, kIdxRadius) = vr * radial;
    covariance_.block<1, 3>(kIdxRadius, kIdxCenter) = vr * radial.transpose();

    covariance_(kIdxYaw, kIdxYaw) = vy;
    covariance_(kIdxYawRate, kIdxYawRate) =
        config_.initYawRateStd * config_.initYawRateStd;
    covariance_(kIdxRadius, kIdxRadius) = vr;

    const double vv = config_.initVelStd * config_.initVelStd;
    for (int i = 0; i < 3; ++i) {
        covariance_(kIdxVelocity + i, kIdxVelocity + i) = vv;
    }
    const double vd = config_.initHeightStd * config_.initHeightStd;
    for (int i = 0; i < 3; ++i) {
        covariance_(kIdxHeightDiff + i, kIdxHeightDiff + i) = vd;
    }
    covariance_ = 0.5 * (covariance_ + covariance_.transpose()).eval();
    initialized_ = true;
}

RobotPoseEkf::Measurement RobotPoseEkf::evaluate(const ArmorPose& candidate,
                                                 int armorIndex) const {
    Measurement meas;
    const double theta = normalizeAngle(state_.yaw + armorIndex * kHalfPi);
    const double s = std::sin(theta);
    const double c = std::cos(theta);
    const double h = armorHeightByIndex(armorIndex);

    // 预测的装甲板中心：center + radius * (-sinθ, 0, -cosθ) + h * (0, -1, 0)
    const Vec3 predictedT(state_.center.x() - state_.radius * s,
                          state_.center.y() - h,
                          state_.center.z() - state_.radius * c);

    // 残差：z - h(x)，共 4 维
    meas.residual.head<3>() = candidate.t - predictedT;
    meas.residual[3] = normalizeAngle(extractYaw(candidate.R) - theta);

    // 雅可比：4 x 12
    meas.H.setZero();
    meas.H.block<3, 3>(0, kIdxCenter) = Mat3::Identity();
    // d p / d yaw = radius * (-cosθ, 0, sinθ)
    meas.H(0, kIdxYaw) = -state_.radius * c;
    meas.H(2, kIdxYaw) = state_.radius * s;
    // d p / d radius = (-sinθ, 0, -cosθ)
    meas.H(0, kIdxRadius) = -s;
    meas.H(2, kIdxRadius) = -c;
    // p_y = center_y - h_m；装甲板 1/2/3 分别对应 d1/d2/d3，导数为 -1。
    if (armorIndex >= 1 && armorIndex <= 3) {
        meas.H(1, kIdxHeightDiff + (armorIndex - 1)) = -1.0;
    }
    // d(yaw residual)/d yaw = 1
    meas.H(3, kIdxYaw) = 1.0;

    meas.S = meas.H * covariance_ * meas.H.transpose() + Rmeas_;
    meas.d2 = meas.residual.dot(meas.S.ldlt().solve(meas.residual));
    return meas;
}

void RobotPoseEkf::applyUpdate(const Measurement& measurement) {
    const Eigen::LDLT<Mat4> ldlt(measurement.S);
    const Mat12x4 K = covariance_ * measurement.H.transpose() *
                      ldlt.solve(Mat4::Identity());
    const Vec12 dx = K * measurement.residual;

    state_.center += dx.segment<3>(kIdxCenter);
    state_.velocity += dx.segment<3>(kIdxVelocity);
    state_.yaw = normalizeAngle(state_.yaw + dx[kIdxYaw]);
    state_.yawRate += dx[kIdxYawRate];
    state_.radius += dx[kIdxRadius];
    state_.radius = std::clamp(state_.radius, 0.05, 1.0);
    for (int i = 0; i < 3; ++i) {
        state_.heightDiff[i] += dx[kIdxHeightDiff + i];
    }

    // Joseph 形式更新协方差，保持对称正定
    const Mat12 I = Mat12::Identity();
    const Mat12 IKH = I - K * measurement.H;
    covariance_ = IKH * covariance_ * IKH.transpose() +
                  K * Rmeas_ * K.transpose();
    covariance_ = 0.5 * (covariance_ + covariance_.transpose()).eval();
}

UpdateResult RobotPoseEkf::update(const ArmorPose& observation)
{
    // 1. 检查观测是否合法
    if (!isFinitePose(observation)) {
        return {};
    }

    if (observation.t.z() <= 0.0) {
        return {};
    }

    if (observation.reprojRmse > config_.maxReprojRmse) {
        return {};
    }

    // 2. 首次观测，初始化 EKF
    if (!initialized_) {
        initialize(observation);

        UpdateResult result;
        result.accepted = true;
        result.armorIndex = 0;
        result.mahalanobis = 0.0;

        return result;
    }

    // 3. 四块装甲板的数据关联
    double bestD2 = std::numeric_limits<double>::infinity();
    int bestArmor = -1;
    Measurement bestMeasurement;

    for (int m = 0; m < kRobotArmorCount; ++m) {
        const Measurement meas = evaluate(observation, m);

        if (meas.d2 < bestD2) {
            bestD2 = meas.d2;
            bestArmor = m;
            bestMeasurement = meas;
        }
    }

    // 4. 检查是否存在有效关联
    if (bestArmor < 0 || !std::isfinite(bestD2)) {
        return {};
    }

    UpdateResult result;
    result.armorIndex = bestArmor;
    result.mahalanobis = bestD2;

    // 5. 马氏距离门控
    if (bestD2 > config_.gateChi2) {
        result.gated = true;
        return result;
    }

    // 6. 更新 EKF 状态
    applyUpdate(bestMeasurement);

    result.accepted = true;

    return result;
}

ArmorPose RobotPoseEkf::predictedArmorPose(int armorIndex) const {
    ArmorPose pose;
    const double theta = normalizeAngle(state_.yaw + armorIndex * kHalfPi);
    const double s = std::sin(theta);
    const double c = std::cos(theta);
    pose.t = Vec3(state_.center.x() - state_.radius * s,
                  state_.center.y() - armorHeightByIndex(armorIndex),
                  state_.center.z() - state_.radius * c);
    pose.R = rotationY(theta);
    return pose;
}

}  // namespace rm_aim
