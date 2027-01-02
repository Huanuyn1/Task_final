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
constexpr int kIdxAccel = 6;
constexpr int kIdxYaw = 9;
constexpr int kIdxYawRate = 10;
constexpr int kIdxYawAccel = 11;
constexpr int kIdxRadius = 12;
constexpr int kIdxHeightDiff = 13;  // d1, d2, d3 位于 13, 14, 15

// 检查位置、旋转矩阵和重投影误差是否都是有限值。
bool isFinitePose(const ArmorPose& pose) {
    return pose.t.allFinite() && pose.R.allFinite() && std::isfinite(pose.reprojRmse);
}

}  // namespace

// ---------- RobotState ----------

// 按板号返回相对 0 号板的高度，板号无效时返回零。
double RobotState::armorHeight(int index) const {
    switch (index) {
        case 0: return 0.0;
        case 1: return heightDiff[0];
        case 2: return heightDiff[1];
        case 3: return heightDiff[2];
        default: return 0.0;
    }
}

// 按板号顺序返回四块板的相对高度。
std::array<double, 4> RobotState::armorHeights() const {
    return {0.0, heightDiff[0], heightDiff[1], heightDiff[2]};
}

// 沿板号递增方向计算四组相邻板的高度差。
std::array<double, 4> RobotState::adjacentHeightDiffs() const {
    const std::array<double, 4> h = armorHeights();
    return {h[1] - h[0], h[2] - h[1], h[3] - h[2], h[0] - h[3]};
}

// 计算两组对角板的高度差。
std::array<double, 2> RobotState::diagonalHeightDiffs() const {
    const std::array<double, 4> h = armorHeights();
    return {h[2] - h[0], h[3] - h[1]};
}

// ---------- RobotPoseEkf ----------

// 根据观测噪声配置初始化测量协方差矩阵。
RobotPoseEkf::RobotPoseEkf(const RobotPoseConfig& config) : config_(config) {
    Rmeas_.setZero();
    const double sxy2 = config_.sigmaPosXY * config_.sigmaPosXY;
    const double sy2 = config_.sigmaPosY * config_.sigmaPosY;
    const double sz2 = config_.sigmaPosZ * config_.sigmaPosZ;
    const double syaw2 = config_.sigmaYaw * config_.sigmaYaw;
    Rmeas_.diagonal() << sxy2, sy2, sz2, syaw2;
}

// 生成绕跟踪坐标系 Y 轴旋转的矩阵。
Mat3 RobotPoseEkf::rotationY(double yaw) {
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    Mat3 R;
    R << c, 0.0, s,
         0.0, 1.0, 0.0,
        -s, 0.0, c;
    return R;
}

// 将角度归一化到 [-π, π) 区间。
double RobotPoseEkf::normalizeAngle(double angle) {
    angle = std::fmod(angle + kPi, kTwoPi);
    if (angle < 0.0) {
        angle += kTwoPi;
    }
    return angle - kPi;
}

// 用装甲板法向量在水平面上的投影求偏航角。
double RobotPoseEkf::extractYaw(const Mat3& R) {
    // R = Ry(theta) 时，第三列（装甲板 Z 轴，指向板后）为 (sin theta, 0, cos theta)。
    // 装甲板绕自身 X 轴的固定安装俯仰不改变该列的 x/z 比值，因此不影响 yaw。
    return std::atan2(R(0, 2), R(2, 2));
}

// 读取当前估计中指定装甲板的相对高度。
double RobotPoseEkf::armorHeightByIndex(int armorIndex) const {
    return state_.armorHeight(armorIndex);
}

// 将整车状态和协方差向前预测 dt 秒。
void RobotPoseEkf::predict(double dt) {
    if (!initialized_ || dt <= 0.0) {
        return;
    }

    // 名义状态外推：中心匀加速平移 + yaw 匀角加速转动 + 半径/高度差缓变
    state_.center += state_.velocity * dt + state_.acceleration * (0.5 * dt * dt);
    state_.velocity += state_.acceleration * dt;
    state_.yaw = normalizeAngle(
        state_.yaw + state_.yawRate * dt + 0.5 * state_.yawAccel * dt * dt
    );
    state_.yawRate += state_.yawAccel * dt;

    Mat16 F = Mat16::Identity();
    F.block<3, 3>(kIdxCenter, kIdxVelocity) = dt * Mat3::Identity();
    F.block<3, 3>(kIdxCenter, kIdxAccel) = (0.5 * dt * dt) * Mat3::Identity();
    F.block<3, 3>(kIdxVelocity, kIdxAccel) = dt * Mat3::Identity();
    F(kIdxYaw, kIdxYawRate) = dt;
    F(kIdxYaw, kIdxYawAccel) = 0.5 * dt * dt;
    F(kIdxYawRate, kIdxYawAccel) = dt;

    // 连续白噪声加加速度模型离散化
    Mat16 Q = Mat16::Zero();
    double sj2 = config_.sigmaJerk * config_.sigmaJerk;
    if (config_.speedReference > 0.0) {
        // 低速时减少由观测抖动引起的虚假加速度，保留起步时的响应能力。
        const double speedRatio = state_.velocity.norm() / config_.speedReference;
        sj2 *= std::clamp(speedRatio * speedRatio, 0.04, 1.0);
    }
    const Mat3 I3 = Mat3::Identity();
    const double dt2 = dt * dt;
    const double dt3 = dt2 * dt;
    const double dt4 = dt3 * dt;
    const double dt5 = dt4 * dt;
    Q.block<3, 3>(kIdxCenter, kIdxCenter) = (sj2 * dt5 / 20.0) * I3;
    Q.block<3, 3>(kIdxCenter, kIdxVelocity) = (sj2 * dt4 / 8.0) * I3;
    Q.block<3, 3>(kIdxVelocity, kIdxCenter) = (sj2 * dt4 / 8.0) * I3;
    Q.block<3, 3>(kIdxCenter, kIdxAccel) = (sj2 * dt3 / 6.0) * I3;
    Q.block<3, 3>(kIdxAccel, kIdxCenter) = (sj2 * dt3 / 6.0) * I3;
    Q.block<3, 3>(kIdxVelocity, kIdxVelocity) = (sj2 * dt3 / 3.0) * I3;
    Q.block<3, 3>(kIdxVelocity, kIdxAccel) = (sj2 * dt2 / 2.0) * I3;
    Q.block<3, 3>(kIdxAccel, kIdxVelocity) = (sj2 * dt2 / 2.0) * I3;
    Q.block<3, 3>(kIdxAccel, kIdxAccel) = (sj2 * dt) * I3;

    const double syj2 = config_.sigmaYawJerk * config_.sigmaYawJerk;
    Q(kIdxYaw, kIdxYaw) = syj2 * dt5 / 20.0;
    Q(kIdxYaw, kIdxYawRate) = syj2 * dt4 / 8.0;
    Q(kIdxYawRate, kIdxYaw) = syj2 * dt4 / 8.0;
    Q(kIdxYaw, kIdxYawAccel) = syj2 * dt3 / 6.0;
    Q(kIdxYawAccel, kIdxYaw) = syj2 * dt3 / 6.0;
    Q(kIdxYawRate, kIdxYawRate) = syj2 * dt3 / 3.0;
    Q(kIdxYawRate, kIdxYawAccel) = syj2 * dt2 / 2.0;
    Q(kIdxYawAccel, kIdxYawRate) = syj2 * dt2 / 2.0;
    Q(kIdxYawAccel, kIdxYawAccel) = syj2 * dt;

    Q(kIdxRadius, kIdxRadius) =
        config_.sigmaRadiusRandomWalk * config_.sigmaRadiusRandomWalk * dt;
    const double sh2 = config_.sigmaHeightRandomWalk * config_.sigmaHeightRandomWalk;
    for (int i = 0; i < 3; ++i) {
        Q(kIdxHeightDiff + i, kIdxHeightDiff + i) = sh2 * dt;
    }

    covariance_ = F * covariance_ * F.transpose() + Q;
    covariance_ = 0.5 * (covariance_ + covariance_.transpose()).eval();
}

// 用首次有效观测确定 0 号板，初始化车心和协方差。
void RobotPoseEkf::initialize(const ArmorPose& candidate) {
    // 第一块观测到的装甲板定义为编号 0（机器人 yaw 的零点也随之确定）。
    const double theta = extractYaw(candidate.R);
    const double s = std::sin(theta);
    const double c = std::cos(theta);
    const double r0 = config_.initRadius;

    state_.center = candidate.t + Vec3(r0 * s, 0.0, r0 * c);
    state_.velocity.setZero();
    state_.acceleration.setZero();
    state_.yaw = normalizeAngle(theta);
    state_.yawRate = 0.0;
    state_.yawAccel = 0.0;
    state_.radius = r0;
    state_.heightDiff = {0.0, 0.0, 0.0};

    // 初始化协方差：对 c = t + r*(sin theta, 0, cos theta) 做一阶误差传播。
    const double vy = config_.sigmaYaw * config_.sigmaYaw +
                      config_.initYawStd * config_.initYawStd;
    const double vr = config_.initRadiusStd * config_.initRadiusStd;

    const Vec3 radial(s, 0.0, c);         // center 对 radius 的导数 = (s, 0, c)
    const Vec3 dTheta(c, 0.0, -s);        // center 对 theta 的导数 = r*(c, 0, -s)

    covariance_.setZero();
    covariance_.topLeftCorner<3, 3>() = Rmeas_.topLeftCorner<3, 3>();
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
    const double va = config_.initAccelStd * config_.initAccelStd;
    for (int i = 0; i < 3; ++i) {
        covariance_(kIdxAccel + i, kIdxAccel + i) = va;
    }
    covariance_(kIdxYawAccel, kIdxYawAccel) =
        config_.initYawAccelStd * config_.initYawAccelStd;
    const double vd = config_.initHeightStd * config_.initHeightStd;
    for (int i = 0; i < 3; ++i) {
        covariance_(kIdxHeightDiff + i, kIdxHeightDiff + i) = vd;
    }
    covariance_ = 0.5 * (covariance_ + covariance_.transpose()).eval();
    initialized_ = true;
}

// 假设观测来自指定板，计算残差、协方差和马氏距离平方。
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

    // 雅可比：4 x 16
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

// 用匹配成功的观测修正整车状态和协方差。
void RobotPoseEkf::applyUpdate(const Measurement& measurement) {
    const Eigen::LDLT<Mat4> ldlt(measurement.S);
    const Mat16x4 K = covariance_ * measurement.H.transpose() *
                      ldlt.solve(Mat4::Identity());
    const Vec16 dx = K * measurement.residual;

    state_.center += dx.segment<3>(kIdxCenter);
    state_.velocity += dx.segment<3>(kIdxVelocity);
    state_.acceleration += dx.segment<3>(kIdxAccel);
    state_.yaw = normalizeAngle(state_.yaw + dx[kIdxYaw]);
    state_.yawRate += dx[kIdxYawRate];
    state_.yawAccel += dx[kIdxYawAccel];
    state_.radius += dx[kIdxRadius];
    state_.radius = std::clamp(state_.radius, 0.05, 1.0);
    for (int i = 0; i < 3; ++i) {
        state_.heightDiff[i] += dx[kIdxHeightDiff + i];
    }

    // Joseph 形式更新协方差，保持对称正定
    const Mat16 I = Mat16::Identity();
    const Mat16 IKH = I - K * measurement.H;
    covariance_ = IKH * covariance_ * IKH.transpose() +
                  K * Rmeas_ * K.transpose();
    covariance_ = 0.5 * (covariance_ + covariance_.transpose()).eval();
}

// 将单板观测与四个板位匹配，通过门控后更新滤波器。
UpdateResult RobotPoseEkf::update(const ArmorPose& observation)
{
    UpdateResult result;
    if (!isFinitePose(observation) || observation.t.z() <= 0.0 ||
        observation.reprojRmse > config_.maxReprojRmse) {
        return result;
    }

    if (config_.rangeReference > 0.0) {
        // 像素误差近似恒定时，切向误差随距离增长，测距误差随距离平方增长。
        const double range = std::hypot(observation.t.x(), observation.t.z());
        const double scale = std::max(1.0, range / config_.rangeReference);
        const Vec3 radial(observation.t.x() / range, 0.0, observation.t.z() / range);
        const Vec3 tangent(radial.z(), 0.0, -radial.x());
        const double sr = config_.sigmaPosZ * scale * scale;
        const double st = config_.sigmaPosXY * scale;
        Rmeas_.topLeftCorner<3, 3>() = sr * sr * radial * radial.transpose()
                                    + st * st * tangent * tangent.transpose();
        Rmeas_(1, 1) = config_.sigmaPosY * config_.sigmaPosY;
    }

    if (!initialized_) {
        initialize(observation);
        result.accepted = true;
        result.armorIndex = 0;
        return result;
    }

    // 同一帧只更新一次，先找出和观测最吻合的板。
    Measurement best;
    double bestD2 = std::numeric_limits<double>::infinity();
    for (int i = 0; i < kRobotArmorCount; ++i) {
        const Measurement candidate = evaluate(observation, i);
        if (candidate.d2 < bestD2) {
            bestD2 = candidate.d2;
            best = candidate;
            result.armorIndex = i;
        }
    }
    if (!std::isfinite(bestD2)) return UpdateResult();

    result.mahalanobis = bestD2;
    if (bestD2 > config_.gateChi2) {
        result.gated = true;
        return result;
    }

    applyUpdate(best);
    result.accepted = true;
    return result;
}

// 根据当前整车状态计算指定板的位置和朝向。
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
