#pragma once

#include <Eigen/Core>

#include <array>

namespace rm_aim {

using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;

constexpr int kRobotArmorCount = 4;
constexpr int kRobotStateDim = 12;  // center(3) + velocity(3) + yaw + yawRate + radius + 3 height diffs

// 单块装甲板的 PnP 测量结果（装甲板系 -> 估计器坐标系）。
// 估计器坐标系约定：X 向右、Y 向下、Z 向前；在相机水平安装时可直接使用相机系。
struct ArmorPose {
    Vec3 t = Vec3::Zero();
    Mat3 R = Mat3::Identity();
    double reprojRmse = 0.0;
};

struct RobotPoseConfig {
    // 过程噪声
    double sigmaAccel = 1.0;                 // 平移加速度 (m/s^2)
    double sigmaYawAccel = 3.0;              // yaw 角加速度 (rad/s^2)
    double sigmaRadiusRandomWalk = 0.005;    // 半径随机游走 (m/sqrt(s))
    double sigmaHeightRandomWalk = 0.005;    // 高度差随机游走 (m/sqrt(s))

    // 测量噪声（X/Y 为横向，Z 为深度）
    double sigmaPosXY = 0.01;  // m
    double sigmaPosY = 0.01;   // m（竖直方向）
    double sigmaPosZ = 0.04;   // m（深度方向）
    double sigmaYaw = 0.03;    // rad

    // 初始化先验
    double initRadius = 0.25;      // 机器人中心到装甲板中心的默认水平半径 (m)
    double initRadiusStd = 0.08;   // 半径初始标准差 (m)
    double initPosStd = 0.05;      // 中心位置附加初始标准差 (m)
    double initYawStd = 0.10;      // yaw 附加初始标准差 (rad)
    double initVelStd = 2.0;       // 速度初始标准差 (m/s)
    double initYawRateStd = 5.0;   // yaw 角速度初始标准差 (rad/s)
    double initHeightStd = 0.10;   // 高度差初始标准差 (m)

    // 候选解过滤与门控
    double maxReprojRmse = 8.0;  // 重投影误差超过该值的 PnP 解直接丢弃 (px)
    double gateChi2 = 20.0;      // 4 维马氏距离门限
};

// 机器人状态。装甲板编号 m = 0..3，按机器人 yaw 方向每隔 90 度排列：
//   armor m 的朝向角 theta_m = yaw + m * pi/2
//   armor m 的中心位置 = center + radius * outward_normal(theta_m) + armorHeight(m) * up
// 高度差的规范零点取在装甲板 0 上：h0 = 0，
//   heightDiff[0] = h1 - h0, heightDiff[1] = h2 - h0, heightDiff[2] = h3 - h0。
struct RobotState {
    Vec3 center = Vec3::Zero();      // 机器人中心平移（估计器坐标系，m）
    Vec3 velocity = Vec3::Zero();    // 中心速度（估计器坐标系，m/s）
    double yaw = 0.0;                // 机器人 yaw（rad，绕估计器系 +Y 轴）
    double yawRate = 0.0;            // yaw 角速度（rad/s）
    double radius = 0.0;             // 中心到装甲板中心的水平半径（m）
    std::array<double, 3> heightDiff = {0.0, 0.0, 0.0};

    double armorHeight(int index) const;
    std::array<double, 4> armorHeights() const;
    // 相邻装甲板高度差：[h1-h0, h2-h1, h3-h2, h0-h3]
    std::array<double, 4> adjacentHeightDiffs() const;
    // 对角装甲板高度差：[h2-h0, h3-h1]
    std::array<double, 2> diagonalHeightDiffs() const;
    // 常用单值：相邻差 h1-h0，对角差 h2-h0。
    double adjacentHeightDifference() const { return heightDiff[0]; }
    double diagonalHeightDifference() const { return heightDiff[1]; }
};

struct UpdateResult {
    bool accepted = false;
    bool gated = false;
    int armorIndex = -1;        // 关联到的装甲板编号
    double mahalanobis = 0.0;   // 被选中候选解的 d^2
};

// 4 装甲板地面兵种的中心位姿 EKF。
// 状态：[center(3), velocity(3), yaw, yawRate, radius, d1, d2, d3]
// 测量：[armor_center(3), armor_yaw]（由单块装甲板 PnP 位姿得到）
class RobotPoseEkf {
public:
    using Vec12 = Eigen::Matrix<double, 12, 1>;
    using Mat12 = Eigen::Matrix<double, 12, 12>;
    using Vec4 = Eigen::Matrix<double, 4, 1>;
    using Mat4 = Eigen::Matrix<double, 4, 4>;
    using Mat4x12 = Eigen::Matrix<double, 4, 12>;
    using Mat12x4 = Eigen::Matrix<double, 12, 4>;

    explicit RobotPoseEkf(const RobotPoseConfig& config = RobotPoseConfig{});

    const RobotPoseConfig& config() const { return config_; }
    bool initialized() const { return initialized_; }
    const RobotState& state() const { return state_; }
    const Mat12& covariance() const { return covariance_; }

    void invalidate() { initialized_ = false; }

    // 状态外推 dt 秒。
    void predict(double dt);

    // 用一帧检测到的单块装甲板 PnP 结果更新；若有多解候选可整包传入，
    // 估计器会同时做装甲板编号关联与候选解选择。
    UpdateResult update(const ArmorPose& observation);

    // 预测指定编号装甲板在估计器坐标系中的位姿（用于可视化/验证）。
    ArmorPose predictedArmorPose(int armorIndex) const;

    // 从装甲板旋转矩阵中提取 yaw（R = Ry(theta) 时返回 theta）。
    static double extractYaw(const Mat3& R);
    static double normalizeAngle(double angle);

private:
    struct Measurement {
        Vec4 residual = Vec4::Zero();
        Mat4x12 H = Mat4x12::Zero();
        Mat4 S = Mat4::Zero();
        double d2 = 0.0;
    };

    void initialize(const ArmorPose& candidate);
    Measurement evaluate(const ArmorPose& candidate, int armorIndex) const;
    void applyUpdate(const Measurement& measurement);
    double armorHeightByIndex(int armorIndex) const;
    static Mat3 rotationY(double yaw);

    RobotPoseConfig config_;
    Mat4 Rmeas_ = Mat4::Zero();
    RobotState state_;
    Mat12 covariance_ = Mat12::Zero();
    bool initialized_ = false;
};

}  // namespace rm_aim
