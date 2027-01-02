#pragma once

#include <Eigen/Core>

#include <array>

namespace rm_aim {

using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;

constexpr int kRobotArmorCount = 4;
constexpr int kRobotStateDim = 16;  // center(3) + velocity(3) + accel(3) + yaw + yawRate + yawAccel + radius + 3 height diffs

// 单块装甲板的 PnP 测量结果（装甲板系 -> 估计器坐标系）。
// 估计器坐标系约定：X 向右、Y 向下、Z 向前；在相机水平安装时可直接使用相机系。
struct ArmorPose {
    Vec3 t = Vec3::Zero();
    Mat3 R = Mat3::Identity();
    double reprojRmse = 0.0;
};

struct RobotPoseConfig {
    // 过程噪声
    double sigmaJerk = 10.0;                 // 平移加加速度 (m/s^3)
    double sigmaYawJerk = 20.0;              // yaw 角加加速度 (rad/s^3)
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
    double initAccelStd = 5.0;     // 加速度初始标准差 (m/s^2)
    double initYawAccelStd = 10.0; // yaw 角加速度初始标准差 (rad/s^2)
    double initHeightStd = 0.10;   // 高度差初始标准差 (m)

    // 候选解过滤与门控
    double maxReprojRmse = 8.0;  // 重投影误差超过该值的 PnP 解直接丢弃 (px)
    double gateChi2 = 20.0;      // 4 维马氏距离门限

    // 正值时沿水平视线建模，sigmaPosXY、sigmaPosZ 分别为参考距离处的切向、径向标准差。
    double rangeReference = 0.0;  // m，0 保留固定 XYZ 噪声
    double speedReference = 0.0;  // m/s，0 保留恒定过程噪声
};

// 机器人状态。装甲板编号 m = 0..3，按机器人 yaw 方向每隔 90 度排列：
//   armor m 的朝向角 theta_m = yaw + m * pi/2
//   armor m 的中心位置 = center + radius * outward_normal(theta_m) + armorHeight(m) * up
// 高度差的规范零点取在装甲板 0 上：h0 = 0，
//   heightDiff[0] = h1 - h0, heightDiff[1] = h2 - h0, heightDiff[2] = h3 - h0。
struct RobotState {
    Vec3 center = Vec3::Zero();      // 机器人中心平移（估计器坐标系，m）
    Vec3 velocity = Vec3::Zero();    // 中心速度（估计器坐标系，m/s）
    Vec3 acceleration = Vec3::Zero();// 中心加速度（估计器坐标系，m/s^2）
    double yaw = 0.0;                // 机器人 yaw（rad，绕估计器系 +Y 轴）
    double yawRate = 0.0;            // yaw 角速度（rad/s）
    double yawAccel = 0.0;           // yaw 角加速度（rad/s^2）
    double radius = 0.0;             // 中心到装甲板中心的水平半径（m）
    std::array<double, 3> heightDiff = {0.0, 0.0, 0.0};

    // 读取指定板相对 0 号板的高度。
    double armorHeight(int index) const;
    // 按板号返回全部相对高度。
    std::array<double, 4> armorHeights() const;
    // 相邻装甲板高度差：[h1-h0, h2-h1, h3-h2, h0-h3]
    std::array<double, 4> adjacentHeightDiffs() const;
    // 对角装甲板高度差：[h2-h0, h3-h1]
    std::array<double, 2> diagonalHeightDiffs() const;
    // 返回 1 号板与 0 号板的高度差。
    double adjacentHeightDifference() const { return heightDiff[0]; }
    double diagonalHeightDifference() const { return heightDiff[1]; }  // 2 号板与 0 号板的高度差。
};

struct UpdateResult {
    bool accepted = false;
    bool gated = false;
    int armorIndex = -1;        // 关联到的装甲板编号
    double mahalanobis = 0.0;   // 被选中候选解的 d^2
};

// 4 装甲板地面兵种的中心位姿 EKF。
// 状态：[center(3), velocity(3), acceleration(3), yaw, yawRate, yawAccel, radius, d1, d2, d3]
// 测量：[armor_center(3), armor_yaw]（由单块装甲板 PnP 位姿得到）
class RobotPoseEkf {
public:
    using Vec16 = Eigen::Matrix<double, 16, 1>;
    using Mat16 = Eigen::Matrix<double, 16, 16>;
    using Vec4 = Eigen::Matrix<double, 4, 1>;
    using Mat4 = Eigen::Matrix<double, 4, 4>;
    using Mat4x16 = Eigen::Matrix<double, 4, 16>;
    using Mat16x4 = Eigen::Matrix<double, 16, 4>;

    // 用给定的噪声和初始参数建立滤波器。
    explicit RobotPoseEkf(const RobotPoseConfig& config = RobotPoseConfig{});

    const RobotPoseConfig& config() const { return config_; }  // 当前滤波参数。
    bool initialized() const { return initialized_; }  // 是否已有有效的初始状态。
    const RobotState& state() const { return state_; }  // 当前整车状态估计。
    const Mat16& covariance() const { return covariance_; }  // 当前状态的协方差。

    // 丢弃当前跟踪状态，下次用新观测初始化。
    void invalidate() { initialized_ = false; }

    // 状态外推 dt 秒。
    void predict(double dt);

    // 用一帧检测到的单块装甲板 PnP 结果更新，自动关联装甲板编号。
    UpdateResult update(const ArmorPose& observation);

    // 预测指定编号装甲板在估计器坐标系中的位姿（用于可视化/验证）。
    ArmorPose predictedArmorPose(int armorIndex) const;

    // 从装甲板旋转矩阵中提取 yaw（R = Ry(theta) 时返回 theta）。
    static double extractYaw(const Mat3& R);
    // 将弧度值限制在 [-π, π) 区间。
    static double normalizeAngle(double angle);

private:
    struct Measurement {
        Vec4 residual = Vec4::Zero();
        Mat4x16 H = Mat4x16::Zero();
        Mat4 S = Mat4::Zero();
        double d2 = 0.0;
    };

    // 用第一块装甲板的观测建立整车状态。
    void initialize(const ArmorPose& candidate);
    // 计算观测与指定板位的匹配误差。
    Measurement evaluate(const ArmorPose& candidate, int armorIndex) const;
    // 用已通过门控的观测修正状态。
    void applyUpdate(const Measurement& measurement);
    // 查询指定装甲板的相对高度。
    double armorHeightByIndex(int armorIndex) const;
    // 根据偏航角构造绕 Y 轴的旋转矩阵。
    static Mat3 rotationY(double yaw);

    RobotPoseConfig config_;
    Mat4 Rmeas_ = Mat4::Zero();
    RobotState state_;
    Mat16 covariance_ = Mat16::Zero();
    bool initialized_ = false;
};

}  // namespace rm_aim
