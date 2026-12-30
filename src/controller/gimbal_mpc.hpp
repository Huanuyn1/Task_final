#pragma once

#include <Eigen/Core>

#include <memory>
#include <vector>

namespace rm_aim {

// 单轴云台线性 MPC 配置：状态 x = [theta, omega]，控制 u = alpha（角加速度）。
// 实际传给 TinyMPC 时把控制量改为 Δalpha，并增加上一拍角加速度作为状态：
//   z = [theta, omega, alpha_prev], u = Δalpha
// 这样角度/角速度/角加速度/Δalpha 都能直接写成 TinyMPC 的上下界约束。
struct GimbalMpcConfig {
    int horizon = 20;          // 预测步数 N
    double dt = 0.004;         // 控制周期 (s)

    // 代价权重：状态误差、控制量、控制变化率、终端权重
    double qTheta = 400.0;
    double qOmega = 0.001;
    double rAlpha = 1e-5;
    double sDeltaAlpha = 0.0;  // >0 时启用 Δalpha 平滑项
    double terminalTheta = 1.0;  // TinyMPC 使用 LQR 终端代价，此处保留兼容
    double terminalOmega = 0.001;  // 同上

    // 约束
    double thetaMin = -3.2;    // rad
    double thetaMax = 3.2;     // rad
    double omegaMax = 4.0;     // rad/s
    double alphaMax = 300.0;    // rad/s^2
    double deltaAlphaMax = 0.0;  // <=0 关闭 Δalpha 硬约束

    // TinyMPC / ADMM 求解器参数
    int maxIterations = 2000;
    double rho = 0.3;  // 与求解器内部的角加速度缩放一起使用
    double absTolerance = 1e-5;
    double relTolerance = 1e-5;
};

// 单轴云台 MPC（yaw 和 pitch 可各建一个实例）。
// 角度使用连续展开值；yaw 跨 ±pi 时请调用方先把参考角和当前角展开到同一圈。
class GimbalAxisMpc {
public:
    using VecN = Eigen::VectorXd;
    using MatN = Eigen::MatrixXd;

    explicit GimbalAxisMpc(const GimbalMpcConfig& config = GimbalMpcConfig{});
    ~GimbalAxisMpc();

    GimbalAxisMpc(const GimbalAxisMpc&) = delete;
    GimbalAxisMpc& operator=(const GimbalAxisMpc&) = delete;

    const GimbalMpcConfig& config() const { return config_; }

    // 设置当前状态（弧度、弧度/秒）。
    void setState(double theta, double omega);

    // 设置未来 reference：[theta_ref(k=1), ..., theta_ref(k=N)]。
    // 速度参考由角度序列差分得到；序列短于 horizon 时重复最后一个值，长于 horizon 时截断。
    void setReference(const std::vector<double>& thetaRefSequence);
    void setReference(double thetaRef);

    // 求解 QP，返回是否在 maxIterations 内收敛；alpha0Out 始终写入第一个控制量。
    bool solve(double& alpha0Out);

    // 一步完成：设置状态与参考 -> 求解 -> 返回 alpha。
    bool step(double theta, double omega, const std::vector<double>& thetaRefSequence,
              double& alpha0Out);

    const VecN& optimalControls() const { return optimalControls_; }
    const std::vector<double>& predictedAngles() const { return predictedAngles_; }
    double previousControl() const { return previousControl_; }
    double lastSolveMilliseconds() const { return lastSolveMs_; }
    int lastIterations() const { return lastIterations_; }
    bool lastConverged() const { return lastConverged_; }

private:
    struct Impl;

    GimbalMpcConfig config_;
    std::unique_ptr<Impl> impl_;

    double currentTheta_ = 0.0;
    double currentOmega_ = 0.0;
    std::vector<double> thetaRef_;

    VecN optimalControls_;
    std::vector<double> predictedAngles_;
    double previousControl_ = 0.0;
    double lastSolveMs_ = 0.0;
    int lastIterations_ = 0;
    bool lastConverged_ = false;
};

}  // namespace rm_aim
