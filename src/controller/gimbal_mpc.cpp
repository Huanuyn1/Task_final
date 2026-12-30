#include "gimbal_mpc.hpp"

#include <tinympc/tiny_api.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

namespace rm_aim {

namespace {

// TinyMPC 的无界占位值，和官方示例保持一致。
constexpr double kInfBound = 1e17;
// 内部以 128 rad/s² 为一个单位，外部接口和配置仍用 rad/s²。
constexpr double kAlphaScale = 128.0;
constexpr int kStateDim = 3;  // [theta, omega, alpha_prev / kAlphaScale]
constexpr int kInputDim = 1;  // Δalpha / kAlphaScale

}  // namespace

struct GimbalAxisMpc::Impl {
    TinySolver* solver = nullptr;

    ~Impl() {
        if (solver == nullptr) {
            return;
        }
        delete solver->solution;
        delete solver->settings;
        delete solver->cache;
        delete solver->work;
        delete solver;
        solver = nullptr;
    }
};

GimbalAxisMpc::GimbalAxisMpc(const GimbalMpcConfig& config)
    : config_(config), impl_(std::make_unique<Impl>()) {
    if (config_.horizon < 1) {
        throw std::invalid_argument("GimbalMpcConfig::horizon must be >= 1");
    }
    if (config_.dt <= 0.0) {
        throw std::invalid_argument("GimbalMpcConfig::dt must be > 0");
    }
    if (config_.rho <= 0.0) {
        throw std::invalid_argument("GimbalMpcConfig::rho must be > 0");
    }

    const int N = config_.horizon;
    const double dt = config_.dt;
    const double dt2 = dt * dt;

    // 增广模型：z = [theta, omega, alpha_prev]，输入 u = Δalpha。
    // alpha_k = alpha_{k-1} + Δalpha_k
    // theta_{k+1} = theta_k + omega_k*dt + 0.5*alpha_k*dt^2
    // omega_{k+1} = omega_k + alpha_k*dt
    tinyMatrix A = tinyMatrix::Zero(kStateDim, kStateDim);
    A << 1.0, dt, 0.5 * dt2,
         0.0, 1.0, dt,
         0.0, 0.0, 1.0;

    tinyMatrix B = tinyMatrix::Zero(kStateDim, kInputDim);
    B << 0.5 * dt2,
         dt,
         1.0;

    // 用归一化角加速度推进角度和角速度，第三行保持累加关系。
    A.block<2, 1>(0, 2) *= kAlphaScale;
    B.block<2, 1>(0, 0) *= kAlphaScale;

    tinyMatrix f = tinyMatrix::Zero(kStateDim, 1);

    tinyMatrix Q = tinyMatrix::Zero(kStateDim, kStateDim);
    Q(0, 0) = config_.qTheta;
    Q(1, 1) = config_.qOmega;
    Q(2, 2) = config_.rAlpha * kAlphaScale * kAlphaScale;

    tinyMatrix R = tinyMatrix::Zero(kInputDim, kInputDim);
    // TinyMPC 需要可逆的 R；sDeltaAlpha 为 0 时给一个极小正数。
    R(0, 0) = (config_.sDeltaAlpha > 0.0) ? config_.sDeltaAlpha : 1e-12;

    R *= kAlphaScale * kAlphaScale;

    // TinyMPC 的状态列数为 N+1：第 0 列是当前状态 x0，后面 N 列是预测状态。
    const int tinyHorizon = N + 1;
    int status = tiny_setup(&impl_->solver, A, B, f, Q, R, config_.rho,
                            kStateDim, kInputDim, tinyHorizon, 0);
    if (status != 0 || impl_->solver == nullptr) {
        throw std::runtime_error("TinyMPC setup failed");
    }

    // 状态上下界：第 0 列是当前状态，不做约束；后面 N 列分别约束 theta/omega/alpha。
    tinyMatrix xMin = tinyMatrix::Constant(kStateDim, tinyHorizon, -kInfBound);
    tinyMatrix xMax = tinyMatrix::Constant(kStateDim, tinyHorizon, kInfBound);
    for (int col = 1; col < tinyHorizon; ++col) {
        xMin(0, col) = config_.thetaMin;
        xMax(0, col) = config_.thetaMax;
        xMin(1, col) = -config_.omegaMax;
        xMax(1, col) = config_.omegaMax;
        xMin(2, col) = -config_.alphaMax / kAlphaScale;
        xMax(2, col) = config_.alphaMax / kAlphaScale;
    }

    // 输入上下界：N 个 Δalpha。
    const double deltaBound =
        (config_.deltaAlphaMax > 0.0) ? config_.deltaAlphaMax / kAlphaScale : kInfBound;
    tinyMatrix uMin = tinyMatrix::Constant(kInputDim, N, -deltaBound);
    tinyMatrix uMax = tinyMatrix::Constant(kInputDim, N, deltaBound);

    status = tiny_set_bound_constraints(impl_->solver, xMin, xMax, uMin, uMax);
    if (status != 0) {
        throw std::runtime_error("TinyMPC constraint setup failed");
    }

    impl_->solver->settings->max_iter = config_.maxIterations;
    impl_->solver->settings->abs_pri_tol = config_.absTolerance;
    impl_->solver->settings->abs_dua_tol = config_.relTolerance;
    impl_->solver->settings->check_termination = 1;
    impl_->solver->settings->en_state_bound = 1;
    impl_->solver->settings->en_input_bound = 1;

    optimalControls_ = VecN::Zero(N);
    predictedAngles_.assign(static_cast<std::size_t>(N), 0.0);
}

GimbalAxisMpc::~GimbalAxisMpc() = default;

void GimbalAxisMpc::setState(double theta, double omega) {
    currentTheta_ = theta;
    currentOmega_ = omega;
}

void GimbalAxisMpc::setReference(const std::vector<double>& thetaRefSequence) {
    const int N = config_.horizon;
    thetaRef_.assign(static_cast<std::size_t>(N), 0.0);
    if (thetaRefSequence.empty()) {
        return;
    }
    auto refAt = [&](int k) {
        const std::size_t idx = std::min<std::size_t>(
            static_cast<std::size_t>(k), thetaRefSequence.size() - 1);
        return thetaRefSequence[idx];
    };
    for (int k = 0; k < N; ++k) {
        thetaRef_[static_cast<std::size_t>(k)] = refAt(k);
    }
}

void GimbalAxisMpc::setReference(double thetaRef) {
    setReference(std::vector<double>{thetaRef});
}

bool GimbalAxisMpc::solve(double& alpha0Out) {
    using Clock = std::chrono::steady_clock;
    const auto start = Clock::now();

    const int N = config_.horizon;
    const int tinyHorizon = N + 1;
    TinySolver* solver = impl_->solver;

    // 当前状态：[theta, omega, 上一拍角加速度]。
    tinyVector x0(kStateDim);
    x0 << currentTheta_, currentOmega_, previousControl_ / kAlphaScale;
    tiny_set_x0(solver, x0);

    // 参考轨迹：第 0 列是当前状态，第 k+1 列是未来第 k+1 步。
    tinyMatrix xRef = tinyMatrix::Zero(kStateDim, tinyHorizon);
    xRef.col(0) = x0;
    for (int k = 0; k < N; ++k) {
        const double theta = thetaRef_[static_cast<std::size_t>(k)];
        double omegaRef = 0.0;
        if (N > 1) {
            if (k < N - 1) {
                omegaRef = (thetaRef_[static_cast<std::size_t>(k + 1)] - theta) / config_.dt;
            } else {
                omegaRef = (theta - thetaRef_[static_cast<std::size_t>(k - 1)]) / config_.dt;
            }
        }
        xRef(0, k + 1) = theta;
        xRef(1, k + 1) = omegaRef;
        // 第三行 alpha 参考为 0（对应 rAlpha 惩罚）。
    }
    tiny_set_x_ref(solver, xRef);

    const int status = tiny_solve(solver);

    // TinyMPC 的输入是 Δalpha；累计成实际角加速度。
    VecN deltaAlpha = solver->solution->u.row(0).transpose();
    optimalControls_.resize(N);
    double alpha = previousControl_;
    for (int k = 0; k < N; ++k) {
        alpha += deltaAlpha[k] * kAlphaScale;
        optimalControls_[k] = alpha;
    }

    const double alpha0 = std::clamp(optimalControls_[0], -config_.alphaMax, config_.alphaMax);
    alpha0Out = alpha0;

    // 预测角度：第 1..N 列的 theta（第 0 列是当前状态）。
    predictedAngles_.resize(N);
    for (int k = 0; k < N; ++k) {
        predictedAngles_[static_cast<std::size_t>(k)] = solver->solution->x(0, k + 1);
    }

    lastIterations_ = solver->solution->iter;
    lastConverged_ = (status == 0) && (solver->solution->solved != 0);
    if (lastConverged_ && std::isfinite(alpha0)) {
        previousControl_ = alpha0;
    } else {
        lastConverged_ = false;
    }
    lastSolveMs_ =
        std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    return lastConverged_;
}

bool GimbalAxisMpc::step(double theta, double omega,
                         const std::vector<double>& thetaRefSequence,
                         double& alpha0Out) {
    setState(theta, omega);
    setReference(thetaRefSequence);
    return solve(alpha0Out);
}

}  // namespace rm_aim
