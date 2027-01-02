#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <thread>
#include <vector>

#include <Eigen/Geometry>
#include <opencv2/core.hpp>

#include "libxr.hpp"
#include "ipc/TalosIpc.hpp"
#include "armor_detector.hpp"
#include "pnp_solver.hpp"
#include "robot_pose_estimator.hpp"
#include "planner.hpp"
#include "gimbal_controller.hpp"

namespace {

const double farRange = 5.0;
const uint64_t observationTimeout = 30000000;  // 30 ms，超过后暂停发射
const uint64_t trackingTimeout = 150000000;    // 150 ms，超过后重新建轨
const uint64_t warmupTime = 180000000;         // 180 ms，等待初始速度稳定

// 连接仿真器，等相机内参就绪后再处理图像。
bool connectCamera(TalosIpc::TalosShmClient& shm, TalosIpc::CameraInfo& camera)
{
    while (!shm.TryConnect()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    while (!shm.ReadCameraInfo(camera)) {
        if (!shm.IsAlive()) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    std::cout << "Connected to Bevy simulator." << std::endl;
    std::cout << "Resolution: " << camera.width << " x " << camera.height << std::endl;
    std::cout << "fx = " << camera.fx << ", fy = " << camera.fy << std::endl;
    return true;
}

// 设置 Bevy 车辆的几何参数和 EKF 噪声。
rm_aim::RobotPoseConfig trackerConfig()
{
    rm_aim::RobotPoseConfig config;
    // 四块装甲板共用固定半径。
    config.initRadius = 0.209;
    config.initRadiusStd = 0.0;
    config.sigmaRadiusRandomWalk = 0.0;

    config.rangeReference = 4.0;
    config.speedReference = 1.0;
    config.sigmaPosXY = 0.003;
    config.sigmaPosY = 0.003;
    config.sigmaPosZ = 0.009;
    config.sigmaYaw = 0.025;
    config.sigmaJerk = 10.0;
    config.sigmaYawJerk = 20.0;
    config.initAccelStd = 5.0;
    config.initYawAccelStd = 10.0;
    config.gateChi2 = 30.0;
    return config;
}

// 把云台姿态转到跟踪器坐标系，用四个角点解算装甲板位姿。
bool solveArmor(const PnPSolver& solver, const std::vector<cv::Point2f>& corners,
                const Eigen::Quaterniond& orientation, rm_aim::ArmorPose& pose)
{
    Eigen::Matrix3d basis;
    basis <<  0,  0,  1,
             -1,  0,  0,
              0, -1,  0;
    const Eigen::Matrix3d rotation = orientation.normalized().toRotationMatrix();
    const Eigen::Matrix3d cameraToLevel = basis.transpose() * rotation * basis;

    double angle = 0.0;
    if (!solver.solveBevy(corners, cameraToLevel, pose.t, angle, pose.reprojRmse)) {
        return false;
    }
    pose.R = Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitY()).toRotationMatrix();
    return true;
}

// MPC 使用提前 3 步的参考角。末尾缺的 3 个点按最后一步的变化量补齐。
void shiftReference(const std::vector<double>& input, std::vector<double>& output)
{
    const int shift = 3;
    const int last = static_cast<int>(input.size()) - 1;
    const double step = input[last] - input[last - 1];
    for (int i = 0; i <= last; ++i) {
        const int j = i + shift;
        if (j <= last) {
            output[i] = input[j];
        } else {
            output[i] = input[last] + (j - last) * step;
        }
    }
}

// 按目标距离选取允许的对齐误差，单位为米。
double alignmentTolerance(double range)
{
    if (range < 3.5) return 0.038;
    if (range >= farRange) return 0.030;
    return 0.052;
}

// 根据上次出膛时间判断下一发的间隔是否足够。
bool intervalReady(const TalosIpc::RuntimeState& rt,
                   const rm_aim::RobotState& state, double range)
{
    if (rt.shot_count == 0 || rt.timestamp_ns < rt.last_fire_time_ns) {
        return true;
    }

    // 目标靠近时，后一发的飞行时间更短，两次命中的间隔也会缩短。
    const double radialSpeed = (state.center.x() * state.velocity.x()
                              + state.center.z() * state.velocity.z()) / std::max(0.1, range);
    double interval = 0.0;
    if (range >= farRange) {
        interval = 0.300;
    } else if (radialSpeed < -0.65) {
        interval = 0.055 - radialSpeed * 0.003;
    }

    // 上一发已出膛，这一发从请求到出膛还要 30 ms。
    const double elapsed = (rt.timestamp_ns - rt.last_fire_time_ns) * 1e-9;
    return elapsed + 0.030 >= interval;
}

}  // namespace

// 逐帧读取图像和姿态，更新跟踪结果并发送云台指令。
int main(int argc, char** argv)
{
    const bool enableFire = argc == 2 && std::strcmp(argv[1], "--bevy-fire") == 0;
    LibXR::PlatformInit();
    cv::setNumThreads(2);

    TalosIpc::TalosShmClient shm;
    TalosIpc::CameraInfo camera{};
    if (!connectCamera(shm, camera)) return 1;

    cv::Mat K = cv::Mat::eye(3, 3, CV_64F);
    K.at<double>(0, 0) = camera.fx;
    K.at<double>(1, 1) = camera.fy;
    K.at<double>(0, 2) = camera.cx;
    K.at<double>(1, 2) = camera.cy;
    PnPSolver solver(K, cv::Mat(), 0.13377f, 0.053887f);
    rm_aim::RobotPoseEkf ekf(trackerConfig());
    rm_aim::GimbalStateEstimator estimator;
    rm_aim::GimbalMpcConfig config;
    rm_aim::GimbalController controller(config);
    rm_aim::Planner planner(config.horizon, config.dt);
    std::vector<double> yawLead(config.horizon);
    std::vector<double> pitchLead(config.horizon);

    double yawRate = 0.0;
    double pitchRate = 0.0;
    uint64_t lastFrame = 0;
    uint64_t lastAccepted = 0;
    uint64_t trackStart = 0;
    const int gimbalIndex = static_cast<int>(TalosIpc::PoseIndex::Gimbal);

    while (shm.IsAlive()) {
        // 1. 只处理时间戳一致的新图像和云台姿态。
        TalosIpc::ImageMeta image{};
        TalosIpc::PoseMeta poses[4]{};
        const uint8_t* pixels = nullptr;
        if (!shm.TryReadSynchronizedFrame(image, poses, pixels)) {
            std::this_thread::sleep_for(std::chrono::microseconds(200));
            continue;
        }

        const TalosIpc::PoseMeta& gimbal = poses[gimbalIndex];
        const uint64_t now = image.timestamp_ns;
        if (!pixels || !image.width || !image.height) continue;
        if (now <= lastFrame || now != gimbal.timestamp_ns) continue;

        double dt = 0.0;
        if (lastFrame != 0) dt = (now - lastFrame) * 1e-9;
        lastFrame = now;

        // 2. 用相邻两帧的姿态算角速度，再做一次低通滤波。
        const float* q = gimbal.quaternion;
        Eigen::Quaterniond orientation(q[0], q[1], q[2], q[3]);
        rm_aim::GimbalState feedback;
        const bool haveFeedback = estimator.update(orientation, now, feedback);
        if (haveFeedback) {
            yawRate += 0.08 * (feedback.yaw_vel - yawRate);
            pitchRate += 0.08 * (feedback.pitch_vel - pitchRate);
            feedback.yaw_vel = yawRate;
            feedback.pitch_vel = pitchRate;
        }

        // 3. EKF 先预测到当前时刻，再用本帧的装甲板观测修正。
        if (ekf.initialized()) {
            if (now - lastAccepted > trackingTimeout) {
                ekf.invalidate();
            } else if (dt > 0.0) {
                ekf.predict(dt);
            }
        }

        // OpenCV 借用共享内存，检测过程中只读像素。
        cv::Mat rgb(image.height, image.width, CV_8UC3, const_cast<uint8_t*>(pixels));
        const std::vector<cv::Point2f> corners = detectArmorEndpoints(rgb);
        rm_aim::ArmorPose pose;
        rm_aim::UpdateResult update;
        if (!corners.empty() && solveArmor(solver, corners, orientation, pose)) {
            if (!ekf.initialized()) trackStart = now;
            update = ekf.update(pose);
            if (update.accepted) lastAccepted = now;
        }

        // 4. 规划未来的参考角，MPC 从本帧实际云台状态开始求解。
        const rm_aim::RobotState& state = ekf.state();
        const bool validTarget = ekf.initialized() && state.center.allFinite()
                              && state.velocity.allFinite() && state.center.z() > 0.1;
        rm_aim::GimbalCommand result;
        if (haveFeedback && validTarget && planner.plan(state)) {
            shiftReference(planner.yaw(), yawLead);
            shiftReference(planner.pitch(), pitchLead);
            result = controller.update(feedback, yawLead, pitchLead);
        }

        // 5. 角度转成度，角速度仍用 rad/s。开火检查用原始参考角。
        TalosIpc::GimbalCmd cmd{};
        cmd.timestamp_ns = TalosIpc::SystemNowNs();
        const double toDegrees = 180.0 / CV_PI;
        cmd.yaw_deg = result.yaw * toDegrees;
        cmd.pitch_deg = result.pitch * toDegrees;
        cmd.yaw_vel_radps = result.yaw_vel;
        cmd.pitch_vel_radps = result.pitch_vel;
        cmd.tracking = result.valid;

        const double range = std::hypot(state.center.x(), state.center.z());
        planner.setAlignTolerance(alignmentTolerance(range));
        TalosIpc::RuntimeState rt{};
        bool ready = true;
        if (shm.ReadRuntimeState(rt) && rt.launcher_enabled) {
            ready = intervalReady(rt, state, range);
        }

        const bool fresh = now - lastAccepted <= observationTimeout;
        const bool warmedUp = now - trackStart > warmupTime;
        cmd.fire_advice = false;
        if (enableFire && result.valid && haveFeedback && fresh && warmedUp && ready) {
            cmd.fire_advice = planner.aligned(feedback.yaw, feedback.pitch, yawRate, pitchRate);
        }
        if (!shm.PublishGimbalCmd(cmd)) return 1;

        if (image.seq % 100 == 0) {
            std::cout << "Frame: " << image.seq << " dt: " << dt
                      << " Detected: " << !corners.empty()
                      << " Accepted: " << update.accepted
                      << " Tracking: " << result.valid << '\n';
        }
    }
    return 0;
}
