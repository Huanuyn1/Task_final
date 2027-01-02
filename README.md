# README

fork 本仓库，并在主分支中直接提交你的代码。请勿提交构建产物。

详细请参考 [Task.md](./Task.md)

# 开发里程

**12.26**
1. 正式fork本仓库，从之前的仓库里迁移部分源码，建立基础目录结构。

**12.27**
1. 完成工程初始化
2. 完成 Detector 模块迁移
3. 引入 LibXR v2.0.1
4. 完成 PnP Solver 模块迁移与重构
5. 完成 Detector、PnP、LibXR 的 Release 编译和链接验证

**12.28**
1. 适配 Bevy 仿真环境，移除 Detector 对过曝白色区域的依赖
2. 完成 EKF Tracker 模块迁移与重构，适配 PnP 单解输出
3. 实现四块装甲板的数据关联与整车运动状态估计
4. 初步完成 Bevy 共享内存通信与 Tracker 联合仿真验证
5. 完成 MPC 双轴正弦参考轨迹的 Bevy 仿真验证

**12.29**
1. 实现云台姿态反馈与双轴 MPC 闭环控制。
2. 修正 Detector 灯条倾角符号，减少跨装甲板误配。
3. 优化 MPC 代价函数与约束参数。

**12.30**
1. 完成主程序联调，接入 Bevy 评测器。
2. 优化远距离细灯条检测，Detector 和 PnP 统一使用浮点角点。
3. 加入弹道解算和 Planner，跑通 S1～S6。

**12.31**
1. 完成灯条端点亚像素精修。
2. 将同济和 Alliance 的开源方案适配到 Bevy，进行对比测试。
3. 对照仿真日志排查远距离测距误差和云台跟踪延迟。

**1.1**
1. 测试云台角速度滤波、MPC 参考前置和分距离发射策略。
2. 对比匀速和匀加速预测，排查变速时的外推过冲。

**1.2**
1. 合入 16 维 EKF 和 Bevy 平地约束位姿解算。
2. 优化高速旋转时的选板和发射时机。
3. 完成 S1～S6 三轮复测，平均 473.71 分，最高 486.22 分。
4. 离线测试命中概率模型，保留原有发射策略。

# 参考的开源项目

1. [同济 sp_vision_25](https://github.com/TongjiSuperPower/sp_vision_25) 借鉴了 Planner 根据目标预测位置生成云台参考轨迹的思路。
2. [Alliance rmcs_auto_aim_v2](https://github.com/Alliance-Algorithm/rmcs_auto_aim_v2) 参考了装甲板检测后再精修角点的做法。
3. [autoaim-demo](https://github.com/BandieraRosa/autoaim-demo) 直接使用了共享内存接口 `TalosIpc.hpp`。
4. [LibXR](https://github.com/xrobot-org/libxr) 用于平台初始化，[TinyMPC](https://github.com/TinyMPC/TinyMPC) 用于求解 MPC。

# 自己完成的部分和创新点

1. 从自己的 RM_aim 工程迁移并重构了 Detector、PnP、四装甲板 EKF 和双轴 MPC。
2. 针对 Bevy 的细灯条，用 RGB 色差精修灯条中心线和端点，减少远距离角点抖动。
3. 单独标定灯条中心距，结合装甲板 15° 内倾和两档板高做位姿解算。
4. 实现了考虑重力和空气阻力的弹道解算，根据转速切换跟板和等板两种模式。
5. 单独给 MPC 的参考轨迹加了 12 ms 前置，开火判断仍用原轨迹。目标迎面靠近时，根据接近速度修正连发间隔。
