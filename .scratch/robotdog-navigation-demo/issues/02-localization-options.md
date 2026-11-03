Status: closed
Category: enhancement
Labels: wayfinder:research
Parent: ../spec.md
Blocked by: none
Assignee: localization_research

# 调查 2D 雷达与现有传感器的定位可行路线

## Question

在尾装 YDLIDAR T-mini Plus 2D 雷达、XGO 可读 IMU、4 核约 4 GB 树莓派且当前未装 ROS 的条件下，哪些成熟的 2D 扫描匹配、定位/建图或雷达惯性方法适合作为首个 Demo 候选？各自需要哪些输入、标定、计算资源和可验证的失败条件？“类似 LIO”在这套硬件上具体应指哪类方法？

## Context

只调查候选方案和官方/原始资料，不在真机安装或运行。区分算法理论可用性与本机尚未实测的性能。既有 LiDAR 标定问题见 `../../lidar-field-calibration/issues/01-angle-offset-and-occlusion.md`。

## Comments

### Resolution — 2026-10-06

- 优先验证 Cartographer 2D 的纯 2D 扫描路线；其官方说明允许不依赖 IMU 和轮式里程计，但仍需要带时间戳的扫描、正确的雷达到机身外参及 TF。现有 Pi 的实时性、稳定性未验证。[算法说明](https://github.com/cartographer-project/cartographer_ros/blob/master/docs/source/algo_walkthrough.rst)、[ROS API](https://github.com/cartographer-project/cartographer_ros/blob/master/docs/source/ros_api.rst)
- RF2O 可作为相邻 2D 扫描估计相对运动的备选；相对里程计会漂移，不等于全局定位。[原项目](https://github.com/MAPIRlab/rf2o_laser_odometry)
- slam_toolbox 的典型接入需要有效的 `odom → base`，当前不能把它当作免里程计即插即用的方案。[原项目](https://github.com/SteveMacenski/slam_toolbox)
- FAST-LIO 是面向 3D LiDAR + IMU 的路线，不直接适配现有单层 2D 雷达。本项目所说的“类似 LIO”先具体化为 2D 扫描匹配，IMU 是否加入取决于标定和实测。[原项目](https://github.com/hku-mars/FAST_LIO)
- XGO 文档列出 IMU 数据，但本机采样率、时间戳、坐标系和噪声仍待实测。[XGO 文档](https://wiki.xgorobot.com/kb/the-xgo-series-robot/cmssskb5h000tlazoven4wz5v)

此票据只收敛算法候选，不宣称真机已跑通；实测判据由“确定真机定位与控制的最小验证门槛”决定。
