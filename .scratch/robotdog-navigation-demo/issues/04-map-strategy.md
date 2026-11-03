Status: closed
Category: enhancement
Labels: wayfinder:grilling
Parent: ../spec.md
Blocked by: 01-demo-scope.md, 02-localization-options.md, 03-feasibility-gates.md, 08-field-layout.md
Assignee: Codex

# 决定先验地图与建图策略

## Question

首个场景使用人工测量/预设的占据栅格、雷达扫描建图，还是仅局部障碍表示？选择所需坐标系、初始位姿设定、地图精度、障碍物膨胀和地图更新策略，并说明何时需要真正建图。

## Context

招新题目提供先验栅格图和真值位姿；真机不能直接继承这些条件。
首个场景应允许改变障碍布置后，仅更新地图和任务参数，不修改导航算法；当前暂不决定现场建图还是导入人工绘制地图。

## Comments

### Resolution — 2026-10-10

- **先试 2D 雷达路线，建图不作为首版必需成果。** 本机已用 YDLIDAR SDK 读到带角度和距离的平面扫描点；尚未验证 2D SLAM、定位和树莓派实时运行。可先以 Cartographer 2D 这类扫描匹配方案试建图和位姿输出。其官方文档说明 2D 模式可选择不使用 IMU，里程计输入也可选。[算法说明](https://github.com/cartographer-project/cartographer_ros/blob/master/docs/source/algo_walkthrough.rst)、[ROS API](https://github.com/cartographer-project/cartographer_ros/blob/master/docs/source/ros_api.rst)
- **建图失败时允许人工绘制当前布置的先验占据地图。** 地图可供路径规划，但地图本身不会给出机器人实时位姿；仍需另行跑通与该地图兼容的 2D 扫描定位。Cartographer 的纯定位流程使用先前保存的 `.pbstream` 地图状态，不能默认直接读取手绘图片完成定位。[官方流程](https://github.com/cartographer-project/cartographer_ros/blob/master/docs/source/your_bag.rst)、[调参说明](https://github.com/cartographer-project/cartographer_ros/blob/master/docs/source/tuning.rst) 若手绘地图无法配合可靠定位，就进入“决定无法获得可靠连续位姿时的 Demo 退路”，而不是把手绘地图视作已解决导航。
- 不论地图来源，规划层使用同一种带物理尺度、原点和障碍语义的 2D 占据表示；标记起点允许人工初始化位置与朝向。固定障碍更换布置后更新地图与起终点参数，不改算法或硬编码路线。障碍膨胀依据实测机器狗扫过宽度与所需安全间隙确定，不在此票据预设像素分辨率或数值余量。
- 首版不依赖运行中自动重建地图或绕过突然出现的障碍；这些能力不阻塞定位和绕固定障碍到终点的 Demo。

### Decision update — 2026-10-22

用户已选择首版直接使用人工绘制的二值可通行栅格图。地图提供已知场景与规划空间；每次运行前人工将机器人放在地图起点并设定初始朝向，LiDAR 相对里程计从该位姿开始累计。地图不负责运行中重定位，短路线上的累计漂移作为已知限制。笔记本网页提供可编辑物理尺寸、占据格、起终点、机身膨胀和 A* 规划。约 3×3 m、5 cm 栅格是当前可编辑样例；实际场地与障碍尺寸由操作者按现场量取后输入。用户认可当前短时里程计可作为首轮导航输入。
