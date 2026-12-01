# Goubi Robotdog Navigation

This context defines the manually configured navigation scene and the robot pose used to run a supervised route through it.

## Language

**导航地图**：由操作者按选定坐标系绘制的场景网格，包含起点、终点和障碍；它用于路径规划，不代表由雷达采集的现实地图。
_Avoid_: 雷达地图, SLAM 地图

**LiDAR 里程计**：根据连续雷达扫描估计机器狗相对位移和朝向的过程；它提供位姿，不替代导航地图。
_Avoid_: 建图, 实时地图

**起始位姿锚定**：把操作者设定的导航地图起点位置和朝向，作为本轮机器狗位姿估计的坐标基准。
_Avoid_: 自动定位, 地图匹配起点
