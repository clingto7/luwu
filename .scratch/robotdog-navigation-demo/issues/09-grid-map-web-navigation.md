Status: ready-for-agent
Category: enhancement
Labels: wayfinder:map
Parent: ../spec.md
Blocked by: 04-map-strategy.md, 05-planning-control.md
Assignee: Codex

# 实现先验栅格地图与浏览器导航台

## Goal

在本机浏览器编辑带物理尺度的二值占据地图，运行 A*，显示机器狗从地图起点初始化后的 LiDAR 相对位姿和规划路径，并为现场受监督的短路线闭环导航提供入口。

## Scope

- 默认展示可编辑的约 3×3 m、5 cm 栅格样例；地图、起终点、初始朝向均可按现场修改。
- 用机身长宽的圆形外接半径和可调安全余量膨胀障碍，并把地图边界作为禁入区。
- A* 使用八邻接，不允许斜穿对角障碍；规划路径简化后作为跟踪目标。
- 本机 HTTP 服务只绑定 `127.0.0.1`。浏览器可启动/停止 2D 雷达里程计流并显示地图坐标系中的实时位姿。
- 导出/导入地图 JSON，便于换场地后只替换地图与任务参数。
- XGO 连接需操作者确认看护、净空和急停准备；连接会发送 XGO reset/action 255。运动控制仅发最多 0.35 秒的前进或转向脉冲，每次脉冲后等新鲜位姿再继续。
- 位姿过期、地图内无路或运动请求失败时发送停止。只处理预先绘制的固定障碍，不做突发障碍绕行或地图重定位。

## Starting assumptions

- 栅格 5 cm；默认地图 3×3 m。二者是模板值，现场可改。
- 机器狗长宽暂用已有估计 29×15.5 cm；额外 5 cm 安全余量是可改的起始值，不是实测安全距离。
- 以地图起点及初始朝向锚定 BreezySLAM 相对位姿。转向符号和短距离轴向采用现场样本的近似关系；首次整段导航用于集成验证。
- 位姿只相对起点累计，没有 map-based correction，长路径漂移仍可能增加。

## Acceptance

- 页面能显示并编辑地图、障碍膨胀区、A* 路径、起终点、机器狗朝向。
- 现场启动雷达后，位姿每秒约十次更新；停止后雷达串口释放。
- 在现场实测尺寸填入地图后，规划路径绕开膨胀障碍。
- 受监督导航中，失去新鲜位姿或无可行路径时停止；首次集成运行完成后决定是否需要进一步调整轨迹跟踪。

## Implementation update — 2026-10-22

- Starting LiDAR odometry uses the selected blue start as the map position anchor and resets the session heading to 0°, treating the robot's current head direction as map-forward.
- Live pose rendering includes the robot footprint and forward arrow.
- Navigation uses receding-horizon replanning: after each bounded motion pulse completes and a newer LiDAR pose arrives, it reruns A* from the current grid cell and executes only the first segment of the new smoothed route.
- The A* button now invokes planning without forwarding the browser click event as a start coordinate; live replanning requires a fresh pose and clears stale paths.
- The revised route controller is implemented but still needs supervised simulation review and a field run after operator readiness is confirmed.
