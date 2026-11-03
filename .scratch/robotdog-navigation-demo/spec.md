# 机器狗导航 Demo 路线图

Labels: wayfinder:map
Status: open

## Destination

确定首个可在机器狗上演示的导航场景、技术路线、验收标准和分阶段进度，使后续实现可直接按决策推进。课程内容在 Demo 跑通后另行准备。

## Notes

- 项目背景见 `../../CONTEXT.md` 和 `../../docs/robotdog/README.md`；招新题目见 `../../../27笔试/down/Navigation/Instructions.md`。
- 首选小型、预设、安全可控的室内场地，除非场地或验收要求另有约束。导航场景、定位来源和自主程度须明确区分。
- 首个 Demo 可用常驻笔记本辅助计算；后续正式交付必须机载独立完成定位和规划，不依赖外部连接。
- 用户已授权实现笔记本端先验栅格地图、A*、里程计可视化和受监督的短路线导航原型。代码与只读采集可直接推进；真机运动仍需现场操作者确认看护、净空与急停准备。
- 本地 Markdown tracker 没有原生父子和阻塞关系；子票据位于 `issues/`，用 `Parent`、`Blocked by` 字段表达关系。
- 工作票据前先读 `docs/agents/issue-tracker.md`、`docs/robotdog/README.md`；讨论决策时应用 grilling 和 domain-modeling。

## Decisions so far

- [调查 2D 雷达与现有传感器的定位可行路线](issues/02-localization-options.md) — 先验证 Cartographer 2D 扫描匹配，RF2O 为备选；IMU、实时性和稳定性待真机实测。
- [确定首个导航 Demo 的场景与成功标准](issues/01-demo-scope.md) — 固定室内场地和起点，实时定位纠偏走含转弯路线，连续 3 次无碰撞且停在目标区域。
- [确定首个 Demo 的可复用场地形式](issues/08-field-layout.md) — 约 3×3 米开放场地设一个固定障碍，起终点分居两侧；换布置只更新地图和任务参数。
- [确定首轮导航试跑的最小前置检查](issues/03-feasibility-gates.md) — 先确认雷达方向与障碍可见、短指令能停、位姿持续更新；扫描匹配只做一次针对性修正。
- [决定先验地图与建图策略](issues/04-map-strategy.md) — 优先试 2D 扫描建图；建图不稳可手绘占据地图，但仍须单独解决实时定位。
- [决定路径规划到 XGO 指令的控制闭环](issues/05-planning-control.md) — 栅格规划、低速分段转向前进和实时纠偏；机端限时停止，Demo 可用笔记本，交付需机载独立运行。
- 当前用户决定（2026-10-22）：首版直接采用二值先验占据图，手工初始化地图起点与朝向，以已验证的 LiDAR 相对里程计跟踪短路线；本地浏览器显示地图、膨胀障碍、A* 路径和实时位姿。先实现工具并做一次集成试跑，不要求先完成单独的路线精度测试阶段。

## Not yet specified

首轮路线所需的关键决策已列为票据；暂无未能具体表述的在途问题。

## Out of scope

- 这张图不包含课程材料编写或招新题目求解。
- 逐帧真值录像、定位误差统计和精度调优留到 Demo 初步跑通后。
- 将笔记本辅助计算迁至机载独立运行属于 Demo 后的正式交付阶段；本图保留这一架构约束。
