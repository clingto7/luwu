Status: ready-for-human
Category: enhancement
Labels: wayfinder:map
Parent: ../spec.md
Blocked by: 01-pi-hosted-web-service.md, 02-connect-host-and-run-local-odometry.md, 03-anchor-odometry-to-selected-map-pose.md
Assignee: Codex

# 集成调试面板工作流并验证现有导航兼容性

## Goal

把 Pi 访问、主机连接、雷达生命周期和起始位姿设置整合为清晰面板流程，并确认原有导航操作在新部署位置保持可用。

## Scope

- 页面上清晰区分连接 Pi 主机、启动/停止雷达、设置起始位姿、XGO 设防和开始导航。
- 连接主机或启动雷达不得隐式触发 XGO 设防；运动操作仍沿用当前独立设防和导航流程。
- 为现有页面加入使用替身 HTTP/SSE 与硬件适配器的状态流程回归验证。
- 在 Pi 上完成由第二台浏览器客户端访问页面、启动/停止里程计、检查起始位姿的现场验收。
- 现场导航验收由操作者确认场地净空、看护和急停后，沿用现有导航逻辑进行；记录通过情况和部署配置。

## Explicit exclusions

- 不重构或调参 A*、平滑、路径跟踪、速度映射、连续控制、XGO 命令、到点判定或任何故障停车路径。
- 不把仿真结果当作真机导航验收，不增加无人值守真机测试。

## Acceptance

- 替身集成流程验证连接状态门控雷达、所选朝向进入锚定、XGO 设防独立以及已有导航请求/停止流程未发生语义变化。
- 页面状态能区分主机断开、雷达停止/启动/运行、XGO 未设防/已设防和导航中。
- 在目标 Pi 上完成浏览器端人工验收；在操作者监督下确认当前导航闭环仍能到达目标并自行停车，或记录具体阻塞原因。
- 代码审查确认本 feature 没有改动现有运动控制算法与安全阈值。
