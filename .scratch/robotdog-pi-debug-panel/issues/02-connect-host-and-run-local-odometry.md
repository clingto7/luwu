Status: ready-for-agent
Category: enhancement
Labels: wayfinder:map
Parent: ../spec.md
Blocked by: 01-pi-hosted-web-service.md
Assignee: Codex

# 将主机连接与 Pi 本地雷达里程计分开

## Goal

让操作者先确认机器人主机和本机设备接口可用，再显式启停 Pi 上的 LiDAR 里程计；连接主机本身不得产生 XGO 设防或动作副作用。

## Scope

- 在面板中展示独立的“主机连接/健康状态”，连接状态可查询、断开和恢复。
- 将“启动/停止里程计”作为连接之后的显式操作，并由 Pi 本机服务访问雷达。
- 对服务、主机或雷达启动失败提供可理解的错误状态；停止时释放本机串口/子进程资源。
- 使用替身硬件适配器验证连接、启停和失败/恢复状态。

## Explicit exclusions

- 不把主机连接与 XGO 连接/设防合并。
- 不在连接操作中构造会发送 reset/action 255 的 XGO 控制对象。
- 不修改导航控制器、运动指令、限幅、watchdog 或停止行为。

## Acceptance

- 未连接主机时，面板禁用启动雷达；连接成功后可以启动和停止里程计。
- 连接主机只探测服务/设备可用性，不进行 XGO 初始化、设防或运动写入。
- 雷达进程由 Pi 本机启动和停止，停止后串口可再次使用。
- 断开、启动失败、雷达退出等状态准确反映在页面，并可恢复重试。
- 现有导航与设防端点保持原样；没有运动逻辑差异。
