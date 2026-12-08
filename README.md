# 机器狗导航演示

这是在 Luwu M 系列机器狗的树莓派上运行的二维雷达导航演示。网页提供地图编辑与导入、障碍膨胀、A* 路径规划、路径跟随仿真，以及受现场人员看护的真机导航操作。雷达里程计使用随仓库保留源码的 BreezySLAM；运动指令通过机器狗系统已有的 `xgolib` 发送。完整路线到点及自动停车已有现场操作者报告通过，换机器狗、地图和场地后仍须逐台验证。

## 从哪里开始

| 用途 | 入口 |
| --- | --- |
| 在电脑上查看页面与规划、仿真 | `python3 scripts/robotdog_nav_web.py`，打开 `http://127.0.0.1:8765/` |
| 在机器狗 Pi 上部署网页 | [部署与验收步骤](docs/robotdog/pi-nav-deployment.md) |
| 检查雷达 | `python3 scripts/read_robotdog_lidar.py --duration 2 --aggregate` |
| 检查雷达里程计 | `PYTHONPATH=third_party/BreezySLAM/python python3 scripts/run_robotdog_odometry.py --duration 10` |
| 对新机器一键验机 | `python3 scripts/check_robotdog_hardware.py --motion`（在 Pi 的交互终端运行） |
| 查看硬件与实测记录 | [机器狗技术记录](docs/robotdog/README.md) |

电脑上的页面可用于规划和仿真。雷达和真机控制需要在对应机器狗的 Pi 上运行；不要从电脑上的仿真结果推断该台机器狗已通过验收。仓库中的 `web/robotdog_nav/maps/sample-3x3-one-obstacle.json` 只是演示地图，使用真机前应按实际围墙、障碍及机身尺寸重新绘制、核对地图。

## 教师部署顺序

1. 在每台 Pi 上按[部署说明](docs/robotdog/pi-nav-deployment.md)克隆本仓库、编译 BreezySLAM 扩展、配置仅绑定私有网段地址的服务，并启动页面。
2. 先确认雷达串口和 XGO 串口可用，再读取雷达扫描、启动里程计并检查位姿更新。页面的“连接机器狗主机”只检查设备；“连接并设防”才会初始化 XGO，初始化本身会发送复位动作。
3. 输入与实物一致的地图，设置起点、朝向和目标，先在页面检查路径及安全距离。由现场人员准备停止控制并看护，再进行短距离真机试跑和完整路线验收。
4. 逐台记录 Git 修订、场地、起点、路径、位姿、到点停车和异常情况。换设备或场地时重新执行验收。

验机脚本会依次检查两个串口及依赖、雷达扫描、雷达里程计。加 `--motion` 后，在现场人员输入 `MOVE` 确认后执行两次短动作，并用里程计检查实际位移和转角。只检查传感器时不加 `--motion`。脚本末尾输出可复制留存的 `SUMMARY` JSON；这些短动作不能替代完整路线的现场验收。运行前关闭其他正在使用雷达或运控串口的程序。
若新机器的串口名称不同，可设置 `ROBOTDOG_LIDAR_DEVICE` 和 `ROBOTDOG_XGO_DEVICE`；验机脚本与导航服务使用同样的变量。

## 代码位置

- `scripts/robotdog_nav_web.py`：Pi 本机 HTTP 页面、设备接入、里程计进程、运动命令与状态接口。
- `scripts/run_robotdog_odometry.py`：YDLIDAR 扫描与 BreezySLAM 相对位姿流。
- `web/robotdog_nav/grid_nav.js`：栅格地图、障碍膨胀、A* 与路径处理。
- `web/robotdog_nav/pose_anchor.js`：地图起点与雷达相对位姿的坐标变换。
- `web/robotdog_nav/index.html`：地图操作、仿真和真机导航页面。
- `deploy/`：systemd 服务与环境变量样例。
- `third_party/BreezySLAM/`：上游 BreezySLAM 源码及其 LGPL-3.0 授权文本；编译后的扩展不入库。

`scripts/robotdog_repl.py`、`scripts/start_robotdog_repl.sh` 和各类采集、探测脚本主要是开发与调试工具，不是启动导航服务的必需步骤。仓库里的历史采集数据与硬件笔记用于复现实测背景；配置文件 `robotdog.ssh.conf`、密码、私钥和运行日志不随仓库发布。

## 本地验证

以下检查不接触机器狗硬件：

```sh
python3 -m unittest discover -s scripts/tests -p 'test_*.py'
python3 -m unittest discover -s scripts -p 'test_robotdog_*.py'
node --test scripts/test_robotdog_*.cjs
```

仿真使用理想运动模型，真机还受步态、雷达遮挡、定位漂移和场地误差影响。真机运行应在受看护的私有网络与围挡场地中进行；网页提供的停止操作不代替现场的人工停止准备。
