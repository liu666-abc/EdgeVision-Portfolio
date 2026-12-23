# ROS2/Nav2 移动机器人

基于厂家 mini Ackermann 平台的 ROS2 建图、定位、导航与可视化控制台项目。

[查看实验总览截图](evidence/navigation-overview.png) · 走廊侧移样本中，两种规划器从同一起点到达同一目标附近。图中为板端生成的路径，未执行车辆运动。

## 硬件与软件

- RDK X5、厂家 mini Ackermann 底盘、N10Plus 2D 激光雷达（460800 baud，`/scan` 约
  10 Hz）、IMU、编码器。
- ROS2 Humble/TROS、Nav2、AMCL、slam_toolbox、rosbag。
- 控制台：Python、aiohttp、WebSocket、Canvas、HTML/CSS/JavaScript。

## 实现范围

- 联调现有 ROS2 驱动与 launch，检查 topic 频率、TF、AMCL、lifecycle 和地图发布。
- 使用 A4 走廊地图进行 Nav2 到点和地图外静态纸箱绕行实验。
- 在厂家驱动和底盘参数基础上，完成 Ackermann 速度/转角约束，并将含 `Spin` 的默认 Nav2
  行为树切换为内置 `navigate_w_replanning_distance.xml`。该方案无自动恢复动作，
  规划失败时直接 abort；参数为 `vx_max 0.15 m/s`、`wz_max 0.43 rad/s`、
  `min_turning_r 0.35 m`。这些是配置值，未做实车最小转弯半径验证。
- 实现独立 ROS2 桥、FastDDS 预热节点和 WebSocket 控制台，支持建图、保存地图、
  Nav2 切换、初始位姿、目标下发与安全停止。
- 复现 FastDDS 首参与者异常：第一个 participant 可枚举 publisher 但收不到样本，
  第二个正常；控制台通过预热 participant 规避，同栈同代码 A/B 对照可复现。

## 实测结果

| 项目 | 结果 |
|---|---|
| 地图 | 708×260 @ 0.05 m/格 |
| scan-to-map 自洽性 | 自建脚本：97.6% 采样点在 1 格内，平均最近占据格距离 2.4 cm |
| 静态到点 | 19 s，0 次恢复，最大横向误差 6.5 cm |
| 开环对照 | 同场地横向漂移 36 cm |
| 地图外静态纸箱绕行 | 单次成功，绕行约 0.45 m，回中线约 8 cm |
| 控制台 | `ACTION SERVER READY`，遥测 20 Hz，场景 10 Hz，地图 2 Hz |

## 目录

- `console/`：WebSocket 控制台、独立 ROS2 桥、Web 前端和 smoke 工具。
- `launch/`：建图与导航专用 launch。
- `scripts/`：控制台、建图和导航起停脚本。
- `evidence/`：A4 结果说明、地图、AMCL 轨迹、Nav2 日志和验证脚本。

## 运行前提

需要已安装的 ROS2/TROS、厂家驱动、雷达驱动和目标底盘。设备文件名、话题和
地图路径应从 `console/config.example.json` 与环境变量确认后再运行。

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r console/requirements.txt
python3 console/server.py --config console/config.json --web-root console/web
```

详细说明见 `console/README.md`。

## 边界

结果绑定 `0.10 m/s` 附近、走廊贴墙场景、`map_a4_20261018` 和建图起点原点。
纸箱绕行为单次受控实验，不代表动态障碍、多场景成功率或功能安全认证。
控制台已验证项、未验证项和已知限制见
[console/LIMITATIONS.md](console/LIMITATIONS.md)。

## 故障复盘 · 地图灰色区域为何被当作空闲区？

在 RDK X5 加载 A4、A4b 两张历史走廊地图时，发现 Nav2 返回的未知栅格均为 0。逐格对照原图发现，灰度 205 对应占用值约 0.196，低于原空闲阈值 0.25，被判为空闲。仅在临时配置把阈值改为 0.15，两图分别恢复 150,754 和 174,972 个未知格，障碍格数不变。实车配置保持不变。

在 A4 静态地图上用厂家 Smac 混合 A* 规划器做四组对照。原配置虽禁止穿越未知区，仍为灰区目标返回 34 个路径点，其中 16 个落在灰格上。仅将空闲阈值从 0.25 调至 0.15 后，灰区目标规划中止。分别关闭未知区保留或允许穿越未知区，路径均重新出现。已知空闲目标四组均成功。实验未执行路径。

[启动前检查](scripts/map_preflight.py) · [7 项单元测试](scripts/test_map_preflight.py)。在 scripts 目录用 EVI_NAV_MAP=地图路径 EVI_NAV_PARAMS=参数路径 bash start_nav2_app.sh --check-map 仅检查地图，不启动硬件。依赖 Python 3 和 PyYAML。限定本项目 P5 三值地图和灰度约定。板端原配置两次均被拦截，两份临时修正配置通过。两种模式均通过[隔离接线测试](scripts/check_routes.py)，只运行三个安全节点，各观察 5 秒、351 条零速。底盘重映射仅做静态检查。

## RDK X5 两种规划器对照

A4 静态走廊地图，起点固定，25 个目标各重复 3 次。按规划器返回的耗时统计，不含网页和网络。两种规划器共用代价地图，先运行混合 A*，再运行二维 A*。

| Smac 规划器 | 返回路径 | 平均耗时 | 第 95 百分位 | 平均长度 | 路径峰值曲率均值 |
|---|---:|---:|---:|---:|---:|
| 混合 A* | 75/75 | 8.68 ms | 11.60 ms | 3.140 m | 0.99 m⁻¹ |
| 二维 A* | 75/75 | 4.21 ms | 8.51 ms | 3.156 m | 0.95 m⁻¹ |

二维 A* 在所有配对中耗时较短。混合 A* 在 45 组中路径较短，15 组等长，15 组较长。沿路径每 0.10 m 重采样，用相邻线段转角绝对值除以采样间距估计曲率。结果仅覆盖固定顺序、同一走廊的静态请求。二维路径未验证车辆转弯约束，返回路径不代表实车到达。

## 导航中止复核

对齐导航事件与 AMCL 时间戳后发现，纸箱绕行中止前，8 个定位样本的横向标准差由 17.6 增至 31.5 cm。控制器报告未取得足够进展，最后 9.11 秒缺少定位样本。协方差反映估计不确定性，现有记录无法将中止归因于定位漂移。

[运行记录与断流诊断](evi_recorder/) · 针对上述采样空窗，记录 13 路话题并区分从未收到、断流和恢复。板端隔离测试逐条解码 1,617 条合成消息，计数与摘要一致。

[控制链路静态自检](scripts/nav_preflight.py) · 发现控制器上限 0.15 m/s 超过输出保护上限 0.12 m/s，规划器允许倒车而监护只支持前进。独立配置将上限调至 0.12 m/s，采用 DUBIN 前进模型，修复灰度 205 误判后恢复 150,754 个未知栅格。隔离规划中空闲目标返回 11 点，未知目标中止。板端预检拦截了串口别名冲突。

**板端验证** · 三个安全相关包统一构建，37 项测试全部通过。仅启动仲裁、监护和输出保护节点，核对话题连接。无输入、未解锁时，5 秒内 351 条输出均为零。未接入底盘，未验证实车制动。
