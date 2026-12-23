# evi_output_guard

独立 C++17 进程，检查前向监护节点是否持续输出。默认启动在 /evi_output_bench 命名空间，无底盘节点，不自动解锁。仅完成隔离验证。

~~~text
cmd_vel_nav / cmd_vel_manual → arbiter → cmd_vel_raw → supervisor → guarded → guard → guard_output
                                                        ↑ scan
~~~

guarded 与 guard_output 均为 geometry_msgs/Twist。guard_state 为 std_msgs/String。arm 与 disarm 为 std_srvs/Trigger。启动 LOCKED，解锁要求收到未过期的全零消息。ARMED 时转发符合限制的平面前进指令，零速立即发出。接收间隔达到 150 ms 时进入 LOST，定时器和新消息回调都检查时间，迟到消息不能抹掉超时。遇非法输入进入 INVALID。disarm 清除缓存并立即输出零。恢复必须再次收到新鲜零速并显式解锁。

参数见 config/guard.yaml，启动后只读。默认检查周期 20 ms，要求 1 ≤ period_ms < timeout_ms ≤ 1000。max_linear 和 max_angular 分别可降低至正值，上限为 0.12 m/s 和 0.45 rad/s。拒绝倒车、纯旋转、非平面、非有限和超限指令。阈值为实验配置，未做制动标定。

在含 evi_safety_supervisor 和 evi_velocity_arbiter 的 Humble 工作空间根目录执行以下命令。测试在本机独立通信域 103 内启动子进程，主动结束并重启测试监护进程三次。测试时不要与其他设备共用该域。

~~~bash
colcon build --packages-up-to evi_output_guard
source install/setup.bash
colcon test --packages-select evi_output_guard
colcon test-result --verbose
ROS_DOMAIN_ID=103 ROS_LOCALHOST_ONLY=1 ros2 launch evi_output_guard offline.launch.py
~~~

RDK X5 实测 8 个单元用例、1 个集成用例通过。三轮从观察端收到末条监护输出到保护首次清零为 161.3、157.4、169.5 ms。持续模拟导航输入，监护重启后带速解锁均被拒绝。未测实车制动或最坏延迟。Twist 无时间戳，按本机单调接收时间判断，不能识别持续重发的旧指令。无法覆盖保护进程本身失效、主机断电或底盘失控。

## 网页联调

使用上述离线启动文件验证零速解锁、模拟导航与遥控互斥、障碍清零及软件停止。模拟导航请求 0.08 m/s 时将前方距离改为 0.20 m，仲裁输出保持 0.08 m/s，监护与最终输出均归零。遥控测试到时自动锁定。话题图确认最终输出仅由测试面板订阅。
