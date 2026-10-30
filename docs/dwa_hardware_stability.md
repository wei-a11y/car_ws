# 实车 DWA 稳定性修改

本文记录当前仓库的上位机控制链修改。底盘固件另位于
`/home/xinxinzi/two/2_wheel_robot/motion_control_serial`，其修改见该工程的
`docs/firmware_stability.md`；控制器与底盘的联合实车验证尚未完成。

## 已实现

- DWA 订阅 `/odom`，检查 frame、速度有限值、消息年龄和单调时钟接收间隔。
- raw 指令变化按实际控制周期限制；实测速度的可达窗口计入 odom 样本年龄和
  `velocity_response_time`（默认 0.15 s）。两个窗口无交集时沿限加速度向反馈速度恢复，
  不再因普通执行滞后直接输出零；恢复候选仍进行碰撞和制动检查。
- 候选包含窗口内的零速度、实测速度和上一条指令，评分相同时优先稳定指令。
- 大角度对齐采用 0.60/0.35 rad 进入/退出滞回，并先按可达窗口减速。
- 轨迹预测按加速度逐步达到候选速度；路径误差改为平均值。
- 航向评分使用当前周期固定的目标方向，避免预测终点越过前视点后的方向翻转。
- 碰撞轨迹直接淘汰，并检查预测结束后减速到零的离散轨迹。
- Safety Gate 的平滑限幅参数移入 YAML；首次启动和所有停车后从零恢复。
  零 raw 指令、障碍和无效输入直接停车，不经过平滑减速。
- TF 陈旧、里程计超时或过度超前、时钟回跳/停滞、异常控制周期均输出零。

## 初始调试参数

参数位于 `src/controller/config/dwa_tracker.yaml`：

| 参数 | 值 |
| --- | --- |
| `max_linear` / `max_angular` | 0.20 m/s / 0.50 rad/s |
| `max_linear_accel` / `max_angular_accel` | 0.20 m/s² / 0.60 rad/s² |
| `control_period` / `max_control_dt` | 0.05 s / 0.15 s |
| `velocity_response_time` | 0.15 s（执行器响应预算，不是超时阈值） |
| `min_lookahead` / `max_lookahead` | 0.20 m / 0.35 m |
| `heading_weight` / `path_weight` / `smooth_weight` | 0.6 / 4.0 / 0.8 |
| `odom_timeout_sec` / `pose_timeout_sec` | 0.20 s / 0.25 s |
| `future_tolerance_sec` | 0.02 s |

`lookahead_ratio` 仍乘以到终点的距离，不是速度。前视点改为从邻近线段的投影位置按弧长插值，避免稀疏路径下选中身后的点；
没有新增路径分段或转角规划。`min_linear` 保留兼容参数，但动态窗口下界允许零，
以支持起步和制动。`collision_penalty` 保留兼容参数，已不能让碰撞轨迹被选中。

Safety Gate 的加速度上限为 0.50 m/s²、1.0 rad/s²，高于 DWA，主要作为最终限幅。
原有激光距离、frame 和速度安全阈值没有调整。这些参数不是已验证的制动能力。
碰撞检查仍依赖已有膨胀栅格和离散采样，不包含实时障碍预测或完整扫掠体积检查。

## 部署及诊断

```bash
cd /home/xinxinzi/cars_ws/car_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select controller
source install/setup.bash
```

停止原导航进程后，按原实车启动方式重启。当前 `navigation.launch.py` 默认选择 DWA，
加载 controller YAML 后还会加载 navigation baseline 和 launch 覆盖值。
不要在已有导航运行时额外启动第二个控制器。

核实实际生效参数和消息 frame：

```bash
ros2 param get /dwa_controller max_linear_accel
ros2 param get /dwa_controller max_angular_accel
ros2 param get /dwa_controller odom_timeout_sec
ros2 param get /dwa_controller use_sim_time
ros2 topic echo /odom --once
```

默认要求 odom 的 `header.frame_id=odom`、`child_frame_id=base_footprint`。
检查日志中的 `DWA stopped:` 原因，并同时观察 `/cmd_vel_raw`、`/cmd_vel`、
`/controller/safety/status`。`RAW_ZERO` 说明上游送来了零指令，不代表激光发现障碍。
DWA 现在按状态变化记录具体停车原因和恢复原因，避免不同原因共用日志限频而遗漏信息。
正常动作受加速度限制，故障停车允许立即归零。

若仍有 -25 ms 的 odom 年龄，默认 20 ms 未来容差将拒绝该数据。
应修复固件时间同步和测量时间戳，不能通过回填接收时刻或固定减去 25 ms 掩盖问题。
AMCL 配置没有修改，`/amcl_pose` 更新间隔也不能直接等同于定位失效。

## 验证

```bash
colcon test --packages-select controller --ctest-args --output-on-failure
colcon test-result --test-result-base build/controller/test_results --verbose
```

新增 DWA 核心及节点测试覆盖动态窗口、换向、对齐减速、碰撞硬拒绝、
预测后的制动碰撞、带速度反馈延迟的直线跟踪、10 Hz 采样保持/测量噪声/电机滞后下的连续巡航，
以及 odom/TF 过期和无效输入。
Safety Gate 回归测试检查停车后的重新爬升和零 raw 指令直接停车。
ROS 节点测试使用隔离 DDS 域及测试话题，不向实车发送速度。
