# 实时局部避障最小版本

## 修改文件

- `src/controller/include/controller/scan_obstacles.hpp`、`src/controller/src/scan_obstacles.cpp`：最新 scan 缓存、按采样时间投影与有效期。
- `src/controller/include/controller/dwa_tracker.hpp`、`src/controller/src/dwa_tracker.cpp`：扫掠碰撞、障碍空间索引、局部参考方向、轨迹评分、单调路径进度。
- `src/controller/src/dwa_tracker_node.cpp`：scan 接入、超时停车、Goal/Path 关联、到点停车保持与调试输出。
- `src/controller/config/dwa_tracker.yaml`：固定包络、预测时间、评分与时间限制。
- `src/controller/CMakeLists.txt`：scan 模块依赖、安装和测试注册。
- `src/controller/test/test_scan_obstacles.cpp`、`test_dwa_tracker.cpp`、`test_dwa_tracker_node.py`：分阶段验证及 DWA → Safety Gate 合成闭环。
- 本文。

A*、Safety Gate、URDF、主导航启动文件没有改动。保留用户已有的暂存调试日志。

## 审计与接口

现有链路为 `/goal_pose → 自定义 A* → /plan → 自定义 DWA → /cmd_vel_raw → Safety Gate → /cmd_vel`。
A* 使用 `/plan/inflated_grid`；DWA 当前位姿来自 `map → base_footprint` TF，速度来自 `/odom`，默认要求 `odom / base_footprint`。
当前 URDF 雷达 frame 是 `laser`，Safety Gate 配置也要求 `laser`。DWA 读取 scan 自带的 frame，经该 scan 的时间戳查询完整 TF。

审计发现原 DWA 未接实时雷达、对已膨胀栅格另查 3×3、障碍成本只统计碰撞、最近点可回退、新 Goal 不会撤销旧 Path。
A* 已经把非零 Goal 时间戳原样保存在 Path header，本轮直接利用此接口，不改变消息或规划算法。

## 核心逻辑

1. scan 使用 SensorData QoS、depth=1。程序只保留一个最新待转换消息和一份最新有效快照。按原始采样时间非阻塞查询 TF，TF 晚到则重试；没有 latest-TF 替代。按 `scan_ignore_radius` 在雷达原点处过滤近回波，再经完整三维变换取 XY。
2. 有限量程点只接受闭区间 `[range_min, range_max]`。NaN、负 Inf、越界值不生成障碍点；正 Inf 按无回波处理。全 NaN/全无效帧不能作为空闲空间。非法元数据拒绝更新。重复和倒序时间戳不续期。Safety Gate 对前方扇区的无效数据仍执行原有更严格的拒绝规则。
3. 有效快照同时受采样时间和原始接收时刻的 steady-clock watchdog 约束。新消息缺 TF 不清空有效快照，重试成功也不把接收时刻改成重试时刻。真正超过 `scan_timeout_sec=0.30` 即输出全零；odom、位姿 TF、时钟和控制周期故障继续停车。
4. 实时点硬碰撞半径为 `robot_radius + safety_margin = 0.355 + 0.02 m`。每条候选轨迹检查起点、整个预测区间、区间之间的扫掠，以及预测后的制动过程。按区间平均速度积分；圆弧与弦之间用几何误差界覆盖。该误差界是扫掠检测的一部分，不是 latency_margin 或安全半径自适应。
5. 静态栅格已经包含车体膨胀，只检查预测中心扫过的栅格单元，不再加 3×3。两者的配置车体半径均为 0.355 m。注意主导航现有 `navigation_baseline.yaml` 将静态规划裕量覆盖为 0.25 m，DWA 雷达固定裕量为 0.02 m；静态地图因此更保守，不能把这两个裕量误当成不同车体半径。修改机器人包络时两处半径必须同步核实。
6. 碰撞轨迹直接淘汰，与障碍权重无关。剩余轨迹按平均路径误差、局部目标进展/航向、整个预测和制动过程的最小障碍间隙、速度及相邻指令变化评分。保留测量速度反馈和加速度可达窗口。
7. 当路径参考点的直达方向被挡住，在有限角度内选择可见的局部参考方向，用一个方向偏好处理对称障碍的选择。它只改变本周期参考点，不改写 `/plan` 或最终 Goal，不生成第二条全局路径。碰撞检查始终作用于最终候选轨迹。障碍绕过后直接恢复路径参考方向。
8. 路径进度以弧长记录，只增不减；每次只在前方有限弧长/点数内投影，前视点沿路径弧长插值。重复的相同 Path 不重置进度。
9. 新 Goal 立即清除旧执行路径并输出零，等待时间戳和终点都匹配的 Path。允许匹配的 Path 先于 Goal 到达，只缓存一份候选。空 Path 撤销执行。非零 Goal stamp 是可靠请求关联所需的接口：无时间戳 Goal 只保守接受回调之后生成的有时间戳 Path；无法可靠关联的消息保持停车，建议发布带时间戳的 Goal。
10. 距原 Goal 不超过 `goal_tolerance=0.15 m` 后保持零指令；位置抖出容差不会重启，下一次 Goal 重新启动任务。到点按 XY 判定，未添加终点朝向任务。

调试输出：`/controller/dwa/obstacles` 为 `geometry_msgs/PoseArray`，保留 scan 时间戳、frame 为 `planning_frame`；`/controller/dwa/status` 为 `std_msgs/String`。
常见状态为 `READY`、`WAIT_PATH`、`SCAN_UNAVAILABLE_OR_TIMEOUT`、`TF_UNAVAILABLE_OR_STALE`、`NO_VALID_TRAJECTORY`、`GOAL_REACHED`。
无可用局部运动时输出零，后续有效输入到来后重新计算；没有加入 STOP/WAIT_CLEAR 状态机或自动 A* 重规划。

## 雷达近距离回波过滤

按操作者要求，`config/dwa_tracker.yaml` 设置 `scan_ignore_radius: 0.40`，DWA 忽略
原始量程小于等于 0.40 m 的有效回波。距离从雷达原点计算，不是从车中心计算；
过滤后的点显示在 `/controller/dwa/obstacles`。该参数启动时只读，修改后需要重启 DWA；
设为 `0.0` 可关闭过滤。代码未加载部署 YAML 时默认关闭过滤。

该范围是明确选择的 DWA 近距离盲区，不代表其中只有自身回波。原始 `/scan`、AMCL
及 Safety Gate 的扫描输入不变；车体半径、静态地图碰撞检查和扫描超时检查也不变。
全部有效回波被过滤时会得到空障碍快照；全无效帧不会被当作空闲，失去新鲜扫描仍会停车。
若设置的过滤半径覆盖传感器整个量程，该帧会被拒绝。

## 编译和测试

每阶段先编译再测试后继续。复现命令：

```bash
cd /home/xinxinzi/cars_ws/car_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select controller plan --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo
colcon test --packages-select controller --ctest-args -R 'test_scan_obstacles|test_dwa_tracker|test_safety_gate' --output-on-failure
# 全量回归还会报告下述仓库现有问题，不应把它误报成全绿。
colcon test --packages-select controller plan --ctest-args --output-on-failure
colcon test-result --test-result-base build/controller/test_results --verbose
colcon test-result --test-result-base build/plan/test_results --verbose
```

- 阶段 1：原时间 TF、旋转和平移、缺 TF 重试、最新消息替换、倒序/无效数据；编译及 5 项 scan 测试通过。
- 阶段 2：硬碰撞淘汰、采样之间的障碍、制动段障碍、不重复膨胀、scan/odom/TF 超时；编译及相关核心/节点测试通过。
- 阶段 3：左右偏置圆障碍闭环均安全绕行、无全零 STOP/GO、指令变化受限、重回路径并到原 Goal；短暂缺 scan TF 不造成停车。
- 阶段 4：单调进度、重复路径、邻近回环分支、稀疏路径、新旧请求关联、Path 先到、Goal 到点保持、空路径取消。
- ROS 节点闭环使用真实 DWA 和未修改的 Safety Gate 进程，合成 361 束扫描、TF、odom 与理想差速底盘。障碍为路径上半径 0.18 m 的圆，目标距离 3 m；断言绕行偏差超过 0.5 m、回归误差小于 0.10 m、到点误差不超过 0.16 m、全程几何间隙大于 0.375 m、Gate 未触发 OBSTACLE_STOP、最后输出为零。该测试通过；这是软件合成闭环，尚无实车验证结果。
- 720 点、50 次控制计算的本机优化编译探针约 0.88 s（平均约 18 ms/次）。空间索引保留全部点和精确线段距离查询；该结果不保证实车最坏周期或实时调度能力。
- 最终本轮专项结果：DWA 核心 19 项、scan 5 项、DWA 节点 14 项，共 38 项通过；Safety Gate 核心 10 项、节点 18 项，共 28 项通过。修改的 C++ 文件单独 uncrustify 检查、Python flake8 及 `git diff --check` 通过。

完整回归发现的既有失败：`plan` 的 A* 4 项和路径处理 1 项断言失败。当前 `astar.cpp` 的 candidate 是单步代价，未累计 `current.g`，导致返回的总成本错误；本轮未修改 A*。`verify_robot_radius.py` 不支持当前 `arm_base_joint`，无法验证整车包络。未修改的 LQR/A* 源文件存在 uncrustify 失败；两包 xmllint 因下载不到远程 package schema 失败。本轮修改的文件单独进行格式检查，测试结果应与这些既有失败分别阅读。旧 build 目录还可能残留不再注册的测试 XML，应以本次 CTest 清单/日志为准。

## 实车验证步骤

1. 先测量导航时机械臂收拢姿态的整车 XY 包络，确认 `0.355 m` 半径确实覆盖底盘与附件。原核验脚本目前失败，不能把配置值当作新的整车几何证明。如果超出，先按实际包络同步修改静态规划和 DWA 的半径，再重新规划/验证，禁止缩小半径绕过保护。
2. 编译后 `source install/setup.bash`，停止旧导航实例，再按原主入口启动一个控制器：
   `ros2 launch bringup navigation.launch.py start_sim:=false controller_type:=dwa`。
   维持原雷达、底盘和定位启动方式。确认 `use_sim_time=false`、scan 为 `laser`、odom 为 `odom/base_footprint`，且 TF 无重复发布者。
3. 在 RViz 的 map 坐标系添加 PoseArray `/controller/dwa/obstacles`，让车静止后缓慢转向/平移，检查点是否始终贴住真实障碍。核查扫描时间、TF 外推错误及 `ros2 param get /dwa_controller scan_timeout_sec`；不要靠改成 latest TF 或无限延长超时掩盖问题。
4. 先走无遮挡直线，使用 RViz 发送原 Goal。确认 `/plan`、`/goal_pose` 的 stamp 匹配，DWA 为 READY，只有 Safety Gate 发布最终 `/cmd_vel`。到点后确认原始和最终 Twist 都为零，轻微定位波动不会重新启动。
5. 在空旷、有人可立即急停的场地放一个静止障碍挡住 `/plan`，给两侧留出超过实际车体包络的通道。低速验证偏离路径、连续绕行、绕后重新贴近原路径，且未重新发送 Goal 便到达原目标。同步观察 DWA 状态、`/cmd_vel_raw`、`/cmd_vel`、`/controller/safety/status` 和 `/controller/safety/min_range`。
6. 保持 Goal 不变，封闭局部通路，确认安全停车；移除障碍后应在数据恢复有效后继续计算。测试新 Goal 时先确认旧 Path 不再产生运动，匹配的新 Path 到达后才恢复。
7. 在受控条件下分别停止 scan、odom、定位 TF 发布，确认超过真实有效期后 raw 和最终输出归零；恢复后验证数据确实新鲜。单帧 TF 暂晚且上一有效扫描仍新鲜时不应 STOP/GO。Safety Gate 自身的无效输入和保护性停车仍须保留。
8. 用 `ros2 bag record /scan /tf /tf_static /odom /goal_pose /plan /controller/dwa/obstacles /controller/dwa/status /cmd_vel_raw /cmd_vel /controller/safety/status /controller/safety/min_range` 保存证据。若失败，先按状态、TF、点云位置、规划膨胀和制动距离定位原因；本版本未验证移动障碍速度预测、复杂凹障碍脱困或机械臂运动中的包络。
