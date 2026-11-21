# 当前默认：导航后执行现有 SO101 MoveIt 任务

联合入口默认 `arm_backend:=so101 arm_task:=open_door`，复用原导航与停稳门控，等待 `/so101_moveit_door/check` 的新 PLANNED 后调用一次 start，再依据完整阶段及实际终态推进任务。执行/规划失败、超时或取消按原保护停车，不自动重试。详见 [MoveIt联动说明](../../docs/so101_moveit_linkage.md)。

下文雷达精调和固定角度功能是保留的显式Mock测试，需选择 `arm_backend:=mock`；它们不再是默认实机动作链。

# 基础取送货任务

## 显式Mock：雷达精调、停稳后触发 OPEN_DOOR Mock

默认 `arm_task:=align`，导航到 A 后，使用雷达实时估计前方平面的相对距离和角度，
再低速精调。不需要提供门的地图坐标，也不做视觉或门身份识别；需要配置的
`fine_target_distance` 是希望车与平面保持的距离（当前 1.00 m），不是门的地图位置。
点数不足时报告实际点数、所需点数及底盘坐标系中的取点区域，以便检查回波。

组合入口启动现有 OPEN_DOOR 服务；两阶段对准成功并连续
停稳 0.5 s 后发布 ALIGN_SUCCESS，再单次调用 `/arm/open_door`，执行既有 Mock 序列。
沿用原 goal_selector、task 去重/规划关联、FinalYaw 闭环和唯一 raw 速度发布者。
A 的 x/y/yaw 继续来自 `config/waypoints.yaml`。A 应位于柜门前、朝向柜门，
在有全周转动空间的预对准位置；主要朝向调整在这里完成，随后只作小范围雷达修正。
不自动生成中间点；A 的现场可达性和预对准空间需在当前地图确认。

2026-11-05 到点衔接修正：部署配置 `car_description/config/navigation_baseline.yaml`
将 DWA `goal_tolerance` 收紧为 0.10 m，task 的 `position_tolerance` 保持 0.15 m。
避免刚进入 0.15 m 边界就停止导航，随后转向时一次小幅定位更新导致任务失败；
并不保证任意定位跳变或精调行程始终落在到点范围内，超限仍会停车。
位置超限日志现在包含实际距离、上限、当前位置和目标；雷达精调误差超限日志
包含测得距离、目标、距离误差及角度误差。已有失败轮次不会自动恢复，重启并重新发目标。

```text
导航到 A 附近 -> ALIGN_YAW（原目标 yaw 闭环，平移为零）
  -> ALIGN_FINE（雷达法线 yaw 微调，再低速前进调距）
  -> WAIT_STOPPED（雷达误差持续达标、实际连续停稳 >=0.5 s）
  -> task_result=ALIGN_SUCCESS -> GRASPING（底盘持续零速，执行 OPEN_DOOR Mock）
  -> task_result=SUCCESS，WAIT_GOAL
异常 -> FAILED，保留 task_result=FAILED；动作执行中取消并等待其终态，不自动重试。
```

精调配置在 `config/nav_align.yaml`，叠加原 nav_grasp/nav_open_door 参数。
真实 RPLidar 使用扫描起始时间戳。2026-11-04 只读实测正常扫描年龄最高
0.264 s（采集约 0.135 s，加等待下一帧），原 task 的 0.25 s 门槛会误触发停车；
`fine_scan_timeout_sec` 已改为 0.30 s，与未修改的 Safety Gate 一致。
接收超时、时间戳失效、frame 不匹配现在分别报告；状态 JSON 优先显示 detail，
便于原始 `ros2 topic echo` 直接看到故障代码。参数只读，需重启组合 launch 后生效。

前方 ROI 点先通过扫描时间的 TF 转到 base_footprint，再以确定性 RANSAC + TLS
拟合直线；点数、线段长度、内点比例、残差都需达标。距离为底盘原点到柜门的垂距，
yaw 为朝向柜门的法线方向。当前目标距离 1.00 m、距离容差 0.01 m、yaw 容差 0.02 rad；
速度上限 0.025 m/s、0.06 rad/s，累计 odom 行程 <=0.10 m、累计转角 <=0.15 rad，
初始及运行误差分别限制为 0.08 m / 0.12 rad，精调期限 25 s。
误差超限、观测失效、漂离 A、速度异常或运动预算超限均失败停车。

现有 Safety Gate **禁止倒车**，故距离过近、需倒车时返回
`FINE_TOO_CLOSE_REVERSE_UNSUPPORTED`；应重新选择较远的 A，不能靠负速度调距。
源码雷达前移 0.155 m，Gate 释放距离为 0.65 m；
不能将底盘距离、雷达射线距离和车体净空混用；未改动 Gate 参数。

接管前和接管期间要求完整 360° 扫描，检查所有有效回波到 base_footprint 的距离，
保守预留 `fine_robot_radius + fine_clearance_margin + fine_max_travel = 0.555 m`
的圆形空间。侧后方障碍、盲区、NaN/非法回波、雷达/TF/Odom 失效均停止；
+Inf 仅按现有 Gate 的无回波约定处理。该检查是二维扫描和配置包络的保守检查，
不能证明扫描平面之外的空间或未验证的机械臂包络安全。直线拟合也不能识别柜门身份；
需让 A 面向唯一目标平面，歧义或点数不足会失败。

导航和对准期间通过 `/virtual_arm/joint_states` 检查全部八个关节的位置和速度，
直接读取既有 `arm_control/config/open_door.yaml` 的 HOME 与
`initial_positions.yaml` 的滑台/夹爪收回值，不复制 HOME 管理、不自动执行 HOME。
关节缺失、姿态不符、运动或数据过期时禁止导航和对准。夹爪接受原配置的
静止 OPEN 或初始闭合终态，以兼容 OPEN_DOOR 的最终收回姿态。
进入 GRASPING 后允许机械臂按原序列展开，底盘保持零速度并持续检查 TF/Odom、
时钟和控制源；底盘运动或反馈丢失会复用原取消接口中止动作。
组合入口的 align 模式直接用既有 HOME 初始化 Mock 硬件状态，不发回 HOME 轨迹，
不启动新的 HOME 管理。原独立虚拟机械臂和 open_door/fixed_grasp 模式仍使用原初始化。
启动后等待虚拟控制器 active、关节反馈就绪，再发 A。真实机械臂仍需使用其既有收回接口。

```bash
cd /home/xinxinzi/cars_ws/car_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --packages-select car_description arm_control task
source install/setup.bash
ros2 launch arm_control virtual_arm_navigation.launch.py arm_backend:=mock arm_task:=align controller_type:=dwa
```

真实底盘和雷达仍用原启动方式；结束旧导航/task 后再启动此组合入口。
另一终端加载相同环境。真实机械臂应在 `align_params_file` 中使用实际关节状态话题，
不能用虚拟反馈代替真实收回确认。
定位完成且确认 A 位于合适空间后：

```bash
ros2 run task goal_selector --ros-args -p target:=A
ros2 topic echo /task/align/status
ros2 topic info /cmd_vel_raw -v
ros2 topic echo /cmd_vel
```

`/cmd_vel_raw` 唯一发布者应为 nav_grasp_task，DWA 通过节点限定重映射发布到
`/task/arrival/navigation_cmd`；最终 `/cmd_vel` 仍只有 safety_gate 发布。
粗调、精调与 DWA 互斥；停稳、成功、失败、空闲期间 task 输出零。
`/task/align/status` 沿用原持久 String JSON，默认 `operation=OPEN_DOOR`。
先发布 `task_result=ALIGN_SUCCESS`，再进入 `GRASPING`；一轮 `trigger_count=1`，
原动作服务返回成功后才发布 `task_result=SUCCESS`、`grasp_result=SUCCESS`。
对准失败不触发动作；迟到的动作成功不会覆盖失败。
仅验证对准、暂不执行 Mock 动作时，保留以下显式开关；这时不启动开门服务，
停稳后以 `ALIGN_SUCCESS` 结束，`trigger_count=0`：

```bash
ros2 launch arm_control virtual_arm_navigation.launch.py arm_backend:=mock \
  arm_task:=align open_door_after_align:=false
```

重复请求不重新开始，下一轮仍需新的目标时间戳。
不要同时启动旧 open_door task，或向 /goal_pose 另发导航目标。

若改扫描 frame、距离或关节话题，请复制 nav_align.yaml 后使用
`align_params_file:=/absolute/path/nav_align.yaml`。当前源码 URDF 为 `laser`；
实际 `/scan` frame 必须与 TF 和既有 Safety Gate 部署一致，不能伪造 TF 或绕过保护。
独立 `ros2 launch task nav_align.launch.py` 只在已正确重映射 DWA 的导航中使用。

```bash
ctest --test-dir build/task \
  -R 'test_door_alignment|test_final_yaw|test_nav_grasp' --output-on-failure
```

新测试覆盖拟合、粗/精阶段互斥、闭环收敛、0.5 s 停稳重置、累计运动限制、
传感器/控制源/机械臂故障、真实 Safety Gate 的速度转发与 raw 看门狗。
测试采用隔离 ROS 域、合成柜门扫描和底盘响应模型，不启动真实底盘，
不代表已完成实车或 Gazebo 柜门场景验收。

2026-11-04 最新验证：`colcon build --packages-select arm_control task` 通过；
三组 CTest 合计 96 项通过（两阶段对准/开门 49、原 yaw 26、原 task 21）。
覆盖真实 Mock 控制器与原 OPEN_DOOR 服务的两轮执行、夹爪张开终态、仅对准开关、
重复目标、底盘运动/朝向变化取消、迟到成功不覆盖失败和对准失败不触发。
最终回归在允许本机 DDS 通信的隔离 ROS 域中完成；受限环境中的一次运行出现输入
超时停车，未放宽任何安全或里程计阈值。组合入口 `--show-args` 已显示
`open_door_after_align` 默认 true。以上是 Mock/合成扫描闭环验证，现场柜门调距仍需实测。

## 可选：仅到点停稳后执行（arm_task:=open_door）

组合入口显式选择 arm_task:=open_door，复用现有 OPEN_DOOR Mock 八步程序和独立动作
YAML。只用 map/base_footprint TF 和 odom 做最终朝向闭环，不做视觉、柜门识别、
雷达精对准或 MoveIt。A 点继续读取 config/waypoints.yaml，不在控制代码复制坐标。

真实底盘/雷达按原方式启动，所有终端使用与底盘相同的 ROS_DOMAIN_ID 和通信设置，
不要沿用独立 Mock 测试域 77。结束旧导航 launch 后，用这个组合入口替换它，
不要并行运行第二套导航或单独追加 nav_open_door.launch.py 到未重映射的旧导航。

```bash
source /opt/ros/humble/setup.bash
source /home/xinxinzi/cars_ws/car_ws/install/setup.bash
colcon build --packages-select arm_control task
source /home/xinxinzi/cars_ws/car_ws/install/setup.bash
ros2 launch arm_control virtual_arm_navigation.launch.py arm_backend:=mock arm_task:=open_door controller_type:=dwa
```

完成原有 RViz 初始定位，另一终端加载相同环境后直接发 A（不需要 start）：

```bash
ros2 run task goal_selector --ros-args -p target:=A
ros2 topic echo /task/open_door/status
```

如果 virtual/run targeta 快捷命令对应这些 ROS 入口，可继续使用。
OPEN_DOOR 模式的目标必须经过 goal_selector 或 /task/nav_grasp/goal；直接使用
RViz 原 /goal_pose 工具会绕过 task 的任务接收，此时 task 不转发底盘运动指令。
RViz /initialpose 定位工具仍按原方式使用。

```text
WAIT_GOAL -> WAIT_PLAN -> WAIT_ARRIVAL
  -> ALIGN_YAW（位置到达，linear=0，低速转向）
  -> WAIT_STOPPED（朝向达标，连续停稳 0.5 s）
  -> GRASPING（执行 OPEN_DOOR） -> task_result=SUCCESS -> WAIT_GOAL
异常 -> FAILED，输出零速度；若机械臂在执行则取消，原结果确认前不接下一轮。
```

进入最终对准前必须有当前目标关联的成功规划、新鲜 DWA GOAL_REACHED、有效 TF，
位置误差不超过原 position_tolerance=0.15 m，且 odom 的平移和非平面角速度已停止。
一旦接管，不再切回平移导航；位置漂出、TF/odom 失效、控制源失效或对准超时都失败。
朝向或 odom 速度不满足条件时禁止触发机械臂；执行中继续检查，迟到的成功不能覆盖
失败。重复目标不重置导航或对准，一轮只触发一次，失败不自动重试。

最终 yaw 参数在 config/nav_open_door.yaml（叠加 nav_grasp.yaml），启动后只读：

| 参数 | 默认值 | 用途 |
| -- | -- | -- |
| heading_tolerance | 0.05 rad | 初始无需转向或停止后重启转向的边界，来自 nav_grasp.yaml |
| yaw_stop_tolerance | 0.03 rad | 已开始转向后的停止阈值，小于重启阈值，抑制阈值附近抖动 |
| yaw_kp / yaw_kd | 0.8 / 0.4 | 比例控制，加实际 odom 角速度阻尼；无积分项 |
| yaw_max_speed | 0.15 rad/s | 转向速度上限，约 8.6 度/s |
| yaw_max_accel | 0.3 rad/s² | 转向加速度限制；停止指令直接为零 |
| yaw_timeout_sec | 30 s | 从接管开始的对准/停稳等待期限 |
| stop_hold_sec | 0.5 s | 朝向达标后必须连续停稳的时长 |
| navigation_cmd_timeout_sec | 0.15 s | DWA 指令新鲜度门槛 |

控制使用最短角度误差，接近目标时减速；角速度反馈用于减速到零，不在误差未换向时
反向猛打。阈值间的噪声不会重新开始旋转，实际越过重启边界才再次闭环。以上是
首轮测试参数，不是实车调参或运动性能验收结果。

命令链只在外层组合 launch 调整，A*、DWA、AMCL、Safety Gate 核心和配置不修改：

```text
DWA --节点限定重映射--> /task/arrival/navigation_cmd
  -> task（导航透传 / yaw 接管 / 停车，唯一 /cmd_vel_raw 发布者）
  -> 原 Safety Gate -> /cmd_vel -> 底盘
```

重映射限定 dwa_controller，不改变 Safety Gate 订阅。task 对 DWA 来源、重复 raw
发布者、数据新鲜度和时钟进度作检查，接管后异常就停车/失败。启动、空闲、失败、
停稳和机械臂执行期间均输出零速度。task 心跳丢失由原 Safety Gate raw 超时停车；
Safety Gate 的扫描保护和障碍停车继续生效，本功能不绕过它。

现场重复测试可观察这些接口：

```bash
ros2 topic info /cmd_vel_raw -v
ros2 topic info /task/arrival/navigation_cmd -v
ros2 topic echo /task/open_door/status
ros2 topic echo /cmd_vel
```

预期 raw 唯一发布者 nav_grasp_task、导航输入唯一发布者 dwa_controller，最终
/cmd_vel 仍由 safety_gate 发布。记录 ALIGN_YAW、WAIT_STOPPED、SUCCESS/FAILED，
确认对准期间 linear 全为 0、角速度受限，停车后才开始机械臂动作。若始终不收敛，
先检查状态详情、TF/odom 和实车角速度反馈，再单独调整这份 YAML，不放宽停稳检查。

原 fixed_grasp 模式用 arm_task:=fixed_grasp 选择，关闭最终 yaw 功能和命令重映射，
保留原动作和接口。独立 open_door_mock.launch.py 仍用于不连接底盘的 RViz 测试。
机械臂本身仍为 Mock，不代表实际门环接触或真实开门。

```bash
colcon test --executor sequential --packages-select arm_control task \
  --ctest-args -R 'test_final_yaw|test_nav_grasp|test_open_door|test_fixed_grasp|test_grasp_server'
```

自动测试在隔离 ROS 域执行，使用测试 TF/odom、简单角速度响应模型、实际 DWA/Safety
Gate 进程和实际 Mock 控制器；不启动真实底盘，不代替现场重复验收。

## DWA 导航后触发固定抓取（单点联动）

`nav_grasp_task` 使用现有 DWA、planner、TF 和 odom，复用原固定抓取服务。
旧取送货状态机和恢复模式保持原样。本入口每轮只完成一个导航目标及固定抓取，
不自动发送送货或回程目标，不使用 MoveIt。

在 car_ws 根目录构建并加载环境：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --packages-select arm_control task
source install/setup.bash
```

真实底盘、雷达仍按原方式启动。组合入口现在同时启动导航、虚拟机械臂、task
和抓取服务；如果 virtual 指向这个入口，无需更改快捷命令：

```bash
ros2 launch arm_control virtual_arm_navigation.launch.py arm_backend:=mock arm_task:=fixed_grasp
```

启动时不会自动移动。完成定位后，直接运行原来的 run targeta（对应下面的
命令），不需要手动 start，也不要单独再启动 task 或 fixed_grasp_test：

```bash
ros2 run task goal_selector --ros-args -p target:=A
ros2 topic echo /task/nav_grasp/status
```

目标链为：

```text
goal_selector -> /task/nav_grasp/goal -> task 去重 -> /goal_pose -> 原 A* / DWA
到位 + 朝向正确 + 连续停稳 -> /arm/fixed_grasp -> 原 fixed_grasp_test
```

goal_selector 仍读取原 waypoints.yaml 的 x/y/yaw。一次启动的三次发布共用同一个
非零时间戳，表示同一次请求。task 接受后生成 task_id，并向 /goal_pose 原样转发
一次。本轮期间收到同一时间戳的重发或新时间戳的其他请求，均忽略、不转发、不排队，
不会重置导航或再次抓取。结束后再次运行 goal_selector，新时间戳可开启下一轮，
即使坐标相同也可以。上一轮延迟重发、完成前生成的目标不会开启新任务。

状态流为：

```text
WAIT_GOAL --新目标--> WAIT_PLAN -> WAIT_ARRIVAL -> WAIT_STOPPED -> GRASPING
  -> task_result=SUCCESS -> WAIT_GOAL
任一失败 -> FAILED -> 等待原抓取终态（若在执行） -> WAIT_GOAL
```

WAIT_GOAL 表示可接下一轮，不代表上一轮成功。/task/nav_grasp/status 为可靠、
持久的 String JSON，含 task_id、state、detail、goal_stamp_ns、trigger_count、
grasp_result、task_result、grasp_in_flight。task_result 保留上一轮 SUCCESS/FAILED，
直到接受下一轮目标才清空。失败任务不自动重试，迟到的成功不会覆盖失败。

触发条件沿用原来检查：当前 goal 时间戳对应的 /plan 和 planner SUCCESS，
新鲜 DWA GOAL_REACHED、map/base TF 的位置与朝向匹配、新鲜 /odom 的全部线/角速度
低于阈值并持续停稳。默认连续停稳 0.5 秒，接受目标后至少等待 1.1 秒；位置容差
0.15 m、朝向容差 0.05 rad。参数在 config/nav_grasp.yaml。这些是部署配置，
不代表实机定位或抓取精度保证。DWA 仍不自动做终点 yaw 对齐；若提示
HEADING_NOT_REACHED，task 继续等待，不旋转底盘或放宽检查。

抓取期间继续检查 TF/odom。移动、数据失效或超时会使任务失败并请求取消。
取消响应只代表请求发出；原抓取终态到达前不接受下一轮。若原服务失联，保留
in-flight 状态，不自动续跑。原固定抓取程序和动作 YAML 没有复制或重写。

/task/nav_grasp/start 仅保留兼容查询：空闲时回复已等待目标，忙碌时拒绝；
不会清空去重记录或开始新任务，正常使用不需要调用。

直接用 RViz 原工具发布 /goal_pose 仍是纯导航，不经 task；需要导航抓取时，
把目标发至 /task/nav_grasp/goal。纯导航的旧 goal_selector 用法可显式设置
-p goal_topic:=/goal_pose，但该模式不具备 task 去重和自动抓取。
本节点不发布 /cmd_vel_raw 或 /cmd_vel，不改变底盘控制算法。

可指定源码抓取配置或 task 参数：

```bash
ros2 launch arm_control virtual_arm_navigation.launch.py arm_backend:=mock \
  arm_task:=fixed_grasp \
  grasp_config:="$PWD/src/arm_control/config/fixed_grasp.yaml" \
  params_file:="$PWD/src/task/config/nav_grasp.yaml"
colcon test --packages-select arm_control task \
  --ctest-args -R 'test_grasp_server|test_fixed_grasp|test_nav_grasp'
colcon test-result --test-result-base build --verbose
```

若已自行启动导航和 Mock，也可单独使用 ros2 launch task nav_grasp.launch.py，
但不能与已包含该入口的组合 virtual 同时启动。不要同时运行旧 task.launch.py。
联动测试在隔离 ROS 域执行，覆盖 goal_selector 请求、task、原抓取服务和真实 Mock
控制器；导航 TF/odom/到位输入由测试节点提供，不启动真实底盘，不代替现场验收。

本阶段实现：每轮锁定 YAML 点位 → 取货点到点对齐停稳 → 模拟取货 3 秒 → 按到取货点的直线距离一次排序送货点 → 每点对齐停稳、模拟放货 3 秒 → 返回 home 对齐 → 等待下一次 start。无真实机械臂动作，无自动重试、跳站或断点恢复。

新增内容主要在 task；plan 最小增加末点目标朝向和关联诊断；controller 增加最终转向、到达反馈、禁止运动接口及诊断。Safety Gate、URDF、原导航 launch 未修改。

2026-10-13 合并兼容更新：启动入口和机械臂源配置以 `add_arm@a852a7a` 为准；下列构建、启动命令用于合并后的工作区，导航入口改为 `bringup`。task 的取放货仍是延时模拟，没有接入 MoveIt 或机械臂关节轨迹。下文 2026-10-09 的测试结果是历史记录，不代表合并后的构建或 Gazebo 验收结果。

## 构建与测试

以下命令均在 `car_ws` 根目录执行。产物和 ROS 日志放在 task 内；不写原工作区 build/install/log。不要混用旧终端里已经运行的导航节点，先结束旧运行，再从新 overlay 启动。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR="$PWD/src/task/logs/ros"
export PYTHONDONTWRITEBYTECODE=1
export TMPDIR="$PWD/src/task/logs/tmp"
mkdir -p "$TMPDIR"
colcon --log-base src/task/.colcon/log build \
  --build-base src/task/.colcon/build --install-base src/task/.colcon/install \
  --packages-select car_description arm_moveit_config bringup plan controller task
source src/task/.colcon/install/setup.bash
colcon --log-base src/task/.colcon/log test \
  --build-base src/task/.colcon/build --install-base src/task/.colcon/install \
  --packages-select plan controller task
colcon test-result --test-result-base src/task/.colcon/build --verbose
```

## 配置与启动

1. 编辑 `src/task/config/task_points.yaml`，用当前地图中确认可行的点替换示例。一个 home、一个 pickup、至少一个 dropoff；所有 name 必须唯一，x/y 单位米，yaw 单位弧度，frame 必须是部署的 map。完成后设置 `configured: true`。示例默认不能启动任务，地图坐标不等同 Gazebo world 坐标。
2. 每个终端加载上述 ROS、原 install 和 task 内的新 overlay，并设置 ROS_LOG_DIR。
3. 启动现有导航：

```bash
ros2 launch bringup navigation.launch.py
```

4. 在 RViz 用 `/initialpose` 设置正确初始位姿，确认 map、TF、里程计、LiDAR 和 Safety Gate 就绪。
5. 独立启动任务节点，显式传入源码 YAML，后续编辑文件无需重新构建：

```bash
ros2 launch task task.launch.py \
  points_file:="$PWD/src/task/config/task_points.yaml" \
  params_file:="$PWD/src/task/config/task.yaml"
ros2 service call /task/start std_srvs/srv/Trigger "{}"
```

start 的 success 表示配置已接受，随后异步禁止运动、确认停稳、解除禁止并发送第一目标；不代表本轮已完成。每次 start 重新读取点位，整轮不可变。运行中重复 start 被拒绝。运行期间禁止其他节点/RViz发送 `/goal_pose`。

导航和 task 的 `planning_frame`、`base_frame`、`odom_frame`、到点/朝向/停稳阈值必须一致。task.yaml 参数只读，修改后重启 task；点位 YAML 则每轮重新读。默认导航和取放货使用仿真时钟；动作延迟基于 ROS 时间，规划、导航、停止与输入看门狗使用墙钟。时钟暂停不会完成动作，长暂停/回跳会终止本轮。

## 状态与接口

| 接口 | 类型 | 含义 |
|---|---|---|
| `/task/start` | std_srvs/Trigger | 读取并锁定一轮配置 |
| `/task/status` | std_msgs/String（JSON，持久 QoS） | 任务编号、状态、当前点、故障及停稳确认 |
| `/task/events` | std_msgs/String（JSON） | PICKUP_STARTED/DONE、DROPOFF_STARTED/DONE、DELIVERY_ORDER、TASK_DONE |
| `/goal_pose` | geometry_msgs/PoseStamped | task 唯一输出的导航目标，不提供起点 |
| `/controller/lqr/reached_goal` | geometry_msgs/PoseStamped | 已接受路径时间戳和末点位姿；控制器周期发布，task 去重 |
| `/controller/lqr/set_inhibit` | std_srvs/SetBool | true 清路径、持续零速并拒绝路径；false 只解除禁止，不恢复旧路径 |
| `/plan/diagnostics` | diagnostic_msgs/DiagnosticArray | 规划结果、detail、goal_stamp_ns、path_stamp_ns |
| `/controller/lqr/diagnostics` | diagnostic_msgs/DiagnosticArray | 状态、首故障 detail、path_stamp_ns、inhibited |

所有话题及服务名可在 YAML 配置或重映射。规划器对非零目标时间戳原样传递到 Path；零时间戳目标兼容旧用法，以规划时刻生成 Path 时间戳。task 每个目标使用非零时间戳，并只接受匹配路径及到达反馈。禁止接口记录时间屏障，解除后迟到的旧请求路径仍不会恢复运行。

路径终点仍是占据栅格中心，非原始任意浮点位置。0.05 m 方格的坐标量化偏差最大约 0.0354 m，另有到点容差；不等于实际定位/机械臂精度保证。现有途中拐角仍停车对齐。朝向转动也经过 Safety Gate，阻挡时可能无法转向。

## 故障与日志

默认 `src/task/logs/tasks.jsonl`，10 MiB/文件，5 个备份。记录任务 UUID、UTC 墙钟、ROS 时间、阶段耗时、目标位姿、配置快照、排序、完成事件和失败快照。日志不记录原始传感器流。SIGINT/SIGTERM 正常退出时会请求禁止运动并限时等待停稳；强制杀进程或断电无法执行此请求，任务节点本身不是硬件急停。磁盘写入失败会拒绝 start 或终止运行。

```bash
ros2 topic echo /task/status
ros2 topic echo /task/events
ros2 topic echo /plan/diagnostics
ros2 topic echo /controller/lqr/diagnostics
tail -f src/task/logs/tasks.jsonl
```

故障快照含 planner、LQR、Safety Gate、min_range、cmd_vel_raw、cmd_vel 及诊断和接收年龄；未收到字段为 unavailable，非有限距离写为字符串，不生成非法 JSON。LQR 首故障 detail 包含几何误差、阈值、位置、段号和真实速度。RAW_ZERO 只是上游零命令，不作为任务根因。

默认规划超时 10 秒，单站导航超时 300 秒；临时障碍解除后可继续，超过期限终止，不自动降低保护阈值。失败调用禁止接口，并等待其响应及新鲜停稳里程计。无法确认时显示 STOPPING、stop_confirmed=false 并输出 STOP_UNCONFIRMED，拒绝新 start；仍继续等待确认，恢复后进入 FAILED。检查实际机器人状态，排除故障后手动 start，新一轮从取货开始。

日志权限、磁盘空间、无路径、TF/里程计/时钟失效、路径清除、跟踪错误和机械臂模拟期间位姿丢失都会有具体原因。需要同时查看上下游诊断；CLEAR 不意味着机器人应当运动。

## 验证边界

单元和节点测试覆盖状态机、相关反馈、超时及停止等行为。测试通过不代表真实 Gazebo 场景已经闭环验收；地图与 world 对齐、初始位姿、真实误差及安全距离需针对运行场景验证。后续排序代价从 `task_runtime.core.order_dropoffs` 的 scorer 接口扩展，本阶段仅实现直线距离。

## 本次实际验证结果（2026-10-09）

- plan/controller/task 构建通过；安装后的 task Python 节点与源码一致，`ros2 launch task task.launch.py --show-args` 通过。
- task：12 项核心测试、10 项 ROS 节点测试、1 项真实 A*/LQR/Safety Gate 联动测试全部通过。联动测试使用理想差速底盘传感器模型，实际包含前进、转向和回 home，不是 Gazebo 验收。
- LQR：19 项核心测试、15 项节点测试通过；A* 节点 12 项测试通过。新代码的 Python/CMake 风格检查和三个包的 XML 校验通过。
- 完整 `colcon test` 仍有两项原有失败：Safety Gate 的旧测试在 0.4 m 期待停车，但 HEAD 中配置 stop_distance 为 0.2 m；`verify_robot_radius` 不支持 HEAD 中已有的 `arm_base_joint` prismatic 关节。相关源文件、配置、测试和 URDF 均未修改，不通过调阈值或改模型掩盖失败。半径校验失败意味着本次不能确认当前整机碰撞包络。
- `colcon test-result` 汇总为 206 tests、0 errors、3 failures、19 skipped；同一 Safety Gate 失败在 CTest 和 pytest XML 各计一次，因此实际失败检查是上述两项。cppcheck 因已安装 2.7 版本的工具规则跳过，不能视为已完成静态检查。
- ROS 联动测试在允许本机 DDS 通信的环境运行，ROS_DOMAIN_ID 与普通运行隔离。XML 校验采用 ROS 官方 `ros-infrastructure/rep` 仓库的 `package_format3.xsd`、`package_common.xsd` 本地副本；默认 HTTP schema 访问受限，HTTPS 下载站证书也不匹配。当前工作区可在执行上述 test 命令前设置：

```bash
export XML_CATALOG_FILES="$PWD/src/task/.colcon/xml_catalog.xml"
```

该 catalog 和 schema 只在忽略的构建目录中，未修改任何 package.xml 的 schema 地址。完整失败详情保留在 `src/task/.colcon/build/{controller,plan}/Testing/Temporary/LastTest.log`。

## SO101 MoveIt通信后端

当前使用 `/so101_moveit_door`，不再调用旧固定姿态 `/so101_door_demo`。`/arm/open_door` 和 `/arm/cancel_open_door` 保留原契约；新增 `/task/nav_grasp/cancel` 复用原零速接管和机械臂取消，等待新静止里程计与机械臂终态才接下一轮。task核心导航/门控算法与数值参数未改，桥接层适配规划握手、新阶段、等待停稳和取消终态。

部署、预算、TF和验证边界统一见 [MoveIt联动说明](../../docs/so101_moveit_linkage.md)。
