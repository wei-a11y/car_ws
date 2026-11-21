# SO101 MoveIt 联动与显式 Mock 测试

当前默认入口与操作见 [MoveIt联动说明](../../docs/so101_moveit_linkage.md)。以下旧模型章节仅用于显式Mock测试。

此入口提供模型、Mock 关节控制、关节反馈、单关节测试和固定抓取程序。
task 联动通过独立抓取服务调用同一个已验证的固定抓取程序，不依赖 Gazebo、
MoveIt 规划或真实机械臂驱动。
硬件驱动、真实零位和反馈：**待机械臂到货后实车验证**。

## 已核对的模型与接口

- 模型直接读取 `car_description/urdf/car_urdf.urdf`，不复制或修改源几何。
- TF 链是 `base_footprint -> base_link -> arm_base_link -> arm_1_link ... arm_5_link`，
  两指和机械臂相机安装链接在末端；未启动相机节点。
- 五个旋转关节为 `arm_1_joint`～`arm_5_joint`，单位 rad；
  两指 `clamp_left_joint`、`clamp_right_joint` 为平移关节，单位 m，负值张开。
- 滑台 `arm_base_joint` 沿车体 Y 轴运动，本阶段只提供状态并保持初始值，
  不开放其命令接口。
- 初始位置来自本包 `config/initial_positions.yaml`，仅为显示初始化，不代表 HOME。
- 原 URDF 的 effort/velocity 为零。Mock 不模拟电机动力学，也不作为实机限值依据。

## 构建与启动

在 `car_ws` 根目录：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --packages-select car_description arm_control task
source install/setup.bash
ros2 launch arm_control virtual_arm_navigation.launch.py arm_backend:=mock arm_task:=align
```

该命令**替代** `ros2 launch bringup navigation.launch.py`，不要两者同时运行。
切换前结束旧导航的 launch；真实底盘、雷达等原有驱动继续按原方式启动。
原导航参数仍由其 launch 声明，例如：

```bash
ros2 launch arm_control virtual_arm_navigation.launch.py arm_backend:=mock arm_task:=align \
  controller_type:=dwa map_yaml:=/absolute/path/to/room.yaml
```

外层 launch 包含原 `bringup/navigation.launch.py`，对现有根节点
`/joint_state_publisher` 注入 `source_list` 和系统时间参数。
默认 align 模式对 DWA 做节点限定的速度话题重映射，由 task 统一选择导航、
目标 yaw 粗调、雷达精调和零速度指令，再经过原 Safety Gate。
现有 RSP 和 RViz 各启动一次；没有第二个 RSP、没有额外静态底盘 TF。
所有组件使用 `use_sim_time=false`。保留真实 `map -> odom -> base_footprint` 定位链。
组合入口默认包含 `task/nav_align.launch.py`，启动 task 和既有 OPEN_DOOR 服务。
align 模式按既有 HOME 配置初始化 Mock 状态；等待关节反馈就绪、完成定位后发 A。
雷达实时测量前方平面的相对距离和角度，用于精调；不需要提供门的地图坐标，
也不做视觉识别。精调达标并连续停稳 0.5 s 后，单次触发 OPEN_DOOR Mock。
动作期间底盘保持零速；`open_door_after_align:=false` 可选择只验证对准。
状态话题为 `/task/align/status`；显式 `arm_task:=open_door` 为仅到点停稳后执行，
`arm_task:=fixed_grasp` 为固定抓取模式。
完整启动、机械臂收回检查、参数和观察方法见 [task/README.md](../task/README.md)；
独立 Mock 显示入口不受影响。
该组合入口需要工作区已构建 task；不要再单独启动 task/grasp 服务。

`virtual_arm.launch.py` 只启动 Mock 控制器，不启动 RSP/JSP/RViz；单独追加到
已经运行、没有配置 source_list 的旧导航入口时，模型不会收到虚拟关节变化。

## 发布来源

| 数据 | 唯一职责 |
| --- | --- |
| `/virtual_arm/joint_states` | Mock 的 joint_state_broadcaster；只含八个机械臂/滑台/夹爪关节 |
| `/joint_states` | 原 joint_state_publisher 汇总输入；保留其他模型关节的原显示行为 |
| 机器人模型 TF | 原 robot_state_publisher；根据汇总关节状态发布 |
| `map -> odom`、`odom -> base_footprint` | 原真实底盘定位节点，虚拟控制器不发布 |

多个节点发布不同 TF 边是正常的；应检查同一 child frame 是否存在多个发布来源。
不要同时启动 display、MoveIt demo、Gazebo 或另一个 joint_state_publisher。
本入口不接管外部硬件驱动已有的其他关节发布者；若运行环境还存在额外
`/joint_states` 发布者，需先核对其关节所有权，不能直接认定没有冲突。

JSP 会缓存最后一次输入并持续发布，因此其输出的时间戳不代表虚拟控制器仍在线；
阶段 1～5 的显示验收还应确认原始 `/virtual_arm/joint_states` 持续更新。

## 单关节验证

先检查发布源与控制器：

```bash
ros2 topic info /joint_states -v
ros2 topic info /virtual_arm/joint_states -v
ros2 param get /joint_state_publisher source_list
ros2 control list_controllers -c /virtual_arm/controller_manager
ros2 topic echo /virtual_arm/joint_states --once
ros2 run tf2_ros tf2_echo base_link arm_5_link
```

预期全局 `/joint_states` 只有现有 JSP 一个发布者；原始虚拟状态只有一个广播器。
三个虚拟控制器均应 active。RSP 的机械臂 TF 随模拟位置变化，随真实小车位置移动。

单关节工具只访问 `/virtual_arm`，每次发送控制器组的完整位置向量，
其余关节保持最新反馈位置；验证 Action 结果和终点反馈，不自动执行动作序列。

```bash
ros2 run arm_control test_virtual_joint --joint arm_1_joint --position 0.1
ros2 run arm_control test_virtual_joint --joint arm_1_joint --position 0.0
ros2 run arm_control test_virtual_joint --joint clamp_left_joint --position -0.01
ros2 run arm_control test_virtual_joint --joint clamp_left_joint --position 0.0
```

机械臂与夹爪 Action 分别为
`/virtual_arm/arm_controller/follow_joint_trajectory` 和
`/virtual_arm/gripper_controller/follow_joint_trajectory`，均为
`control_msgs/action/FollowJointTrajectory`。
Mock 硬件只注册虚拟机械臂，不注册轮关节，不发布 `/cmd_vel` 或 `/odom`。

## 固定动作测试

下面的 `fixed_grasp_test` 是保留的独立回归工具，启动即执行；task 联动请使用
后面的等待触发服务，不要同时运行独立工具和联动服务。

先启动现有虚拟机械臂入口，另一个终端加载环境后运行：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run arm_control fixed_grasp_test
```

启动后执行一次 `HOME -> OPEN -> PRE_GRASP -> FORWARD -> CLOSE -> RETRACT`。
每步都等待 FollowJointTrajectory 返回 SUCCEEDED 且 error_code=0，才发送下一步。
拒绝、失败、超时或 Ctrl-C 会停止序列并取消尚在执行的目标，不会自动收回或继续。
正常完成返回 0，运行失败返回 1，配置错误返回 2。
不要同时运行其他机械臂命令工具，以免轨迹相互抢占。

固定角度及运动时间在 `config/fixed_grasp.yaml`，机械臂顺序为
`arm_1_joint`～`arm_5_joint`（rad），夹爪为左、右指（m）。
OPEN 为 `[-0.025, -0.025]`，CLOSE 为 `[0, 0]`。
RETRACT 默认回到 HOME 角度，夹爪保持闭合；滑台不发送命令。
修改源码配置时可显式传入文件，无需重新安装配置：

```bash
ros2 run arm_control fixed_grasp_test --config "$PWD/src/arm_control/config/fixed_grasp.yaml"
```

默认值是仅供 Mock/RViz 的演示姿态，不代表真实机械臂或碰撞检查已经通过。
根据当前 URDF、滑台为零时的 FK，`arm_5_link` 相对 `base_link` 的
HOME/PRE_GRASP/FORWARD 的 x 约为 0.4496/0.5811/0.6531 m；这是末端链接原点，
不等于实际夹持中心。关节插值不保证末端走直线。
先观察各姿态和过渡路径，再调整 YAML；真实抓取和负载能力待硬件到货后验证。

## 独立 OPEN_DOOR Mock 测试

此测试使用现有 Mock 的 arm_controller 和 gripper_controller，不加载导航、
task、MoveIt 或真实底盘驱动，也不调用 fixed_grasp。两个终端使用同一个独立
ROS 域（下面以 77 为例），与正在运行的导航/抓取域分开。

在 car_ws 根目录编译：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --packages-select arm_control
source install/setup.bash
```

终端 1，启动静止模型、单个 RSP/JSP、原 Mock 控制器和 RViz：

```bash
source /opt/ros/humble/setup.bash
source /home/xinxinzi/cars_ws/car_ws/install/setup.bash
export ROS_DOMAIN_ID=77
export ROS_LOCALHOST_ONLY=1
ros2 launch arm_control open_door_mock.launch.py
```

终端 2，执行一次完整流程，结束后节点退出：

```bash
source /opt/ros/humble/setup.bash
source /home/xinxinzi/cars_ws/car_ws/install/setup.bash
export ROS_DOMAIN_ID=77
export ROS_LOCALHOST_ONLY=1
ros2 run arm_control open_door_test
```

流程为 HOME → OPEN → PRE_DOOR → REACH_RING → CLOSE → PULL_DOOR → OPEN → RETRACT。
每步收到 Action SUCCEEDED 且控制器 error_code=SUCCESSFUL 才继续，不按固定 sleep
判断完成。拒绝、失败、超时或 Ctrl+C 时停止后续步骤，并请求取消尚未结束的目标。
成功日志为 OPEN_DOOR SUCCESS，退出码为 0；运行失败为 1，配置错误为 2。

所有姿态、夹爪值、顺序和等待时间均在独立的 config/open_door.yaml。
机械臂关节顺序为 arm_1_joint～arm_5_joint（rad），夹爪为 clamp_left_joint、
clamp_right_joint（m，负值打开）。默认臂姿态：

| 姿态 | 五个关节角（rad） | 时长 |
| -- | -- | -- |
| HOME / RETRACT | [0.0, 0.3, -0.6, 0.3, 0.0] | 3 s |
| PRE_DOOR | [0.0, 1.5, -1.5, 0.0, 0.0] | 3 s |
| REACH_RING | [0.0, 2.2, -2.2, 0.0, 0.0] | 3 s |
| PULL_DOOR | [0.0, 1.3, -1.5, 0.2, 0.0] | 3 s |

OPEN=[-0.025,-0.025]、CLOSE=[0,0]，各 1 s；总轨迹时长约 18 s，结束时夹爪打开。
配置在任何控制命令之前完整校验，包括最后的 RETRACT、全部关节位置限位和时长。
这些姿态仅演示伸出、闭合、回拉、松开的关节运动，不含真实门环坐标、碰撞检查、
接触力或门的运动模型；不代表真实开门成功。滑台保持原初始状态，不发送滑台命令。

修改独立配置后，可直接指定源码 YAML，无需改变 fixed_grasp.yaml：

```bash
ros2 run arm_control open_door_test --config "$PWD/src/arm_control/config/open_door.yaml"
colcon test --packages-select arm_control \
  --ctest-args -R 'test_open_door|test_fixed_grasp|test_grasp_server' --output-on-failure
colcon test-result --test-result-base build/arm_control --verbose
```

无图形环境测试可运行 open_door_mock.launch.py rviz:=false。该入口仅准备显示和
控制器，不自动执行动作。不要在同一个 ROS 域同时运行第二套 Mock/RSP/JSP，
也不要并发向这组控制器发送 fixed_grasp 和 OPEN_DOOR。

## task 触发接口

`virtual_arm_navigation.launch.py` 已包含等待触发的抓取服务与单点 task 节点。
goal_selector 把请求交给 task，由 task 去重后向原 `/goal_pose` 转发一次。
到位停稳后执行固定抓取；结束后自动等待下一次新目标，保留本轮 SUCCESS/FAILED。
完整任务步骤见 `task/README.md`。

仅在自行启动导航和 Mock、没有运行组合入口时，才单独执行
`ros2 launch task nav_grasp.launch.py`；该独立入口不启动导航、Mock、RSP 或 RViz。

`/arm/fixed_grasp` 为 `std_srvs/Trigger`：每次请求调用已验证的
`fixed_grasp_test`，完整六步退出码为 0 才返回 `success=true`。
YAML、轨迹执行及失败处理没有复制重写。执行中重复请求返回 BUSY，不排队。
本服务使用多线程执行器，因此长抓取请求不会阻塞忙碌拒绝或取消请求。

`/arm/cancel_fixed_grasp` 同为 Trigger：请求中断当前程序，由它执行原有的
控制器目标取消。取消服务响应只表示请求已发出；原抓取服务的终态响应才表示
本轮已结束。强制杀进程或程序报告停止未确认时，服务锁定为 STOP_UNCONFIRMED，
拒绝新动作；需核对虚拟控制器后重新启动服务。任务不会把这一情况当作成功。

接口参数在 `config/fixed_grasp_server.yaml`；默认整个调用期限 60 秒，
停止宽限 5 秒。修改抓取时长时，应同时检查 task 的等待期限。
task 联动不应手动另起第二个 `fixed_grasp_server`。

## 回归验证

```bash
colcon test --packages-select arm_control \
  --ctest-args -R 'test_virtual_description|test_virtual_arm|test_fixed_grasp|test_grasp_server'
colcon test-result --test-result-base build/arm_control --verbose
```

ROS 集成测试使用隔离 ROS_DOMAIN_ID，只启动 Mock、JSP 和 RSP；
覆盖七个可控关节、唯一发布者、TF 角度/平移、底盘 TF 改变后机械臂随动，
以及非法/轮关节指令拒绝。不会启动真实导航或底盘驱动。

## SO101 MoveIt 控制后端（当前默认）

当前联合入口默认 `arm_backend:=so101 arm_task:=open_door`。它只调用已有 `/so101_moveit_door`，等待新 PLANNED 后才 start，最终实际完成才返回成功。原 HOME/RETRACT 固定角度后端不再用于默认实机链路。

完整启动、接口对应、失败/取消、TF边界与测试记录见 [MoveIt联动说明](../../docs/so101_moveit_linkage.md)。

旧 Mock 的 align/fixed_grasp/open_door 测试仍保留，但必须显式选择 `arm_backend:=mock`，不会与SO101分支同时启动。上文是旧Mock功能说明，不能直接当作SO101实机配置。
