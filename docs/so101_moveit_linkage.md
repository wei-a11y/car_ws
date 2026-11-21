# SO101 MoveIt 与导航联动

2026-11-13：小车侧改为调用已完成的 `/so101_moveit_door`。不导入机械臂规划算法，不发布关节角，不启动第二套机械臂驱动或 MoveIt 执行节点。当前联合入口默认选择 `arm_backend:=so101 arm_task:=open_door`；旧固定角度抓取服务器及 Mock 控制器只在显式选择 `arm_backend:=mock` 时启动。

## 调用链

```text
/task/nav_grasp/goal（PoseStamped，map）
  → 原 task 去重与 /goal_pose
  → 原 A* → 原 DWA → task 速度接管 → 原 Safety Gate → /cmd_vel
  → 原到点、yaw 对齐、里程计连续停稳确认
  → /arm/open_door_coordinated（Trigger，等待最终结果）
  → 小车 so101_open_door_server
  → 核对现有 MoveIt 节点参数、唯一服务及状态来源（配置路径按真实路径核对，允许同一文件的安装符号链接）
  → /so101_moveit_door/check → 等待本次新 PLANNED
  → /so101_moveit_door/start_coordinated（只调用一次）
  → 原机械臂 OPEN→REACH→GRASP→PULL→RELEASE→RETURN→CLOSE
  → 逐阶段状态及最终 SUCCEEDED
  → /arm/open_door_coordinated 返回 success=true
  → task_result=SUCCESS，WAIT_GOAL，等待下一个新任务目标
```

PULL、夹爪值、目标文件、速度、RETURN/CLOSE、碰撞和到位检查均由机械臂原项目决定。默认 PULL 是原地保持；若该节点 `return_to_start=false`，适配器按它实际的五阶段协议确认结果，不另行添加动作。小车导航目标与机械臂抓取目标是两套坐标，名字同为 A 也不代表同一点。适配器不保存、覆盖或转换抓取目标。

小车适配器的代码默认值与 `config/so101_open_door_server.yaml` 现在统一使用
`/home/xinxinzi/armstudy/so101_workespace/src/so101-ros-ai-humble/so101_door_demo/config/target_real_5A68011875.yaml`，
对应当前 SO101 任务入口的默认配置。`expected_config_file` 必须是绝对 YAML 文件路径；
预检仍要求它与机械臂节点 `config_file` 解析后指向同一个文件，允许安装符号链接，
不同目录的同名文件仍会被拒绝。部署显式选择其他机械臂配置时，应通过
`bridge_params_file` 同步指定小车预期路径；文件名不再固定为旧 `door_demo_prepared.yaml`。
这里的机械臂配置不是导航点或保存的抓取目标文件。

## 接口对应

| 小车接口/旧约定 | 现在的处理 |
| --- | --- |
| `/arm/open_door`，Trigger | 接口保留；直到本轮实际完成才返回成功，接受 start 不算完成 |
| `/arm/open_door_coordinated`，Trigger | 到点开门使用此入口。机械臂收到本轮新鲜的底盘许可才会下发轨迹 |
| `/task/nav_grasp/cancel`，Trigger | 新增整轮任务取消，导航和操作阶段均可调用；复用原零速/取消逻辑，等待新静止里程计和机械臂终态后再接受新任务 |
| `/arm/cancel_open_door`，Trigger | 转发 `/so101_moveit_door/stop`；应答不是停止确认 |
| `/so101_door_demo/check,start,stop,status` | 替换为 `/so101_moveit_door/check,start,stop,status` |
| check 成功即 start | check 成功只代表接受规划；须等待新 PLANNED |
| HOME…RETRACT 旧固定序列 | 换成最新节点实际的 OPEN…RETURN→CLOSE 状态协议，不复制轨迹 |
| 只处理 WAIT_ACCEPT/EXECUTING/VERIFY | 允许对应阶段的 PLANNING、VALIDATING，以及 GRASP/CLOSE 执行前的 WAIT_SETTLE；重复停稳等待与重新规划不推进阶段。停止时等待 STOPPED，STOP_VERIFY 不算终态 |
| 两个旧虚拟轨迹控制器 | SO101 分支不启动它们；原 SO101 节点独占现有六关节 Action |

状态确认保留唯一发布者、DDS 源时间戳、阶段顺序、旧缓存终态排除、重复请求拒绝以及停止未确认锁定。当前机械臂状态没有运行ID，因此运行中只允许本适配器触发，不能并行手动 start/check 或运行旧开门节点。

## 失败、超时和取消

- 规划 FAILED/BLOCKED：不发送 start，任务失败。
- 规划超时或规划期间取消：调用原 stop，等待远端终态，不执行动作。
- 执行 FAILED/STOPPED、状态异常、接口消失、发布者重启或执行超时：失败并按需请求取消。不会自动重试 start、跳阶段或把迟到成功覆盖成成功。
- STOP 服务应答、STOPPING、STOP_VERIFY 都不释放尚未确认的执行。缺少终态会保持请求挂起并锁定，阻止下一轮机械臂动作。
- 联合开门期间底盘持续输出零速度。底盘暂时超出停稳速度、缺少新鲜反馈或 DWA 短暂丢失可用扫描时撤回动作许可。机械臂取消当前轨迹后保持关节位置，状态依次为 `PAUSING`、`PAUSED`、`RESUMING`。底盘和关节各确认连续 3 帧新的稳定反馈后，从实测关节位置重新规划当前阶段。已确认保持的时间不计入执行超时。
- 底盘偏离本轮开门起点、控制器故障、停止无法确认或操作员取消时禁止自动续做。自动恢复用于当前 `pull_mode:=hold`；手动 `/arm/open_door` 保留原有行为。轮式里程计只能判断平面移动和转动。
- 原参数数值保留：RPC 5秒、桥260秒、停止8秒、task280秒。桥260秒现在是含规划与执行的整轮预算；新增规划等待上限120秒，受整轮剩余预算约束。参数只影响通信编排，不改机械臂轨迹时间。

## 编译

在小车自己的干净终端执行，保持两个工作空间的运行环境独立：

```bash
cd /home/xinxinzi/cars_ws/car_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --packages-select arm_control task --executor sequential
source install/setup.bash
```

SO101 继续使用它自己的独立构建和 `tools/moveit_door_real_env.sh`。不混合两套 install，不重编译/改写真实驱动，不自动启动硬件。

已有上述小车构建目录时，可以用以下两条命令更新安装。SO101 当前的实机安装是源码符号链接，改动生效需重启开门执行节点及小车联合导航。

```bash
cmake --build build/task --target install --parallel 2
cmake --build build/arm_control --target install --parallel 2
```

## 现场启动

1. 按原方式启动并确认唯一底盘、雷达和 SO101 follower；不重复启动驱动。各终端保持相同 ROS_DOMAIN_ID、ROS_LOCALHOST_ONLY 和 ROS 发现设置；当前实机使用 domain0、墙钟。
2. 在 SO101 工作空间启动现有 MoveIt 任务节点，复用已保存且验证过的抓取目标。操作者决定 `enable_execution`，适配器不会自行改为 true。
3. 可先在小车终端只启动通信适配器进行无运动规划检查：

```bash
cd /home/xinxinzi/cars_ws/car_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
ros2 launch arm_control so101_door.launch.py
```

另一个相同小车环境终端：

```bash
ros2 service call /so101_open_door_server/check std_srvs/srv/Trigger '{}'
```

现在这个 check 会等待真正 PLANNED，允许机械臂 `enable_execution=false`，且不调用 start。没有准备好的目标、参数不符或规划失败均返回失败。不要调用 `/arm/open_door` 做无运动检查，它是任务执行接口。

4. 检查结束后退出单独适配器，保留唯一硬件驱动和 MoveIt 任务节点。停止旧导航/task 后启动联合入口，避免重复启动导航或服务：

```bash
ros2 launch arm_control virtual_arm_navigation.launch.py \
  arm_backend:=so101 arm_task:=open_door controller_type:=dwa start_sim:=false
```

启动本身等待新任务目标。操作者已确认目标与现场条件、并在机械臂端明确启用执行后，发送任务：

```bash
ros2 run task goal_selector --ros-args -p target:=A
ros2 topic echo /task/open_door/status
ros2 topic echo /so101_open_door_server/status
```

这会自主导航并在停稳后自动触发机械臂，不能再并行手动调用机械臂 start。整轮任务取消接口（导航中、操作中均可用）：

```bash
ros2 service call /task/nav_grasp/cancel std_srvs/srv/Trigger '{}'
```

success只代表取消请求被接受；task保持零速，收到取消之后的新鲜静止里程计并等机械臂终态后才回WAIT_GOAL，上一轮结果仍为FAILED。不能替代硬件急停。`/arm/cancel_open_door`仍保留为仅取消机械臂的接口。

原 Mock 测试必须显式选择，例如：

```bash
ros2 launch arm_control virtual_arm_navigation.launch.py arm_backend:=mock arm_task:=align
```

不要将小车的 `bringup gazebo_moveit.launch.py` 或 `arm_moveit_config` 用于驱动 SO101；它们仍描述旧虚拟机械臂。

## TF、模型与尚未完成的现场验证

本接口仅编排“车停稳后，原机械臂执行本体目标”。task 使用 map→odom→base_footprint；机械臂使用它自己关节反馈计算的本体 FK，不用小车 TF 生成抓取轨迹。本次没有猜测车臂安装外参或改 URDF。

小车旧模型、旧机械臂 joint_state_publisher 显示并不是 SO101 的真实反馈。联合显示前应隔离 SO101 的 TF frame（已有 follower 的 `frame_prefix` 可配置），并用实测安装关系连接两棵 TF 树；不能直接把双方同名 base_link 当作同一安装原点。TF 前缀、安装外参、RViz整机显示以及车臂整机碰撞包络尚未现场验证。现有SO101碰撞检查仍保留，但尚不包含真实车体/环境完整几何。

原导航0.15m任务到点容差不代表门把手抓取精度；本次没有修改该参数，没有自动感知门把手、地图目标到抓取目标转换或车臂同步移动控制。旧碰撞半径也不能自动证明安装SO101后的整机净空。实车还需确认定位误差、目标在不同停车姿态下的可达性、原有跟踪偏差及停止效果。

## 可复现测试

仅使用独立ROS域、假硬件，不发送真实动作。日志放在仓库 `review/moveit_linkage/`。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONDONTWRITEBYTECODE=1 ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR="$PWD/review/moveit_linkage/ros_logs"
export PYTHONPATH="$PWD/src/arm_control:$PWD/src/task:$PYTHONPATH"
python3 -B -m pytest -q -p no:cacheprovider \
  src/arm_control/test/test_so101_door.py \
  src/task/test/test_nav_grasp.py src/task/test/test_final_yaw.py
```

直接调用已构建的真实MoveIt规划器/原控制节点、真实task和新适配器、原假Action控制器：

```bash
env SO101_MOVEIT_INTEGRATION=1 ROS_DOMAIN_ID=231 ROS_LOCALHOST_ONLY=1 \
ROS_LOG_DIR="$PWD/review/moveit_linkage/real_moveit_ros" \
bash /home/xinxinzi/armstudy/so101_workespace/tools/moveit_door_real_env.sh \
bash -c 'export PYTHONPATH="/home/xinxinzi/cars_ws/car_ws/src/arm_control:/home/xinxinzi/cars_ws/car_ws/src/task:$PYTHONPATH"; python3 -B -m pytest -q -s -p no:cacheprovider /home/xinxinzi/cars_ws/car_ws/src/arm_control/test/test_moveit_pipeline.py'
```

第二项测试只允许domain231、localhost及固定 `so101_real_target_test` 假控制器命名空间；真实串口和 `/follower` 不参与。它复用SO101现有测试子类的固定假命名空间断言，产品身份检查没有旁路。默认常规测试不启用这一项，标记skip；显式启用后才运行。

暂停恢复变更通过小车侧 92 项回归、SO101 64 项单测和 7 项 MoveIt 假控制器集成测试。新增集成场景验证了底盘或机械臂反馈未停稳时保持、两者稳定后用实测关节位置继续 `REACH`，以及底盘偏移后取消续做。

本次实测：arm_control/task编译通过；适配器及task/final_yaw回归81项通过；真实MoveIt/原控制节点/任务/假硬件联动5项通过（成功、规划失败、执行到位失败、底盘移动取消、整轮任务取消）。导航路径、TF/odom和GOAL_REACHED由测试输入提供，未进行Gazebo整机导航或实车抓门测试，不能把假控制器执行时间当成实机耗时。首次集成测试曾因测试使用了任务类不支持的构造参数而失败，已修正测试注入方式并重跑通过；没有为测试修改任务状态机。

最终colcon相关6组CTest通过（arm_control的适配器、保留Mock服务和可选集成注册；task的导航抓取和最终朝向）。可选MoveIt集成常规CTest中跳过5项，已使用显式启用命令单独验证5项通过。没有宣称执行全部仓库测试或实车验收。

```bash
colcon build --packages-select arm_control task --executor sequential --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select arm_control task --executor sequential --return-code-on-test-failure \
  --ctest-args -R 'test_(so101_door|moveit_pipeline|nav_grasp|final_yaw|open_door_server|grasp_server)$' --output-on-failure
```


## 本次变更文件

- `src/arm_control/arm_control/so101_door.py`：替换旧节点/旧阶段协议，规划握手、终态、取消、配置实际路径校验。
- `src/arm_control/config/so101_open_door_server.yaml`：新节点及规划看门狗配置。
- `src/arm_control/launch/virtual_arm_navigation.launch.py`、`src/task/launch/nav_open_door.launch.py`：默认SO101 MoveIt，旧固定角度服务器/Mock控制器仅显式Mock分支启用。
- `src/task/task_runtime/nav_grasp.py`、`src/task/config/nav_grasp.yaml`：新增整轮取消接口与新静止里程计确认，复用原停车/机械臂取消，不改变导航算法与已有数值阈值。
- `src/task/config/nav_open_door_so101.yaml`：澄清原超时预算注释，数值不变。
- `src/arm_control/CMakeLists.txt`、`src/arm_control/package.xml`：可选集成测试注册和包描述更新；标准ROS接口依赖已有，无需添加MoveIt编译依赖。
- `src/arm_control/test/test_so101_door.py`、`src/arm_control/test/test_moveit_pipeline.py`、`src/task/test/test_nav_grasp.py`：协议、取消、默认入口及真实MoveIt/假硬件测试。
- 两个包README及本文档：更新默认后端、启动、取消、验证范围。

最终测试XML汇总：相关6组CTest内89项通过、5项可选测试按默认策略跳过；这5项已在domain231显式启用后单独全部通过。记录位于 `review/moveit_linkage/ctest.log`、`real_moveit_pipeline.log` 和 `verification.json`。原导航/规划/底盘控制/安全门/URDF目录没有本次修改，SO101工作空间没有本次写入。用户既有 `01_build.sh` 和已暂存修改保留，未提交或重置它们。
