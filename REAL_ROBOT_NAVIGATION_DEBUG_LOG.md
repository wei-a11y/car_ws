# ROS 2 Humble 两轮差速实车导航调试日志

整理日期：2026-10-30（Asia/Shanghai）。

## 1. 范围与证据规则

本文记录从导航延迟、实车画龙、角速度跳变、里程计时间异常、定位更新不连续、停车倒溜，到后续速度过慢、走停顿挫和编译失败的排查过程。按本次要求，不讨论实时避障功能，不提出新的实时避障方案。

本次工作仅创建本文，不修改代码、配置、launch、底盘固件或已有文档，不启动机器人，不重新编译或执行测试。下文的“已实施”指已有源码或配置能证明修改存在；不等于已经烧录、实际运行或通过实车验收。

证据优先级：当前实现及实际参数加载顺序 → Git 差异和历史提交 → 保存的日志/测试结果 → 用户历史反馈 → 旧说明文档。旧文档与源码不一致时，以源码为准；未提交差异不能精确证明修改日期、作者或中间试验顺序。

全文使用六类标签：

| 标签 | 含义 |
| --- | --- |
| 【已确认问题】 | 有源码缺陷、保存的测量或明确用户反馈；同时注明是“现象确认”还是“根因确认” |
| 【高概率问题】 | 有机制和关联证据，但缺少同一时段的完整链路数据 |
| 【曾经怀疑但未证实】 | 曾被讨论，现有证据不能确认 |
| 【已经实施的修改】 | 当前代码、配置或 Git 差异可以直接证明 |
| 【提出过但尚未实施的修改】 | 仅为建议，或当前证据不足，注明待确认 |
| 【需要实车验证】 | 必须依赖烧录记录、现场测量或重复试验才能下结论 |

### 1.1 实际工程与版本

- 上位机 Git 根目录：`/home/xinxinzi/cars_ws/car_ws`；核查分支 `open_door`，HEAD 为 `637e3c1`。
- 底盘工程：`/home/xinxinzi/two/2_wheel_robot/motion_control_serial`，处于另一个 Git 仓库中。实际固件入口为 `src/main.cpp`；根目录另有 `main.cpp`，不能混用。
- 用户给出的 `compile_commands.json` 是生成的编译数据库，不是需要直接修改的控制程序。
- 两个工程均存在未提交修改。上位机部分文件同时有暂存与未暂存差异，因此只看 `git diff` 会漏掉已经暂存的稳定性修改；需同时看 `git diff --cached` 或 `git diff HEAD`。
- 用户确认硬件驱动为 **L298N**。底盘旧提交标题曾写 TB6612，不能用旧标题覆盖用户对现有硬件的确认；实际接线仍需现场核对。

### 1.2 可追溯历史

| 时间/依据 | 可确认的事实 | 不能据此推断的内容 |
| --- | --- | --- |
| `1982758`，2026-10-13 | 提交标题为“添加dwa及优化” | 不证明当前实车调参已完成 |
| `80146ea`，2026-10-14 | 增加 DWA/LQR 路径跟踪记录和评价说明 | 不证明有完整实车验收结果 |
| `ea04191`，2026-10-22 | 导航 launch 向实车迁移，增加 `odom2tf.cpp` 等 | 不证明当时所有运行时参数正确 |
| `637e3c1`，2026-10-22 | 修改 DWA、Gate、AMCL、URDF 等以适配实车 | 这是当前 HEAD 基线，不是当前工作树全部修改 |
| 两份 `path_tracking_20261028_*.csv` | 保存了 Odom 轨迹、速度和回调时间 | 没有同步保存本轮 raw/final 指令，不能完整还原因果 |
| 当前暂存/未暂存差异 | 动态窗口、稳定性参数、Gate 平滑、诊断脚本等已经存在 | 无法补造每一次中间参数试验的数值和日期 |
| 2026-10-29 编译日志 | `task` 曾因 A* 库缺少 PIC 链接失败，后续全工作区编译通过 | 编译通过不等于实车异常消失 |

后文按对话中的问题演进组织阶段；除有日志或提交支持的日期外，不给未提交修改虚构时间点。

## 2. 实际控制与反馈链路

本文关注的链路为：

```text
目标 /goal_pose → 自定义 A* → /plan
                          ↓
                 DWA 或 LQR（启动时二选一）
                          ↓ /cmd_vel_raw
                       Safety Gate
                          ↓ /cmd_vel
             Micro-ROS Agent / 115200 串口
                          ↓
        ESP32 差速解算 → 左右轮 PID → L298N → 电机
                          ↑
                     编码器反馈
                          ↓ /odom
      odom2tf：odom → base_footprint；控制器读取实际速度
                          ↓
           AMCL 与 TF 提供 map 下机器人位姿
```

核查依据：[navigation.launch.py](src/bringup/launch/navigation.launch.py)、[odom2tf.cpp](src/bringup/src/odom2tf.cpp)、[DWA 节点](src/controller/src/dwa_tracker_node.cpp)、[Safety Gate 节点](src/controller/src/safety_gate_node.cpp)，以及底盘 `src/main.cpp`。

- 当前主导航入口默认 `controller_type:=dwa`；DWA 与 LQR 使用互斥条件。不能把 LQR 的行为直接归因于正在运行的 DWA。
- DWA 由 TF 获取位姿，由 `/odom.twist.twist` 获取实际速度。`/amcl_pose` 并不是 DWA 每周期直接读取的位姿输入。
- `odom2tf` 使用 Odom 原始时间戳广播 TF，没有把时间戳改成上位机接收时刻；坏的 Odom 时间戳会继续影响 TF。
- 该转发节点硬编码 `odom`、`base_footprint`，不是任意 frame 的自动适配器。
- 当前主导航 launch 明确覆盖各导航节点 `use_sim_time=False`。若单独运行其他 launch，必须重新核对：例如独立 `dwa_tracker.launch.py` 的 `use_sim_time` 默认仍为 `true`。
- `start_sim` 在当前主导航入口中不负责启动 Gazebo；不要按旧说明推断这个开关的作用。

## 3. 第一阶段：先确认“延迟”究竟量到了什么

### 3.1 最初的异常现象

用户历史反馈包括：直行走 S 型或原地打转；`/cmd_vel_raw.angular.z` 在约 ±0.5 rad/s 间切换；Odom 估算年龄最低约 -25 ms；期望发布 20 Hz、实测约 15.6 Hz；AMCL 曾出现约 948 ms 接收空档，并提到约 133 ms 延迟；零目标时实际速度出现负值。

【已确认问题：用户报告的现象】这些是排查起点。除下表中可用 CSV 复算的部分外，本次未找到对应的原始诊断 CSV 或完整 rosbag，不能把所有数值写成已独立复测。

### 3.2 保存数据可以支持的结论

本次只读解析现有 CSV，按相邻 `elapsed_s` 差值计算回调间隔：

| 文件 | 样本数 | 首末样本间隔 | 平均接收间隔 | 接收频率 | 最大接收间隔 |
| --- | ---: | ---: | ---: | ---: | ---: |
| [102312.csv](logs/path_tracking_20261028_102312.csv) | 1342 | 86.119 s | 64.220 ms | 15.571 Hz | 68.808 ms |
| [102637.csv](logs/path_tracking_20261028_102637.csv) | 675 | 43.257 s | 64.179 ms | 15.581 Hz | 67.435 ms |

两份记录的线速度范围分别约为 `[-0.010437, 0.101355] m/s`、`[-0.011946, 0.203338] m/s`；角速度范围分别约为 `[-0.275752, 0.281141] rad/s`、`[-0.239823, 0.340423] rad/s`。

【已确认问题】这两段记录支持“Odom 接收约 15.6 Hz”，也确实存在小幅负线速度样本。

【曾经怀疑但未证实】负速度样本不能单独证明“零指令触发倒溜”，因为文件没有同一时刻的 `/cmd_vel`。它们也不能验证 raw 角速度 ±0.5 跳变，因为记录的是 Odom 速度。

两份 CSV 的 `nearest_path_error_m` **全部为空**，不能计算有效路径误差 RMSE，也不能用轨迹图宣称跟踪误差改善。应核查当时是否收到 `/plan`、路径到记录坐标系的 TF 是否成功、记录器是否在发目标前启动。

### 3.3 已增加的诊断手段及局限

【已经实施的修改】新增 [record_robot_diagnostics.py](src/bringup/scripts/record_robot_diagnostics.py)，记录 Odom、raw/final 速度、scan、AMCL、plan 和 TF 接收事件，生成年龄、间隔及速度图；新增 [record_path_tracking.py](src/bringup/scripts/record_path_tracking.py) 记录轨迹及可用时的路径距离。

解释数据时必须区分：

1. **接收间隔**：相邻回调的时间差，混合发布节奏、传输、排队、订阅端调度，不等于单条消息传输耗时。
2. **估算消息年龄**：回调时上位机 ROS 时间减 Header 时间戳，只有在时钟域一致且同步误差可控时才有明确意义。
3. **执行响应延迟**：速度指令变化到编码器响应的时间，需要对齐指令与反馈才能估计。
4. **定位更新间隔**：AMCL 位姿更新的节奏，不等于电机闭环控制周期。

当前诊断脚本在回调内读取时间，符合即时测量目的；但其 `elapsed()` 和间隔统计使用 ROS 时钟，**没有改成单调时钟**。系统时钟跳变也会影响其间隔图。`/tf` 当前只记录接收事件和 frame 列表，没有计算每条 TF 的年龄。两种 `Twist` 指令都没有 Header，脚本明确不提供它们的端到端传输年龄。

【提出过但尚未实施的修改】若要进一步严格测量，应补充单调时钟间隔、按 TF 子坐标系统计、指令与采样序号关联等能力；本文只记录建议，不修改脚本。

## 4. 第二阶段：从“画龙”追到 DWA 指令生成机制

### 4.1 原始实现的确定缺口

【已确认问题：源码机制】`HEAD` 中的 `DwaTracker::compute()` 在整段线速度范围和 `[-max_angular, max_angular]` 上采样，未围绕实际速度建立加速度可达窗口。出现朝向变化或评分切换时，相邻周期可以选择方向相反的较大角速度。

【高概率问题】这种指令不连续，叠加低频反馈与底盘响应滞后，是画龙的重要候选原因。没有完整的同场景前后 rosbag，不能断言它解释全部摇摆。

用户补充“使用 Nav2 时可以正常导航”，使排查重点转向自研指令序列、时序处理和参数。它说明底盘在某些指令条件下能工作，但不能排除底盘 PWM、PID 或通信方面的独立缺陷。

### 4.2 已实施的控制修改

证据：[dwa_tracker.cpp](src/controller/src/dwa_tracker.cpp)、[头文件](src/controller/include/controller/dwa_tracker.hpp)、[dwa_tracker_node.cpp](src/controller/src/dwa_tracker_node.cpp) 及对应暂存差异。

【已经实施的修改】

- 订阅实际 Odom 速度，核对父/子 frame、数值有限性、时间戳年龄和单调时钟接收超时。
- 正常指令变化围绕上一条 raw 指令，按实际控制间隔和加速度上限限制。
- 根据实际速度建立可达窗口，并计入反馈样本年龄及执行器响应预算。
- 候选集合包含窗口内的零值、实际速度和上一条指令；评分完全相同时优先接近上一指令，减少采样顺序导致的偏向。
- 预测轨迹从实际速度出发，按加速度逐步接近候选速度，避免假定电机瞬间达到指令。
- 增加归一化指令变化惩罚 `smooth_weight`，路径误差使用平均值而非随预测步数累加。
- 一个控制周期内固定目标航向参考，避免预测终点超过前视点后，朝向目标的向量翻转。
- 前视点从邻近路径线段投影位置沿弧长插值，避免稀疏路径中仅按顶点距离选中机器人身后的点。
- 大角度对齐使用 0.60/0.35 rad 进入/退出滞回，先按可达速度减速，减少模式来回切换。
- 输出明确的停车原因及恢复日志，便于与 Gate 状态对应。

正常状态下，当前 50 ms 周期和配置给出单步 raw 变化预算：线速度约 `0.20 × 0.05 = 0.010 m/s`，角速度约 `0.60 × 0.05 = 0.030 rad/s`。故障停车可以立即归零，不受这两个正常变化预算约束；不能把紧急停车的突变当成限加速度失效。

【需要实车验证】检查直线和转弯时 raw 指令是否连续、角速度换向是否降低、实际速度能否跟上、是否仍有低速死区。不能仅凭动态窗口代码存在就认定画龙已消失。

## 5. 第三阶段：调整后速度慢、走一段停一下

### 5.1 速度问题与参数可追溯性

【已确认问题：用户反馈】用户指出速度被调得过低，并报告“走一段路停一下”“走起来一顿一顿的”。

Git 可确认的数值是：当前 HEAD 的 DWA 上限为 `0.10 m/s、0.30 rad/s`，工作树为 `0.20 m/s、0.50 rad/s`。历史 YAML 中还曾有“提高到 0.50”的注释与实际 `0.10` 数值不一致，不能把注释当生效参数。中间每一次降速/恢复的具体值没有独立提交记录，本文不补写。

【已经实施的修改】当前上限恢复到 0.20/0.50，同时保留加速度约束。提高速度上限不代表应取消控制平滑或故障停止。

### 5.2 `RAW_ZERO` 提供了什么证据

用户提供的实际日志片段：

```text
[safety_gate]: Safety Gate: CLEAR
[safety_gate]: Safety Gate: RAW_ZERO
[safety_gate]: Safety Gate: CLEAR
[safety_gate]: Safety Gate: RAW_ZERO
```

【已确认问题】按 `SafetyGateNode::on_raw()` 和周期回调的实现，`RAW_ZERO` 表示收到的上游 raw 指令线速度和角速度均为零。它不表示 Gate 检测到障碍，`CLEAR` 也只表示 Gate 当时允许转发。

【高概率问题】停走首先应沿上游查零指令来源。控制器使用旧速度反馈，却把上一指令窗口和反馈窗口都按“同一瞬间的一个小周期”严格求交，会在正常电机滞后时形成空窗口，再反复停车、从零起步。

【曾经怀疑但未证实】当时是否确实触发了 `EMPTY_WINDOW`，没有同一时段 DWA 原因日志佐证；仅凭 Gate 的 `RAW_ZERO` 不能把零指令唯一归因于窗口。里程计/TF 看门狗、模式切换、到点或其他上游条件也需核对。

### 5.3 已实施的断续输出修正

当前 `compute()` 的窗口逻辑可直接核查：

```text
指令窗口：previous ± acceleration × dt
反馈窗口：measured ± acceleration × (dt + feedback_age + velocity_response_time)
先取交集；交集为空时，选择在指令变化限制内向实测速度靠近的恢复值。
```

【已经实施的修改】当前 `velocity_response_time=0.15 s`，空交集不再单独作为立即输出零的理由。该时间是响应预算，**不是**把 Odom 超时无限延长；恢复候选仍受有效输入、速度边界和原有轨迹合法性检查约束。

【需要实车验证】在实际约 10 Hz 的新固件反馈和真实电机滞后下，记录至少连续起步、匀速、转弯、停车过程，核对正常巡航是否还出现非预期零指令。若仍有顿挫，应先定位最早发零的层级，不能只继续加大速度或超时。

## 6. 第四阶段：Safety Gate 平滑与上层的关系

【曾经怀疑但未证实】“Gate 平滑与 DWA 冲突”是对双层平滑滞后的怀疑。此前的角速度暴跳发生于 `/cmd_vel_raw` 时，Gate 并不是该暴跳的生成者；但 Gate 的限速/变化率限制会影响底盘实际收到的命令，需要与 raw 同步观察。

【已经实施的修改】[safety_gate_node.cpp](src/controller/src/safety_gate_node.cpp) 与 [safety_gate.yaml](src/controller/config/safety_gate.yaml) 表明：

- 平滑变化率成为参数：线加速度 0.50 m/s²，角加速度 1.0 rad/s²，高于当前 DWA 的 0.20/0.60。
- 采用单调时钟计算已过去时间，并把用于平滑的 dt 限制到发布周期内。
- 启动及任何停止后，上一条输出重置为零，从零恢复。
- raw 零指令及安全故障立即停止，不为平滑而延长运动。
- 激光停止/释放、原始指令超时、时钟和 TF 检查仍保留。

【需要实车验证】若 raw 平顺但 final 明显滞后，核查 Gate 状态和参数；若两者均平顺而轮速震荡，转向底盘 PID、驱动和编码器检查。不能通过忽略 raw 零值来掩盖 DWA 的间歇停车。

## 7. 第五阶段：115200 串口、Odom 频率和时间戳

### 7.1 为什么 50 ms 定时器不等于 20 Hz 实际到达

【已确认问题：带宽预算】115200、8N1 理想单向字节上限是 `115200 / 10 = 11520 B/s`。本机 Humble 的消息定义中：

- Pose 的位置和四元数共 7 个 float64：56 B。
- Twist 共 6 个 float64：48 B。
- 两组协方差各 `float64[36]`：合计 576 B。
- 以上已达 **680 B/条**，尚未算 Header、字符串、CDR 对齐和 XRCE/串口封装。

仅这些固定数值字段以 20 Hz 发送就需 `13600 B/s`，超过上述理想上限。因此设置 50 ms 回调不能让标准完整 Odom 在该链路持续实现 20 Hz。

【高概率问题】这是约 64 ms 接收周期的重要解释；但具体 64 ms 中各项串行化、执行器调度和接收开销占比没有抓包测量，不能宣称已完全定位所有排队时延。

【已经实施的修改】底盘 `MotionConfig.h` 的 `ODOM_PERIOD_MS=100`，`src/main.cpp` 使用它初始化发布定时器；即 Odom 目标改为 **10 Hz**。速度环仍为 `CONTROL_PERIOD_MS=20`，约 50 Hz。降低发布频率不等于把电机控制也降为 10 Hz。

【提出过但尚未实施的修改】压缩传输、发布精简自定义消息并在上位机重建标准 Odom，仅属于可选架构建议，当前并未实施。波特率保持 115200，未按“提高波特率”处理。

标准消息协方差数组长度固定，填零不会缩短序列化载荷；直接缩小矩阵会改变消息类型。当前添加了示例协方差对角值，但不是实测噪声标定结果。

### 7.2 负年龄不是“负传输时间”

【已确认问题：用户反馈】曾观察到 Odom 估算年龄约 -25 ms。

【高概率问题】固件与上位机时钟偏差、同步往返不对称、时间戳语义及上位机时钟调整，均可造成估算年龄为负。当前记录不足以把 -25 ms 全部归因于某一个因素。串口阻塞本身通常增加年龄，不能单独解释负值。

【已经实施的修改】底盘当前实现：

1. 用 64 位 `esp_timer_get_time()` 标记控制采样周期的单调时刻。
2. ROS 任务与 Agent 同步，建立单调时钟到 epoch 的映射。
3. 同步尝试三次，选择成功且 RTT 不超过 50 ms 的最短往返样本。
4. 发布快照按 `sample_us × 1000 + epoch_offset_ns` 生成 stamp，不再用发布回调时刻冒充测量时刻。
5. 同步之后如映射时间倒退，丢弃不递增样本，不伪造递增时间戳。
6. 停稳 300 ms 后允许按 10 s 间隔重新同步；同步有效期最长 60 s。同步失败或过期禁止运动，重同步后等待新指令。
7. 命令、时钟映射及 Odom 快照通过临界区交换，控制任务独占 PID、运动学和驱动。

这里的采样时刻是控制周期读取编码器前取得的时刻，不是对每个编码器脉冲单独打时间戳。同步方案能控制误差，不能保证绝对准确或任何时候都没有微小负年龄。

上位机当前未来容差为 20 ms；若仍出现 -25 ms，DWA 会判为 `ODOM_STAMP_INVALID`。这是异常被显式检出，不代表负年龄已经修好。

【需要实车验证】确认新固件是否真的烧录、10 Hz 是否稳定、年龄 p95/p99 与最小值、同步 RTT、同步后时间是否连续，以及 AMCL/TF 是否恢复稳定。

**特别记录当前边界：**若持续运动超过 60 s 且期间未停稳重同步，固件会先停止，再同步。这是源码中已经存在的行为；以后遇到接近一分钟一次的停车应检查它，但目前没有证据证明它造成了此前的顿挫。

【提出过但尚未实施的修改】运动中无停顿的安全时钟重同步、完整 Agent 断线重连和实体重建，当前没有实现。固定从 stamp 减去 25 ms，或把 Odom/TF stamp 改成上位机接收时间，不作为本项目已采用的修复方案。

## 8. 第六阶段：AMCL“卡顿/假死”与 TF 检查

【已确认问题：用户反馈】曾报告 `/amcl_pose` 约 948 ms 接收空档，并提到约 133 ms 延迟。当前保留的两份轨迹 CSV 不能独立复核这些值，也没有同一时段 AMCL 日志证明进程死锁或定位完全失效。

【曾经怀疑但未证实】“AMCL 假死”“AMCL 算力不足”“133 ms 是不可改变的固定延迟”均不能作为已确认根因。

核查应按顺序区分：

1. `/scan` 是否仍持续到达，时间戳及扫描 frame 是否有效。
2. 对应扫描时刻能否获得 `odom → base_footprint → laser` 变换，有无外推或 message filter 丢帧。
3. AMCL 是否 active、是否设置了有效初始位姿、是否达到运动更新门槛。
4. `map → odom` 是否继续更新、是否发生定位跳变；控制器取得的组合 TF 是否新鲜。
5. 最后再量化 CPU、队列、粒子数及模型计算开销。

当前 AMCL 配置：`update_min_d=0.025 m`、`update_min_a=0.02 rad`、`min_particles=500`、`max_particles=2000`、`max_beams=60`。低速或静止时 `/amcl_pose` 不是必须按雷达频率发布，不能仅凭其接收空档判定死锁。

【已经实施的修改】`git diff HEAD -- src/urdf/config/amcl.yaml` 明确显示 `transform_tolerance: 0.2 → 0.5`。这是当前工作树事实，不能沿用旧稳定性文档里笼统的“AMCL 配置没有修改”。该值不等于滤波器计算速度，增加它也不能证明降低了端到端定位延迟。

【已经实施的修改】URDF 的 `laser_joint` 平移从 `(-0.06, 0, 0.0475)` 改为 `(0.155, 0, 0.1855)`，相对父 link `base_link`；当前扫描 frame 配置使用 `laser`。修改存在，但实际雷达安装测量及修改归属无法从未提交差异完全确认。

【需要实车验证】定位更新空档期间的 scan、Odom、TF 和 AMCL 日志必须同步记录。DWA 位姿超时为 0.25 s；放宽 AMCL 容差不替代控制器的新鲜度校验。不能把 map 坐标跳变直接等同于编码器运动抖动。

## 9. 第七阶段：停车倒溜、PID 与驱动层

底盘证据文件位于独立工程：`src/main.cpp`、`include/MotionConfig.h`、`lib/PidControlleer/Pidcontroller.cpp`、`lib/PwmMotor/Esp32McpwmMotor.cpp`、`lib/Kinematics/Kinematics.cpp`。本次均只读。

### 9.1 从源码确认的底盘问题

【已确认问题：源码缺陷】

- 原右轮 PID 限幅后又乘 1.12，倒车时乘 1.3。驱动把 `abs(pwm) × 255 / 100` 缩窄为 `uint8_t`，112% 对应 285，可能回绕成 29；这是可确定的数值错误。是否在当时实车日志中触发，缺少 PWM 数据。
- 原零目标仍进入普通 PID，可能在尚有正向实际速度时产生反向驱动力；残留积分、比例制动和误差微分冲击都需要区分，不能把倒溜唯一归为“积分饱和”。
- 原 `reset()` 会把 PID 增益和输出边界也清零，不能直接拿它做频繁停车后的状态重置。
- 原实现存在控制状态跨任务访问、缺少接收超时停车的缺口；编码器首样本/零 dt 和积分方法也有可修正边界。

### 9.2 已实施修改

【已经实施的修改】

| 修改 | 作用与实际边界 |
| --- | --- |
| 取消 PID 后右轮 1.12/1.3 乘法，驱动入口先限幅到 ±100% | 消除占空比缩窄回绕；没有借机重标定左右电机 |
| 零轮速目标直接 `stop_wheel()` | 清 PID 状态并走停车路径，不继续用速度 PID 追零 |
| `reset()` 保留增益和输出边界 | 支持停车后正常恢复控制 |
| 条件积分抗饱和 | 误差继续推动输出饱和时冻结积分；不是简单禁止全部积分 |
| PID 按实际 dt/20 ms 归一化 | 保留原增益的基准周期语义；微分改为测量值微分 |
| 正反转目标切换清积分状态 | 减少旧方向积分带入新目标 |
| L298N 明确区分刹车与滑行 | `brakeMotor()` 为 IN1=IN2=LOW、EN=HIGH；`stopMotor()` 为 EN=LOW |
| 控制任务独占执行状态，临界区传递快照 | 避免 ROS 任务与控制循环直接并发改写 PID/里程计 |
| 250 ms 命令接收看门狗，100 ms 控制超期保护 | 超时、无效命令和同步失效转入停止 |
| 编码器首样本建立基线，避免零 dt 除法 | 减少启动和计时边界异常 |
| 直接按编码器位移做差速圆弧积分 | 避免先更新航向再积分位置的偏差 |

当前保留的标定/增益：轮距 280 mm、每 tick 0.00503 mm，左 Kp=0.09、右 Kp=0.08、Ki=0.06、Kd=0.01；积分和限幅为 500。这些值是代码现状，不是此次实测重新标定结果。URDF/仿真中的轮距等参数不能直接替代实际固件的标定值。

用户确认 L298N 后，代码已采用相应制动模式；旧 `stby_pin`/GPIO13 保留为辅助使能，不能据变量名推断芯片有 STBY。ENA/ENB、跳帽和实际接线仍需核查。

【需要实车验证】观察零目标后的 PWM、左右轮编码器、Odom 和实际运动，区分主动反转、惯性滑行、测量噪声与坡面倒溜。动态制动不等于机械驻车，不能据“刹车代码存在”保证坡道保持。固件允许有符号轮速以支持转向，不能粗暴地禁止一切负轮速来掩盖倒溜。

当前仅能确认底盘源码、差异、测试脚本与已有 `firmware.bin` 产物存在；历史说明记录了编译/本机测试，**未找到本轮烧录回执及联合实车验收记录**。本文不把文件存在当作新固件已经运行。

## 10. 其他已存在的相关修改与编译问题

### 10.1 LQR 的独立修改

【已经实施的修改】暂存差异中的 [lqr_tracker.cpp](src/controller/src/lqr_tracker.cpp) 增加对齐角速度反馈阻尼（0.15 系数），在跟踪方向中加入前视航向混合（0.50，前视偏角限幅 0.50 rad）；baseline 为 LQR 增加 `base_frame: base_footprint`。

这些修改存在，但当前主入口默认 DWA。不能将 LQR 的修改描述成 DWA 画龙已经解决的证据；其确切修改日期、作者及实车效果需另行追溯。LQR 的分段停止/对齐也可能表现为拐角停顿，应结合控制器状态识别。

### 10.2 参数覆盖造成的误读

【已确认问题：配置差异】`planning_grid.yaml` 的半径从 0.0001 m 改为 0.355 m，包内安全余量从 0 改为 0.02 m。但主导航随后加载 `navigation_baseline.yaml`，其 `planning_grid.safety_margin=0.25 m`，因此主入口预期生效值是 **0.25 m，不是 0.02 m**。

这里记录的是配置加载事实，不能据此声称某个余量已通过实车验证，也不能把包内 YAML 的单个值当完整运行配置。

### 10.3 全工作区编译失败及修复

【已确认问题】用户报告编译失败。保存日志 `log/build_2026-10-29_20-18-07/task/stderr.log` 和 `20-18-19/task/stderr.log` 均出现：

```text
libastar_core.a(astar.cpp.o): relocation R_X86_64_PC32 ...
can not be used when making a shared object; recompile with -fPIC
```

根因是 `task` 的 pybind11 扩展 `_planning_eval` 链接 A* 静态库，而 `astar_core` 未开启位置无关代码。此前只编译导航相关包漏检了这个依赖使用者。

【已经实施的修改】[src/plan/CMakeLists.txt](src/plan/CMakeLists.txt) 将 `astar_core` 加入 `POSITION_INDEPENDENT_CODE ON`。

【已验证的软件结果】`log/build_2026-10-29_20-19-20/events.log` 和 `20-20-50/events.log` 可查到 8 个包均返回 0；前一轮会话实际验证过安装后的 `_planning_eval` 导入、A* 调用及 `test_task_recovery_core`。该链接问题已有明确修复和验证，本文不重新编译。

当前 `01_build.sh` 顺序执行 build、source、launch，未见失败即退出判断。**【提出过但尚未实施的修改】**建议后续把启动与编译成功绑定，避免编译失败后仍启动旧安装产物；本次不修改脚本。

## 11. 当前稳定性参数与解释

以下为本次核查的源码/加载链预期值；在线实际值仍应使用 `ros2 param get` 核对，尤其注意安装目录是否已更新。

| 位置/参数 | 当前值 | 应如何理解 |
| --- | --- | --- |
| DWA `max_linear / max_angular` | 0.20 m/s / 0.50 rad/s | 指令上限，不等于最低巡航速度 |
| DWA `max_linear_accel / max_angular_accel` | 0.20 m/s² / 0.60 rad/s² | 正常变化预算，待实测底盘能力 |
| DWA `control_period / max_control_dt` | 0.05 s / 0.15 s | 目标周期与允许的控制间隔上界 |
| DWA `velocity_response_time` | 0.15 s | 反馈可达窗口的执行响应预算 |
| DWA `odom_timeout_sec / pose_timeout_sec` | 0.20 s / 0.25 s | 数据过期保护 |
| DWA `future_tolerance_sec` | 0.02 s | 不是时间同步精度承诺 |
| DWA `min_lookahead / max_lookahead` | 0.20 m / 0.35 m | 原 HEAD 为 0.08/0.20 m |
| DWA `lookahead_ratio` | 0.50 | 乘到终点的距离，不是乘速度 |
| DWA `heading_weight / path_weight / smooth_weight` | 0.6 / 4.0 / 0.8 | 路径代价定义也已变化，不能只比较权重大小 |
| DWA `sim_time / sim_dt` | 1.2 s / 0.05 s | 预测时域与基础积分步长 |
| DWA `min_linear` | 0.03 m/s | 兼容参数；当前动态窗口允许零，不是强制最低速度 |
| Gate `max_linear_accel / max_angular_accel` | 0.50 / 1.0 | 高于 DWA，最终平滑/约束 |
| Gate `publish_period / raw_timeout_sec` | 0.02 s / 0.20 s | 发布节奏与上游接收看门狗 |
| Gate `v_max / w_max` | 0.60 / 0.80 | 不代表 DWA 会达到这些值 |
| Gate `stop_distance / release_distance` | 0.20 m / 0.65 m | 雷达原点射线距离；稳定性修改未降低它们 |
| AMCL `transform_tolerance` | 0.5 s | 当前 diff 为 0.2→0.5，不能解释为固定定位延迟 |
| 主 launch `use_sim_time` | false | 覆盖 YAML 中可能存在的 true |
| 固件 UART / 控制周期 / Odom 周期 | 115200 / 20 ms / 100 ms | 三个不同层次的速率 |
| 固件命令超时 / 时钟最长有效期 | 250 ms / 60 s | 后者可能使长时间连续运动触发停机重同步 |

## 12. 到目前为止，哪些解决了，哪些没有证据

| 问题 | 当前状态 | 尚缺证据 |
| --- | --- | --- |
| DWA 全范围无加速度约束采样 | 【已经实施的修改】动态窗口、指令平滑代价和实际速度预测均存在 | 【需要实车验证】画龙及换向抖动是否消失 |
| 普通反馈滞后导致窗口不相交 | 【已经实施的修改】响应预算与限变化率恢复 | 【高概率问题】它是否为当时 RAW_ZERO 的具体来源仍需同步日志 |
| 速度过慢 | 【已经实施的修改】上限现为 0.20/0.50 | 【需要实车验证】匀速、起步、转弯响应是否满足要求 |
| Gate 停车后平滑状态 | 【已经实施的修改】停车清零、重新起步、raw 零立即停车 | 【需要实车验证】final 指令与轮速响应 |
| 115200 下标准 Odom 20 Hz 带宽不足 | 【已确认问题】预算不成立；【已经实施的修改】发布降为 10 Hz | 固件烧录与实际发布耗时/排队分布 |
| Odom 负年龄 | 【已经实施的修改】采样时间映射、重新同步与异常检测 | 仍不能写成“已完全消除” |
| AMCL 948 ms 空档 | 【已确认问题】用户报告；【曾经怀疑但未证实】进程假死 | 同期 scan/TF、定位状态及计算耗时 |
| PWM 缩窄回绕 | 【已经实施的修改】前置限幅及去掉额外倍率 | 旧故障是否实际触发及新驱动实测 |
| 停车倒溜 | 【已经实施的修改】零目标重置、抗饱和、L298N 刹车 | 反向驱动、滑行和坡面保持的现场区分 |
| 固件断线恢复 | 【提出过但尚未实施的修改】完整 Agent 重连 | 当前初始化失败仍需重启恢复 |
| task 链接失败 | 【已确认问题】缺少 PIC；修复后全工作区编译通过 | 本项软件问题已验证，不代表导航实车验收 |

现有测试结果文件能查到 DWA 核心 11 项、Gate 核心 10 项、Gate 节点 18 项、LQR 核心 19 项、LQR 节点 15 项，均无 failure/error。DWA 用例覆盖起步变化率、转向反转、反馈滞后恢复以及 10 Hz 采样保持/电机滞后模型下的连续巡航。它们是已有自动化结果，非实车测试；本文未重跑，也不将测试产物视作烧录凭证。

## 13. 以后遇到类似问题，按这个顺序排查

### 13.1 先保存一次可比较的现场

记录：代码 commit 与未提交 diff、实际固件版本/烧录时间、launch 命令、参数文件、初始位姿、目标、地面与负载。保持同一场景，先采数据，再一次只改变一组因素。

以下命令用于以后手工核查，本次文档任务没有执行它们：

```bash
cd /home/xinxinzi/cars_ws/car_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
git log -5 --oneline
git diff HEAD -- src/controller src/bringup src/urdf/config src/plan/config
ros2 node list
ros2 topic info /cmd_vel_raw -v
ros2 topic info /cmd_vel -v
ros2 topic info /odom -v
ros2 topic info /scan -v
ros2 param get /dwa_controller use_sim_time
ros2 param get /dwa_controller max_linear
ros2 param get /dwa_controller max_angular
ros2 param get /dwa_controller max_linear_accel
ros2 param get /dwa_controller max_angular_accel
ros2 param get /dwa_controller odom_timeout_sec
ros2 param get /planning_grid safety_margin
ros2 param get /amcl transform_tolerance
ros2 lifecycle get /amcl
```

预期：只有选中的自主控制器发布 raw，只有预期的最终命令链路控制底盘；没有另一套 Nav2、遥控或测试发布者争抢速度。参数检查必须针对实际节点名称，不能只读源文件。

```bash
ros2 bag record /cmd_vel_raw /cmd_vel /odom /scan /amcl_pose \
  /tf /tf_static /plan /goal_pose /controller/safety/status \
  /controller/safety/min_range /controller/dwa/status /controller/lqr/status
```

只选当前存在的状态话题也可以。应在发目标前启动记录，保存导航终端的 `DWA stopped:` 与恢复日志。`Twist` 的 bag 接收时间仍不是底盘发送时间戳，分析时不要把它当端到端延迟。

已有记录器可以这样使用，结束时 Ctrl+C 让其写出汇总：

```bash
python3 src/bringup/scripts/record_robot_diagnostics.py --ros-args -p use_sim_time:=false
python3 src/bringup/scripts/record_path_tracking.py --ros-args -p use_sim_time:=false
```

两条命令分终端运行。检查 CSV 是否真的收到 `/plan` 和有效误差，不能只看是否生成 PNG。

### 13.2 用 raw、final、实际速度找到故障层

| 同一时段现象 | 首先检查 | 下一步 |
| --- | --- | --- |
| raw 自身左右跳变，final 只是跟随 | DWA 参数、前视参考、实际速度窗口、TF 位姿 | 对齐模式与误差是否反复切换；确认不是另一发布者 |
| raw 反复归零且 Gate 显示 RAW_ZERO | DWA 具体停车原因 | 查 Odom/TF/时钟、控制周期、目标状态，而非直接改 Gate |
| raw 持续非零，final 为零 | Gate 状态、raw/scan 接收年龄、TF、限值 | 根据明确原因处理，保留保护 |
| raw/final 都平顺，轮速振荡 | PID、PWM、编码器、供电与驱动 | 先分轮验证符号和单位，再调速度环 |
| final 持续非零，底盘周期性停 | 命令接收看门狗、控制超期、同步有效期 | 核查 MCU 诊断计数；尤其注意约 60 s 的同步边界 |
| 编码器/Odom 连续，map 位姿跳 | AMCL 初始位姿、scan/TF、外参、定位跳变 | 将 odom 帧与 map 帧轨迹分别观察 |
| Odom 年龄变负 | 时钟域、ESP32 同步、系统时钟调整 | 修正时间语义；不要补一个固定偏移隐藏问题 |

### 13.3 底盘排查顺序

1. **确认运行固件。** 核对烧录文件与入口 `src/main.cpp`，确认现场 Odom 目标是旧 20 Hz 还是新 10 Hz。只有源码改变而未烧录，不能期待行为变化。
2. **分轮确认符号和单位。** 在受控条件下观察正向指令、实际转向、左右编码器增量；检查 mm/s 与 m/s、rad/s、轮距单位和编码器倍频。不要先靠放大一侧 PWM 校正轨迹。
3. **检查数值链。** 左右目标轮速 → PID 原始输出 → 限幅输出 → PWM duty → 编码器速度；确认 ±100% 入口限幅，查低速静摩擦死区及饱和。
4. **做小幅阶跃与归零试验。** 分别记录起步响应、稳态误差、超调、目标归零后的输出和位移。若只是 Odom 短时负值，先对照编码器与实际运动，不能立刻下“电机反转”结论。
5. **核查调度和串口。** 速度环约 20 ms；发布约 100 ms；检查控制超期、发布耗时、失败与同步计数。固件 `diagnostics` 当前仅在内存中，未新增串口输出话题；不要把调试文本混进 Micro-ROS 传输串口。
6. **最后再调 PID/机械参数。** 先证明符号、单位、PWM、采样、超时无误；调参要保留左右实测曲线和改前改后值。Nav2 正常可以做对照，但不能作为任意加大 Kp、改轮距或忽略饱和的理由。

底盘侧 `Twist` 看门狗只能识别接收中断，不能判断串口队列里迟到的旧命令是否过期；这是现有无 Header 接口的限制。

### 13.4 上层与定位排查顺序

```bash
ros2 topic hz /odom
ros2 topic hz /scan
ros2 topic echo /odom --once
ros2 topic echo /scan --once --field header
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 run tf2_ros tf2_echo map base_footprint
ros2 run tf2_ros tf2_echo base_footprint laser
ros2 topic echo /controller/safety/status
ros2 topic echo /controller/dwa/status
```

这些长时间观察命令应分别运行。`hz` 是当前订阅端看到的频率，不是固件内部定时器精度；`tf2_echo` 可以检查连通与几何，但不能独自证明每个历史扫描时间点都能查到 TF。

按顺序处理：

1. 实车节点统一使用系统时间；检查 `/clock` 和独立 launch 的 `use_sim_time`，排除混用仿真时间。
2. frame 应匹配当前实现：Odom 为 `odom`/`base_footprint`，定位规划为 `map`，当前雷达为 `laser`。核查 TF 发布者，避免重复广播同一条边。
3. 同时查看消息年龄与接收间隔，优先看 p95/p99、最大空档和最小年龄；平均频率正常不能排除偶发超时。
4. 查 DWA 的 `ODOM_INVALID`、`ODOM_STAMP_INVALID`、`ODOM_TIMEOUT`、`TF_UNAVAILABLE_OR_STALE`、`CONTROL_PERIOD_INVALID`、`CLOCK_RESET`、`CLOCK_UNAVAILABLE` 等原因；旧 `EMPTY_WINDOW` 的讨论不能代替当前日志。
5. 位姿与时序正常后，再看航向误差、前视点、角速度反转和控制状态。一次只调前视、权重或变化率中的一组；避免一边改 PID 一边改 DWA，使结果不可归因。
6. 原地/低速 AMCL 输出稀疏时先核查更新门槛；运动中持续空档则结合 scan、TF 与 AMCL 日志分析。不要把降低粒子数或加大 tolerance 当通用修复。

### 13.5 编译与部署检查

编译后 source 的是 `install` 中的产物；修改源 YAML 不保证已启动节点参数随之更新。现有控制器参数多为启动时只读，不能假设 `ros2 param set` 可即时应用。

以后复核构建及本主题相关测试可使用：

```bash
cd /home/xinxinzi/cars_ws/car_ws
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
ctest --test-dir build/controller -R '^(test_dwa_tracker|test_safety_gate|test_safety_gate_node)$' --output-on-failure
ctest --test-dir build/plan -R '^(test_astar|test_path_processing|lint_cmake)$' --output-on-failure
ctest --test-dir build/task -R '^test_task_recovery_core$' --output-on-failure
```

底盘工程已有的复核入口：

```bash
cd /home/xinxinzi/two/2_wheel_robot/motion_control_serial
/home/xinxinzi/.platformio/penv/bin/pio run -e esp32dev
bash test/native/run.sh
```

以上底盘命令只编译/进行本机模拟测试，不包含烧录。不同版本 PlatformIO 曾并存，使用明确路径避免调用过旧 `/usr/bin/pio`。本机测试不驱动真实电机。

## 14. 下一次实车验收应补齐的记录

以下是待验收项目，不是已经完成的测试结果：

| 项目 | 测量内容 | 通过依据 |
| --- | --- | --- |
| 固件与配置一致 | 固件版本、烧录回执、在线参数导出 | 运行版本与待验收源码可关联 |
| 通信与时钟 | Odom/scan 间隔、年龄、同步 RTT、失包和发布耗时 | 无持续排队，异常年龄不越过现有控制门限；保留分位数和最大值 |
| 空场直线 | raw/final/轮速、航向、地图与 Odom 轨迹 | 不出现持续左右饱和切换或非预期周期停车；量化路径误差 |
| 转弯和对齐 | 状态、航向误差、角速度换向、超调 | 模式切换合理，实际响应与变化率预算相容 |
| 停车 | 零指令时刻、PWM、编码器、实际位移 | 区分主动反向驱动和机械滑移；实测停车距离，不用模型代替 |
| 长时间运行 | 连续超过 60 s 的行为、同步计数 | 明确同步过期停车是否出现，以及恢复是否符合预期 |
| 异常恢复 | 受控条件下的命令中断、时间异常、重新连接 | 现有看门狗确实停车；恢复条件明确，不能继续执行陈旧命令 |
| Nav2 对照 | 同底盘固件、同负载、同路线和可比速度的指令/反馈 | 判断问题主要在命令生成还是底盘执行，不能只写“感觉正常” |

每轮保留“现象—假设—唯一修改项—证据文件—结果—仍未解释事项”。若缺少有效 `/plan` 或同步指令记录，应先补记录，不宣布画龙、AMCL 卡顿或倒溜已解决。

## 15. 证据索引与可复查命令

上位机核心证据：

- [DWA 核心](src/controller/src/dwa_tracker.cpp)、[DWA 节点](src/controller/src/dwa_tracker_node.cpp)、[DWA 参数](src/controller/config/dwa_tracker.yaml)。
- [Safety Gate 节点](src/controller/src/safety_gate_node.cpp)、[Gate 参数](src/controller/config/safety_gate.yaml)。
- [LQR 核心](src/controller/src/lqr_tracker.cpp)、[导航入口](src/bringup/launch/navigation.launch.py)、[Odom 转 TF](src/bringup/src/odom2tf.cpp)。
- [AMCL 参数](src/urdf/config/amcl.yaml)、[部署覆盖](src/urdf/config/navigation_baseline.yaml)、[静态规划栅格参数](src/plan/config/planning_grid.yaml)、[URDF](src/urdf/urdf/car_urdf.urdf)。
- [诊断记录器](src/bringup/scripts/record_robot_diagnostics.py)、[轨迹记录器](src/bringup/scripts/record_path_tracking.py)、[历史稳定性说明](docs/dwa_hardware_stability.md)。旧说明仅作历史材料，不能覆盖本文已指出的当前参数差异。
- [PIC 构建配置](src/plan/CMakeLists.txt)、`src/task/CMakeLists.txt` 及相应构建日志。

底盘证据：[源码入口](/home/xinxinzi/two/2_wheel_robot/motion_control_serial/src/main.cpp)、[参数](/home/xinxinzi/two/2_wheel_robot/motion_control_serial/include/MotionConfig.h)、[历史底盘说明](/home/xinxinzi/two/2_wheel_robot/motion_control_serial/docs/firmware_stability.md)。

```bash
# 上位机：同时看暂存与未暂存修改
git log --date=iso-strict --format='%h %ad %s' -12
git diff --cached -- src/controller src/bringup src/urdf src/plan
git diff -- src/controller src/bringup src/urdf src/plan
git diff HEAD -- src/controller/config/dwa_tracker.yaml src/urdf/config/amcl.yaml
git show HEAD:src/controller/src/dwa_tracker.cpp

# 底盘：限定工程路径，避免把同仓库的 Agent 构建产物混进源码审计
git -C /home/xinxinzi/two/2_wheel_robot/motion_control_serial status --short -- .
git -C /home/xinxinzi/two/2_wheel_robot/motion_control_serial diff -- src/main.cpp lib include
```

**当前结论：**有证据确认多项源码缺口已经修正，PIC 编译故障已有明确闭环验证；实车画龙、顿挫、时间同步、AMCL 更新和停车倒溜仍需用一致版本下的联合测量逐项验收。本文不把建议、源码完成或自动化模型测试写成实车成功。
