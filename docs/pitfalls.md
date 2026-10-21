# 踩坑记录

新坑加最上面。格式：症状 → 根因 → 修法/教训 → ref。

---

## 2026-10-20 腕部 D405 每秒固定丢 1 帧（相邻帧 33ms → 67/100ms）

**症状**

- 采集数据普遍丢帧：21 个 episode、6712 帧，按 30Hz 应有 7819 帧，缺 1108 帧（14.2%）。
- 帧间隔绝大多数 33ms，突然出现 67ms（丢 1 帧）或 100ms（丢 2 帧），最大 200ms。
- 日志里 `recv=h:29.6/l:27.4/r:27.0`，`synced` 只有 25.7/s；头部 D435i 基本不丢，左右腕 D405 各丢约 4%。
- 换会话（15:24 干净 29.8Hz → 15:49 三路同时 21Hz）说明是宿主机环境问题，不是单条数据/单次采集的问题。

**定位过程（边界取证）**

1. 采集节点**不录制**时同样丢帧（`frames=0`，`recv` 仍 27/s）⇒ 与 HDF5 保存、TF/命令校验无关。
2. 用独立进程订阅 compressed 话题，直接看 `header.stamp`：左右腕最大间隔 100.0ms，头部 0 丢帧 ⇒ 丢在相机发布侧，不是 DDS/采集端。
3. 单台 D405 单独跑：28.7Hz、45s 内 57 次间隔，**全部正好 66.7ms**（每次只丢 1 帧），随机分布 ⇒ UVC 等时传输丢包。
4. A/B 对照：`kill -STOP` 冻结 `RobotLinuxDemo` 后同一台相机 **29.99Hz、0 丢帧**；`kill -CONT` 恢复后立刻继续丢 ⇒ 根因确认。

**根因**

`/opt/apps/roboticsservice/run3D.sh` 启动的 Unity 3D 演示 `RobotLinuxDemo` 从 10/19 19:36 起一直没关。它的 `Player.log` 显示 `Renderer: llvmpipe`（**软件渲染**，没走 GPU），持续占用约 12 个 CPU 核（实测 1140%，176 线程）。CPU/中断调度抖动使 D405 的 UVC 等时 URB 偶尔来不及续投，整帧被丢；D435i 的流对这种抖动不敏感，所以只有腕部丢。三路 `ApproximateTimeSynchronizer(slop=0.05)` 再放大：任一腕丢一帧，该帧就不同步，最终落盘少 14%。

**修法/教训**

- 采集/遥操作前先确认没有 `RobotLinuxDemo` 在跑：`pgrep -af RobotLinuxDemo`。VR 只需要 `RoboticsServiceProcess`（PC Service），不需要这个 3D 窗口；它还独占 60061 端口，会把头显数据抢走。
- 采集节点启动后每 30s 自检一次，检测到 `RobotLinuxDemo` 会打印告警（`data_collection.py::_find_unity_demo_pids`）。
- 排查丢帧先分层：**录制与否 / 收端计数 / 独立进程 header 时间戳 / 单相机复现 / 冻结可疑负载做 A/B**。`ros2 topic hz` 或独立订阅者看到的 header 间隔，能直接区分"相机没发"和"采集端没收到"。
- 看到"偶发 67/100ms"先怀疑宿主机调度或 USB 链路，不要先改相机曝光/分辨率；本例改参数完全无效。

**ref**：`data_collection/data_collection.py`、`openarm_ws/scripts/sensors/realsense.sh`、2026-10-20 A/B 实测（SIGSTOP → 29.99Hz/0 gaps）。

---

## 2026-10-18 多命令源 + goal 无频率上限 → 夹爪高频开合

**症状**：夹爪持续做高频开合；电机未发热（排除损坏），驱动日志无异常。

**根因**：测试遗留的 `replay.py` 仍在按 episode 帧发布夹爪值（0.0↔0.044），同时还有多个 bringup / 夹爪节点在跑。夹爪节点的逻辑是"位置变化 >2mm 就立刻发 goal"，没有频率上限，于是命令每次跳变都会触发一个新 goal，接近帧率地反复开合。

**修法/教训**

1. **启动前独占检查**（已在 `replay.py` / `launch_vr_teleop.sh`）：回放启动时统计四个命令话题的发布者，>1 直接拒绝；`replay_base` 时还检查 `/cmd_vel`；VR launch 检测到 replay/另一个 ik_teleop 也拒绝。注意必须先等 ~2s 让 DDS 发现远程发布者再统计，否则会漏报。
2. **goal 频率上限**（已在 `gripper_cmd_node`）：两次 goal 最小间隔 `min_goal_interval_s=0.1`（10Hz）。即使有冲突源，也不会高频开合。实测：2 秒内 18 次（上限 ~21），间隔设 0 时 100 次。
3. 教训：测试进程必须收干净；"变化即发"的外部动作要有速率上限，别假设命令源是单一且稳定的。

**ref**：`replay.py:check_exclusive_command_sources`、`gripper_cmd_node.py`（`min_goal_interval_s`）、2026-10-18 现场故障。

---

## 2026-10-18 夹爪 ActionClient 忙轮询抢 GIL，50 Hz 控制循环偶发迟到 30–180 ms

**症状**

- 数据里 `meta/cmd_age` 的 p95 达 40–60 ms（部分 episode 11–18% 的帧 >30 ms），最大 100+ ms；四个命令通道**同步**变旧。
- 独立测命令话题到达间隔：中位 20 ms 正常，但 p95 80–100 ms、最大 180 ms；同期 `/joint_states` 稳定 10 ms（最大 18 ms），说明系统/DDS 没问题。
- 机器上还有一个 2 天前 `run3D.sh` 启动的 Unity 演示（`RobotLinuxDemo`）占 ~12 个核，rviz2 占 ~4 个核，进一步放大抖动。

**根因**

ik_teleop 进程内的夹爪 ActionClient 会订阅 action status 话题，rclpy 的 executor 因此**忙轮询**（实测 ~100% 一个核）。它与 50 Hz 主控制循环同进程，抢 **GIL**，定时器回调被延迟。判别实验：把该线程的 spin 完全停掉后，命令发布恢复 **50 Hz、最大间隔 23.9 ms、0 次 >30 ms**。

**修法/教训**

- 新增独立进程 `gripper_cmd_node`：订阅 `/gripper/{left,right}/command`（Float32, m），限幅/节流后发 `GripperCommand`，并把**实际发出的位置**回发到 `/gripper/{left,right}/issued`；ik_teleop/回放/推理只发命令话题，进程内不再有任何 ActionClient。
- 采集端记录 issued（实际下发值），语义不变。
- `spin_once(timeout_sec=0) + sleep(5ms)` 这类"小睡"补丁**无效**：`spin_once` 本身仍忙等，线程仍占 ~83% 核；必须把忙轮询移出控制进程。
- 教训：**判断抖动先分清"发布端迟到"还是"采集端阻塞"**——看四个通道是否同步、与帧间隔是否相关、以及独立进程测到的到达间隔；不要只看采集文件里的 age。
- **二阶坑（拆进程后仍复现）**：夹爪节点自己的 50 Hz issued 发布用 rclpy timer，和它自己的 action executor 抢 GIL；且 `send_goal_async` 的 goal/result 未消费，内部状态随时间累积 → issued 发布从 21 ms 渐进劣化到 47–81 ms（右夹爪更差）。修法：**issued 用独立线程固定 `sleep(period)` 发布**（不依赖 executor），并在 goal 回调里 `get_result_async()` 消费结果。修复后 90 秒漂移测试稳定在 21–27 ms。

**ref**：`gripper_cmd_node.py`、`ik_teleop_node.py`、`data_collection.py`（issued 订阅）、2026-10-18 A/B 实测。

---

## 2026-10-17 IK 目标帧是 link7，不是 hand_tcp（差恒定 18 cm）

**症状**：记录"IK 目标位姿"后，`actions_eef_intent` 与 `actions_eef` 之间出现**恒定约 18 cm** 的偏移（方向相同、不随姿态变化），看起来像 IK 永远解不到目标。

**根因**：ik_teleop 的 FrameTask 建立在 `openarm_*_link7` 上，而数据侧的统一末端是 `openarm_*_hand_tcp`。两者之间是 `link7 →(fixed +0.1001 m) hand →(fixed +0.08 m) hand_tcp`，全固定、无旋转 ⇒ 恒定 `(0,0,+0.1801 m)`。

**修法/教训**：发布前乘上 `T_LINK7_TO_TCP`；落盘自检加一条"有效帧上 intent 与 actions_eef 中位差必须 ∈ (0.1 mm, 10 cm)"——≈18 cm 说明漏换算，≈0 说明 intent 是 FK 伪造的。凡涉及两个坐标系/两个 link 的量，先量出它们之间的常量关系，再用一条量级断言把它钉死。

**ref**：`ik_teleop_node.py`（`T_LINK7_TO_TCP`、`_publish_tcp_target`）、`data_collection.py:check_episode`。

---

## 2026-10-17 `actions` 存的是实测 qpos，回放会再叠一次跟踪误差

**症状**

- 用 `replay.py` 回放示教：图上看"跑通了"，但实测摆幅被压缩——joint4 记录 0.985 rad，真机只走 0.816 rad（0.83）；播放结束末端与记录末帧差 10.3 cm（左）/ 7.9 cm（右）。
- 若把 `actions`（= 实测 qpos）直接当命令下发且不做任何平移，整条轨迹会平移约 19–20 cm（纯 FK 交叉验证 19.4 cm，雅可比法 20.1 cm）。
- 迷惑点：脚本回 park 后再测一次 park 姿态，"末态与首帧只差 0.03 rad"看起来像闭环对上了——那是空洞的自洽证据，与轨迹保真度无关。

**根因**

1. `data_collection.py` 把 `actions_eef/actions/actions_base` 都写成观测的逐元素副本：`actions = qpos`（56 个历史 episode 全部逐比特相等）。
2. 控制器对位置命令存在稳态跟踪 gap：joint4 命令 2.0 rad → 实测 1.69 rad（0.31 rad），末端约 20 cm；且 gap 随姿态/负载变化（同一条轨迹内 joint4 的 gap 从 0.12 变到 0.31 rad，非纯重力、也非纯常量，比例压缩特征 0.84、R²≈0.99）。
3. 于是"把实测值当命令发"= 再叠一次 gap；`replay.py` 里的 hands_up 锚定恰好抵消了 t=0 处的 gap（锚定幅度 0.293 rad ≈ 实测 gap 0.310 rad），所以看起来"能跑"，但只抵消常量项、消不掉压缩项。

**修法/教训**

- schema 1.1 起：`actions` = **实际下发命令**（订阅 `/left|right_forward_position_controller/commands` 与 `/gripper/{left,right}/issued`），`actions_eef` = `FK(actions)`，与 `observations/eef` 相减即 gap。
- `replay.py` 按 schema 分派：1.1 直接照发命令、不做平移；1.0 才做锚定近似（并打印警告说明摆幅会压缩）。
- 落盘自检加"防复制"断言：joint1/4/7 上 `max|actions − qpos|` 必须 ≥ 0.02 rad，否则拒绝保存。
- 教训：**"名字承诺的语义"必须由自检保证，不能靠约定**。凡是记录"命令/动作"的字段，都要有一条断言证明它不等于实测；凡是"回放看起来对"，都要用任务空间的外部量（末端落点、摆幅比）验收，而不是用"回到了同一姿态"这种自洽判据。

**ref**：`data_collection/data_collection.py`（`check_episode`、`commands_to_eef`）、`data_collection/replay.py`（`_schema_at_least`）、2026-10-17 实测（episode_23 回放 + placo FK 交叉验证）。

---

## 2026-10-17 沙箱内 `ps`/`pgrep` 看不到宿主进程，导致"服务没在跑"的误判

**症状**：在受限沙箱里执行 `pgrep -af RoboticsServiceProcess`、`ps -eo pid,comm` 返回空，据此判断"XRoboToolkit PC Service 没在运行"；出沙箱后发现该进程已连续运行两天（宿主上真实存在）。

**根因**：沙箱对 `/proc` 的可见范围有限，进程列表被裁剪；`pgrep` 只匹配到自身包装进程。

**教训**：判断"某服务/进程是否在跑"这类宿主状态时，必须在沙箱外执行（或直接查服务自身的日志/端口），不能拿沙箱内的进程列表下结论。

**ref**：2026-10-17 排查 63901 端口时。
