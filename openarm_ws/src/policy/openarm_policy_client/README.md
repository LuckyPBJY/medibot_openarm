# openarm_policy_client

OpenArm 的 π0.5 策略客户端,支持两条推理路线:

| 模式 | 观测 | 动作 | 执行 |
|---|---|---|---|
| `joint` | `images` + `state=qpos16` + prompt | 绝对关节目标 `(30,16)` | 直接发臂/夹爪命令 |
| `eef` | `images` + `state_eef=TF hand_tcp` + `state_joint=qpos16` + prompt | 命令系绝对位姿 `(30,16)` | placo IK → 关节命令 |

16 维顺序与 `data_collection` 完全一致:

```
[L joint1..7, L gripper, R joint1..7, R gripper]
```

## 1. 启动 server(另一个终端)

```bash
cd <repo>
bash deploy/openpi/scripts/serve_local.sh joint 8000    # 默认 75000
# 或
bash deploy/openpi/scripts/serve_local.sh eef 8000      # 默认 150000
```

12 GB 显存一次只能跑一条路线;切换时重启 server。

## 2. 机器人侧

> **不要用 `ros2 run` 或直接执行 `install/.../policy_client_node`**:colcon 用系统
> Python 生成入口点 shebang,而 `placo`/`openpi_client` 装在 conda `openarm`。
> 请用下面的 `launch_policy.sh`,或在 `conda activate openarm` 后用 `ros2 launch`
> (launch 文件内部使用 PATH 上的 `python3 -m`)。

首次使用建议先构建(launch 脚本也支持直接走源码 `PYTHONPATH`,构建不是强制的):

```bash
cd <repo>/openarm_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --packages-select openarm_policy_client --symlink-install
```

```bash
cd <repo>
# 先 dry-run:只计算/打日志,不发布策略动作(保持当前姿态)
bash openarm_ws/scripts/policy/launch_policy.sh joint --dry-run

# 真机闭环
bash openarm_ws/scripts/policy/launch_policy.sh joint
```

> `launch_policy.sh` 会启动 bringup + gripper_cmd_node;单独运行(不经菜单 15)时,
> 三路相机需已经启动(菜单 9),否则策略节点会一直等观测。

菜单 **15** 会自动把 CAN、bringup/policy、三路相机、数据采集放进同一个多 tab 终端。

`launch_policy.sh` 会:

1. 检查没有 VR/replay/另一个策略节点在运行;
2. 启动 bringup(真机、`forward_position_controller`);
3. 启动 `gripper_cmd_node`(如果还没运行);
4. 启动策略节点并等待 warmup。

策略终端按键:

- **Enter**:使能 / 暂停(发布保持当前姿态)
- **d**:切换 dry-run
- **h**:立即回 home(全零)并暂停
- **u**:立即回 hands_up 并暂停
- **q**:退出(按 `shutdown_pose`,默认 hands_up)

### 启动/退出姿态

数采和 replay 的起始姿态都是 **hands_up**:

```
双臂 [0, 0, 0, 2.0, 0, 0, 0]，夹爪张开 0.044 m
```

策略节点默认也会在 warmup 前先对齐到 hands_up,然后再保持/使能,避免从
bringup 的零位直接开始(否则模型看到的起始 state 与训练分布不一致)。

- `start_pose: hands_up | current`(默认 `hands_up`)
- `shutdown_pose: hands_up | home | none`(默认 `hands_up`,与 replay 一致)
- `hands_up_duration_s`:最短对齐时间,实际按 `0.6 rad/s` 计算

可用 launch 参数覆盖:

```bash
bash openarm_ws/scripts/policy/launch_policy.sh joint --start-pose current
bash openarm_ws/scripts/policy/launch_policy.sh joint --shutdown-pose home
```

> 如果节点异常退出、没来得及写 home 标记,`launch_policy.sh` 会兜底运行
> `go_home_arms.sh`(它回的是全零 home,不是 hands_up)。

### 多轮 rollout

每轮开始建议用 `start_episode` 而不是直接 `enable`,它会做一次可验证的复位:

```bash
# 1. 先人工复位物体/场景,保持三路相机视角与上一轮一致
# 2. 回 hands_up + 校验参考 + 自动使能
bash openarm_ws/scripts/policy/rollout_episode.sh start

# 3. 跑完后暂停
ros2 service call /openarm_policy_client/enable \
  std_srvs/srv/SetBool "{data: false}"

# 4. 重复 1-3
```

10 轮建议直接用交互式循环脚本(需在终端里运行):

```bash
bash openarm_ws/scripts/policy/multi_rollout.sh --rounds 10 --duration 20
```

每轮它会:

1. 检查三路相机都有帧(head 掉线会直接停止);
2. 提示你复位物体,按 Enter 后调用 `start_episode`;
3. 跑 `--duration` 秒,监控跟踪误差/命令幅值,超限自动 disable;
4. 暂停后询问本轮成功?[y/N];
5. 写入 `datasets/policy_rollout_log.csv`;
6. 退出时自动 `reset_episode` 回 hands_up。

policy node、server、bringup、三路相机需要先运行。脚本用 `input()` 交互,
必须在有终端的 shell 里执行。

也可以只复位不使能:

```bash
bash openarm_ws/scripts/policy/rollout_episode.sh reset
```

`start_episode` / `reset_episode` 的行为:

1. 暂停策略,清空 action buffer;
2. 插值到 hands_up(`[0,0,0,2.0,0,0,0]` + 夹爪 0.044);
3. 等实测关节稳定;
4. 与节点启动后第一次 hands_up 的**实测 qpos** 比较:
   - 偏差 ≤ `hands_up_measured_tolerance_rad`(默认 0.20 rad)→ 通过;
   - 偏差过大 → `success=false`,不使能,避免从被物体/线缆卡住的姿态开始;
5. `start_episode` 在通过后自动使能。

service 的 `message` 会返回实测姿态,例如:

```
hands_up L4=1.681 R4=1.720 grips=(0.044,0.043); ref diff 0.012 rad; policy enabled
```

注意:

- hands_up 的**命令**是 joint4=2.0,但柔顺控制下**实测**通常约 1.7;策略看的是实测 qpos,
  所以参考和校验都用实测值;
- 参考是节点启动后第一次对齐时记录的;更换工具/URDF/工作台后请重启节点重新采集;
- 物体/相机视角没有复位的话,即使机械臂起点正确,模型输入也不是同一个初始条件。

也可以用 service:

```bash
ros2 service call /openarm_policy_client/enable std_srvs/srv/SetBool "{data: true}"
```

## 3. 参数

默认值在 `data_collection/config.yaml` 的 `policy:` 段,ROS 参数可覆盖:

```bash
# 直接跑节点(不经 launch 脚本)
python -m openarm_policy_client.policy_client_node --ros-args \
  -p mode:=joint \
  -p config_path:=$PWD/data_collection/config.yaml \
  -p server_host:=127.0.0.1 -p server_port:=8000 \
  -p dry_run:=true -p auto_enable:=false
```

## 4. 安全设计

- **命令源互斥**:启动时统计四个命令话题的 publisher 数,>1 则拒绝;
  VR launch / replay / 菜单也会检查本节点,避免抢控制器。
- **无测量不发布**:只有读到 `/joint_states` 并用它播种后才发布保持命令。
- **限幅/限速**:关节按 URDF 限位 + margin 裁剪,按 `max_joint_vel_rad_s` slew。
- **chunk 过期**:观测时间超过 `chunk_max_age_s` 的 chunk 直接丢弃重查。
- **看门狗**:相机/关节超过 `watchdog_timeout_s` 没更新自动 disable。
- **EEF 目标跳变**:单步位置/旋转跳变超过阈值则保持上一命令。
- **IK 残差检查**:解算后 FK 与目标位置/姿态误差超阈值视为失败,保持上一命令。
- **退出回 home**:非 dry-run 退出时插值到 MoveIt home;若节点异常死掉,
  `launch_policy.sh` 会补跑 `go_home_arms.sh`。

## 5. EEF 上线前

先跑 frame 检查:

```bash
source /opt/ros/humble/setup.bash
source openarm_ws/install/setup.bash
conda activate openarm
python openarm_ws/scripts/policy/check_eef_frames.py
```

它会比较 TF 观测系与 placo FK 命令系的 gap。训练拟合值约为
`0.22 m / 0.65 rad`(左右各一组);如果接近 0 或旋转接近 180°,说明
TF/URDF/四元数约定与训练不一致,**不要跑 EEF 闭环**。

## 6. 与数据采集的关系

- 采集链路: `actions` = 实际下发命令, `observations/eef` = TF hand_tcp,
  `actions_eef` = FK(actions)。本节点的 joint 输出与 `actions` 同语义;
  EEF 输入 `state_eef` 用 TF 观测系,输出是命令系。
- 可以在策略推理时同时运行 `data_collection` 录制评估数据;它只订阅,
  不发布命令。注意它的 intent 检查:本节点默认不发布 `/vr/*_tcp_target`,
  intent 会被标记为无效(正常)。
- 训练数据里底盘静止,策略推理时不要发 `/cmd_vel`。

## 7. 常见问题

| 现象 | 检查 |
|---|---|
| 一直等 server | `serve_local.sh` 是否启动;端口 8000;先用 smoke client 验证 |
| 策略不动 | 是否按 Enter 使能;`dry_run` 是否为 true;watchdog 是否 disable |
| 夹爪不动 | `gripper_cmd_node` 是否在跑;`/gripper/*/command` 是否有订阅者 |
| EEF 动作乱 | 先跑 `check_eef_frames.py`;确认 TF frame、URDF、四元数 |
| 启动即冲突 | 结束 VR/replay/旧策略进程;检查四个命令话题 publisher |
