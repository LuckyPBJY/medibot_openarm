# RBM OpenArm 数据采集

参考 `ARX_A5_PLAY/data_collection`，面向本仓库话题做 OpenArm + Ranger 示教采集。

## 依赖

```bash
conda activate openarm
pip install h5py opencv-python pyyaml
```

另需 `placo` 与 `openarm_vr_ik_teleop`（`openarm` 环境已带）：保存时用它算 `actions_eef`（FK），缺失会导致落盘被拒。

## 启动前

推荐控制菜单快速启动 **13**（采集）/ **14**（回放）。手动时建议：`2 → 5 → 8 → 9`（CAN、VR 臂、底盘 VR、相机），或至少保证以下话题有数据：

> 采集前先执行 `pgrep -af RobotLinuxDemo`，确认没有输出。桌面那个 Unity 3D 演示
> （`/opt/apps/roboticsservice/run3D.sh`）会用 llvmpipe 软件渲染吃掉约 12 个核，
> 导致左右腕 D405 每秒丢约 1 帧、三路同步从 30Hz 掉到 25–27Hz。VR 遥操作只需要
> `RoboticsServiceProcess`，不需要这个窗口。

- `/camera/camera_{l,h,r}/color/image_rect_raw/compressed`
- `/joint_states`
- TF：`world` → `openarm_left_hand_tcp` / `openarm_right_hand_tcp`
- **命令通道（必需）**：`/left_forward_position_controller/commands`、`/right_forward_position_controller/commands`、`/gripper/left/issued`、`/gripper/right/issued`
- 手柄（可选，用于录制控制）：`/vr/controller_input`（由 xr_bridge 发布；没有手柄时 SPACE/ESC 仍可用）
- 夹爪链路：遥操作/回放/推理发 `/gripper/{left,right}/command`（目标开口 m）→ 独立 `gripper_cmd_node` 限幅/节流后发 `GripperCommand`（goal 频率上限 10 Hz，`min_goal_interval_s=0.1`），并把**实际发出的位置**回发到 `/gripper/{left,right}/issued`；采集端记录 issued。
- `/odom`、`/cmd_vel`

命令通道拿不到数据时，帧会被跳过、episode 会被拒绝保存——这是刻意的：没有命令的数据无法用于训练"给出动作"的策略。

相机与 CAN 适配器应接到不同的 USB Hub 或电脑直连口。若多路 `recv` 同时停止增长，可用 `lsusb -t` 检查接线，再用内核日志核对 USB 断连。RSUSB 模式下，已出图的相机持续 5 秒没有彩色帧时，相机进程会退出，并由启动脚本错开重启。等三路计数恢复增长后再开始下一段录制。

项目本地 librealsense 2.59.2 构建使用 [RSUSB 序列号补丁](../openarm_ws/scripts/sensors/librealsense-2.59.2-rsusb-serial.patch)。从上游源码重建时，在源码根目录用 `patch -p1` 应用补丁。相机脚本会用 `.env.cameras` 的 `camera_*_usb` 选择设备，使每个相机进程只枚举自己的相机。

## 运行

```bash
cd ~/Medibot_openarm
source source_all.sh
conda activate openarm
python data_collection/data_collection.py
# 或指定配置/输出目录：
# python data_collection/data_collection.py --config data_collection/config.yaml --datasets-dir ~/Medibot_openarm/datasets
```

- **右手手柄 B**：开始录制；再按一次停止并保存 `datasets/episode_N.hdf5`
- **右摇杆按下**（录制中）：丢弃当前 episode，不落盘
- **SPACE**：键盘兜底，开始 / 停止并保存
- **ESC**：退出

### 采集 SOP（含回 hands_up / 回 home）

1. 起好遥操作后先看采集终端。等到 `Status=ready`、`tf=ready`、`joint=True`、`cmd=True`，且 `cmd_age(...)` 四项都在 0.05 s 以内。若显示 `waiting_for_tf`，日志会列出缺失的末端坐标系；
2. 右手 B 开始录制 → 做示教 →（手柄回 hands_up，这段会一并被记录）；
3. 确认已回到 hands_up 且手臂静止，再按 B 停止保存；若这条不合格，录制中按右摇杆按下直接丢弃；
4. 最后才退出遥操作（退出时那次回 home 属于收尾，不应出现在数据里）。

回 hands_up 与回 home 段会照样写入 `actions`——它们是实际下发的关节命令，无需特殊处理；但训练时通常要按段屏蔽（用 `meta/cmd_age` 与命令是否变化自行切分，或按采集时的工作习惯对齐）。

## 回放

需先启动带 `forward_position_controller` 的机械臂驱动（不要同时开 VR IK）。回放底盘时再开底盘驱动：

```bash
# 示例：真机双臂 forward_position（勿与菜单 5 的 IK 抢控制器）
ros2 launch openarm_bringup openarm.bimanual.launch.py \
  arm_type:=v10 use_fake_hardware:=false \
  robot_controller:=forward_position_controller launch_rviz:=false

source ~/Medibot_openarm/source_all.sh
conda activate openarm
python data_collection/replay.py
# python data_collection/replay.py --replay-hdf5-path datasets/episode_0.hdf5 --no-replay-base
```

- 启动后终端会列出 `datasets/episode_*.hdf5`，输入列表序号或 episode 编号选择；直接 Enter 用最新
- **schema 1.1（当前）**：`actions` 是实际下发命令，回放直接照发、不做任何平移，落点应与示教一致
- **schema 1.0（旧数据）**：`actions` 实为实测 `qpos`，回放只能做 hands_up 锚定近似——实测摆幅被压缩约 0.83、末端落点偏差约 10 cm。只用于临时复现，不要用于验收
- 播放前停在该 episode 的第一帧命令处。按下空格时手臂仍在该姿态；播完或退出再回到 hands_up
- **SPACE**：开始 / 暂停回放  
- **ESC**：退出（默认回 hands_up，不回全零 home）  
- 发布：左右臂 `forward_position`、夹爪 Action、可选 `/cmd_vel`  
- 跳过选择：`--latest` 或 `--replay-hdf5-path datasets/episode_0.hdf5`

## HDF5 字段

| 路径 | 说明 |
|------|------|
| `data/demo_0/timestamp` | 帧时刻（`perf_counter` 单调时钟，仅同一 episode 内可比；墙钟起点见 `meta/wall_clock_start`） |
| `data/demo_0/observations/qpos` | 左右臂 7+夹爪+7+夹爪（16） |
| `data/demo_0/observations/qvel` | 同上速度 |
| `data/demo_0/observations/eef` | 左右末端位姿各 7：`xyz + qxqyqzqw`（14） |
| `data/demo_0/observations/odom` | 底盘里程计 13 维 |
| `data/demo_0/observations/cmd_vel` | 底盘速度命令 6 维 |
| `data/demo_0/observations/images/{head,left_wrist,right_wrist}` | JPEG 图像 |
| `data/demo_0/actions` | **实际下发命令**：臂关节(rad) + 夹爪(m，来自 `/gripper/*/issued`)，列序同 `meta/joint_names`；含回 hands_up / 回 home 段 |
| `data/demo_0/actions_eef` | `FK(actions)` 得到的命令侧末端位姿（14），与 `observations/eef` 同帧同约定，可直接相减得到跟踪 gap |
| `data/demo_0/actions_eef_intent` | IK **目标**的 TCP 位姿（14，world、xyzw）；只在握把跟踪期间有效，无效帧写 `NaN` |
| `data/demo_0/actions_eef_intent_valid` | (N,2) bool，列为 `[左, 右]`；该侧该帧是否存在真实笛卡尔目标 |
| `meta/schema_version` | `1.2`（`1.0` 的 `actions` 实为实测 qpos，见"回放"一节） |
| `meta/cmd_age` | 每帧 4 个通道（左臂/左夹爪/右臂/右夹爪）命令到达距该帧的秒数 |
| `meta/intent_age` | (N,2) 左右 intent 通道的新鲜度；`valid = age < 50 ms` |
| `meta/action_sources` | 各命令通道的话题与单位 |
| `meta/wall_clock_start` | 该 episode 的墙钟起点 |
| `meta/joint_names` | 16 关节列序 |
| `meta/pipeline_version` | 采集链路版本（当前 `1.3`） |
| `meta/code_version` | 采集时的 git short hash（工作区有改动带 `-dirty`） |

语义要点：`actions` 是"我们要求硬件做什么"，`observations/*` 是"硬件实际做到了什么"，两者之差就是控制器的跟踪误差（实测 park 姿态附近 joint4 约 0.31 rad、末端约 20 cm）。`actions_eef` 与 `observations/eef` 相减即可读出它。

意图层：`actions_eef_intent − actions_eef` = **IK 残差**。intent 只反映"人想让手去哪"，不参与回放。

| 阶段 | `actions_eef_intent` | `valid` |
|------|----------------------|---------|
| 握把跟踪 / engage 混合期 | IK 目标（tcp, world） | True |
| 松开握把 / hold | NaN | False |
| 回 hands_up / 回 home | NaN | False |
| 遥操作没跑 | NaN | False |

## 落盘自检（不通过即拒绝保存）

| 检查 | 判据 |
|------|------|
| 帧数 | ≥ `collection.min_episode_frames`（默认 10） |
| 命令齐全 | `actions` 无 NaN（四个命令通道全程有数据） |
| 防复制 | joint1/4/7 上 `max\|actions − qpos\|` ≥ 0.02 rad（否则说明存的是 qpos 副本） |
| 四元数约定 | 命令侧与实测侧相对转角 < 120°（对 q/−q 符号不敏感） |
| 形状 | `actions` 与 `observations/qpos` 同形；`actions_eef` 无 NaN |
| 命令新鲜度 | `meta/cmd_age`：臂 p95 < 80 ms、夹爪 p95 < 150 ms、任意通道峰值 < 500 ms；超限拒绝保存 |
| 录制连续 | 单帧间隔最大 < 0.5 s（>0.25 s 只告警），防止断档 episode 入盘 |
| intent 帧换算 | 有效帧上 `intent` 与 `actions_eef` 中位差必须 ∈ (0.1 mm, 10 cm)；≈18 cm 说明漏了 link7→tcp 换算，≈0 说明 intent 是 FK 伪造的 |
| intent 四元数 | 有效帧上 intent/命令相对转角 < 30°（`q` 与 `−q` 视为同一姿态） |
