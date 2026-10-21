#!/usr/bin/env python3
"""RBM OpenArm 数据回放：读取 data_collection 保存的 HDF5，发布臂/夹爪/底盘命令。

用法（需先 source ROS / 工作空间，并启动 forward_position 驱动；回放底盘时还需底盘驱动）：
  cd ~/Medibot_openarm
  source source_all.sh
  conda activate openarm
  python data_collection/replay.py
  # 或指定文件：
  # python data_collection/replay.py --replay-hdf5-path datasets/episode_0.hdf5

操作：
  启动后先移到 hands_up，按下空格时手臂仍停在 hands_up
  之后只播放相对第一帧的关节变化
  SPACE  开始/暂停回放
  ESC    退出（默认回 hands_up）
"""

from __future__ import annotations

import argparse
import os
import select
import sys
import termios
import threading
import time
import tty
from pathlib import Path
from typing import Optional

import h5py
import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32, Float64MultiArray

SCRIPT_DIR = Path(__file__).resolve().parent
REPO_DIR = SCRIPT_DIR.parent
DEFAULT_CONFIG_PATH = SCRIPT_DIR / "config.yaml"

# 与 data_collection.py 中 ALL_JOINT_NAMES 布局一致
QPOS_DIM = 16
LEFT_ARM_SLICE = slice(0, 7)
LEFT_GRIP_INDEX = 7
RIGHT_ARM_SLICE = slice(8, 15)
RIGHT_GRIP_INDEX = 15
CMD_VEL_DIM = 6
HOME_ARM = np.zeros(7, dtype=np.float64)
HOME_GRIPPER_OPEN = 0.044
# 与 VR 遥操作 ik_teleop_node / MoveIt group_state「hands_up」一致。
# 录到的第一帧不是这个命令角。回放把轨迹平移到 hands_up，只保留相对第一帧的关节变化。
HANDS_UP_LEFT = np.array([0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0], dtype=np.float64)
HANDS_UP_RIGHT = np.array([0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0], dtype=np.float64)
ALIGN_MAX_JOINT_SPEED = 0.6  # rad/s
ALIGN_TOLERANCE = 0.05  # rad
ARM_JOINT_INDEXES = np.array([0, 1, 2, 3, 4, 5, 6, 8, 9, 10, 11, 12, 13, 14])
JOINT_NAMES = [
    "openarm_left_joint1",
    "openarm_left_joint2",
    "openarm_left_joint3",
    "openarm_left_joint4",
    "openarm_left_joint5",
    "openarm_left_joint6",
    "openarm_left_joint7",
    "openarm_left_finger_joint1",
    "openarm_right_joint1",
    "openarm_right_joint2",
    "openarm_right_joint3",
    "openarm_right_joint4",
    "openarm_right_joint5",
    "openarm_right_joint6",
    "openarm_right_joint7",
    "openarm_right_finger_joint1",
]


def _anchor_actions_to_hands_up(actions: np.ndarray) -> np.ndarray:
    """第一帧臂关节改为 hands_up，后续只保留相对第一帧的变化。夹爪仍用记录值。"""
    out = np.array(actions, dtype=np.float64, copy=True)
    origin = out[0]
    out[:, LEFT_ARM_SLICE] += HANDS_UP_LEFT - origin[LEFT_ARM_SLICE]
    out[:, RIGHT_ARM_SLICE] += HANDS_UP_RIGHT - origin[RIGHT_ARM_SLICE]
    return out


def _extract_named(names: list, values: list, ordered: list) -> np.ndarray:
    name_to_val = {n: float(v) for n, v in zip(names, values)}
    out = np.zeros(len(ordered), dtype=np.float64)
    for i, name in enumerate(ordered):
        if name in name_to_val:
            out[i] = name_to_val[name]
    return out


def _resolve_config_path(config_path: str) -> Path:
    path = Path(config_path).expanduser()
    if path.is_absolute():
        return path
    cwd_path = (Path.cwd() / path).resolve()
    if cwd_path.exists():
        return cwd_path
    return (SCRIPT_DIR / path).resolve()


def _resolve_repo_path(path_value: str) -> Path:
    path = Path(str(path_value)).expanduser()
    if path.is_absolute():
        return path
    return (REPO_DIR / path).resolve()


def _load_config(config_path: str) -> dict:
    path = _resolve_config_path(config_path)
    if not path.exists():
        raise FileNotFoundError(f"Config file not found: {path}")
    with path.open("r", encoding="utf-8") as f:
        config = yaml.safe_load(f) or {}
    if not isinstance(config, dict):
        raise ValueError(f"Config file must contain a YAML mapping: {path}")
    return config


def _section(config: dict, name: str) -> dict:
    value = config.get(name, {})
    return value if isinstance(value, dict) else {}


def _list_episode_files(datasets_dir: Path) -> list[tuple[int, Path]]:
    """Return sorted (episode_index, path) for episode_*.hdf5 under datasets_dir."""
    episodes: list[tuple[int, Path]] = []
    for path in sorted(datasets_dir.glob("episode_*.hdf5")):
        if path.suffixes == [".tmp", ".hdf5"]:
            continue
        try:
            index = int(path.stem.split("_", 1)[1])
        except (IndexError, ValueError):
            continue
        episodes.append((index, path))
    episodes.sort(key=lambda item: item[0])
    return episodes


def _prompt_select_episode(episodes: list[tuple[int, Path]]) -> Path:
    """Print dataset list and ask user to pick by list index or episode number."""
    print("", flush=True)
    print("========== 可选数据集 ==========", flush=True)
    for list_idx, (ep_idx, path) in enumerate(episodes):
        size_mb = path.stat().st_size / (1024.0 * 1024.0)
        print(
            "  [%d] episode_%d.hdf5  (%.1f MB)  %s"
            % (list_idx, ep_idx, size_mb, path),
            flush=True,
        )
    print("================================", flush=True)

    default_list_idx = len(episodes) - 1
    default_ep_idx = episodes[default_list_idx][0]
    while True:
        try:
            raw = input(
                "请输入数据集序号 [%d-%d]，或 episode 编号（直接 Enter=最新 episode_%d）："
                % (0, len(episodes) - 1, default_ep_idx)
            ).strip()
        except EOFError as exc:
            raise SystemExit("No dataset selected (stdin closed).") from exc

        if raw == "":
            selected = episodes[default_list_idx]
            print(
                "[INFO] [replay]: 已选择最新数据集 [%d] episode_%d.hdf5"
                % (default_list_idx, selected[0]),
                flush=True,
            )
            return selected[1]

        try:
            value = int(raw)
        except ValueError:
            print("[WARN] 请输入整数序号。", flush=True)
            continue

        # Prefer list index when in range; otherwise match episode_N number.
        if 0 <= value < len(episodes):
            selected = episodes[value]
            print(
                "[INFO] [replay]: 已选择 [%d] episode_%d.hdf5"
                % (value, selected[0]),
                flush=True,
            )
            return selected[1]

        for list_idx, (ep_idx, path) in enumerate(episodes):
            if ep_idx == value:
                print(
                    "[INFO] [replay]: 已选择 [%d] episode_%d.hdf5"
                    % (list_idx, ep_idx),
                    flush=True,
                )
                return path

        print(
            "[WARN] 无效序号：%s（可用列表下标 0-%d，或已有 episode 编号）"
            % (raw, len(episodes) - 1),
            flush=True,
        )


class Logger:
    def info(self, message: str):
        print(f"[INFO] [replay]: {message}", flush=True)

    def warning(self, message: str):
        print(f"[WARN] [replay]: {message}", flush=True)

    def error(self, message: str):
        print(f"[ERROR] [replay]: {message}", flush=True)


class StdinKeyboard:
    def __init__(self, on_space, on_escape):
        self._on_space = on_space
        self._on_escape = on_escape
        self._running = False
        self._thread: Optional[threading.Thread] = None

    def start(self):
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self):
        self._running = False
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.0)

    def _loop(self):
        if not sys.stdin.isatty():
            while self._running:
                time.sleep(0.1)
            return

        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)
        try:
            tty.setcbreak(fd)
            while self._running:
                ready, _, _ = select.select([fd], [], [], 0.1)
                if not ready:
                    continue
                char = os.read(fd, 1)
                if char == b" ":
                    self._on_space()
                elif char == b"\x1b":
                    self._on_escape()
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)


class ReplayEpisode:
    def __init__(self, path: Path, demo_index: int, fallback_hz: float):
        self.path = path
        self.demo_index = demo_index
        self.actions, self.base_actions, self.rel_timestamps, self.schema_version = self._load(
            path, demo_index, fallback_hz
        )

    @property
    def frame_count(self) -> int:
        return int(self.actions.shape[0])

    @staticmethod
    def _load(path: Path, demo_index: int, fallback_hz: float):
        if not path.exists():
            raise FileNotFoundError(f"Replay file not found: {path}")

        with h5py.File(str(path), "r") as h5:
            schema_version = str(h5.attrs.get("schema_version", "1.0"))
            demo_key = f"demo_{demo_index}"
            if "data" not in h5 or demo_key not in h5["data"]:
                raise KeyError(f"Missing data/{demo_key} in {path}")

            demo_group = h5["data"][demo_key]
            if "actions" in demo_group:
                actions = np.asarray(demo_group["actions"], dtype=np.float64)
            elif "observations" in demo_group and "qpos" in demo_group["observations"]:
                actions = np.asarray(demo_group["observations"]["qpos"], dtype=np.float64)
            else:
                raise KeyError(
                    "Replay episode must contain data/demo_x/actions "
                    "or data/demo_x/observations/qpos"
                )

            if actions.ndim != 2 or actions.shape[1] != QPOS_DIM:
                raise ValueError(
                    f"Invalid replay action shape {actions.shape}, expected (N, {QPOS_DIM})"
                )

            if "actions_base" in demo_group:
                base_actions = np.asarray(demo_group["actions_base"], dtype=np.float64)
            elif "observations" in demo_group and "cmd_vel" in demo_group["observations"]:
                base_actions = np.asarray(
                    demo_group["observations"]["cmd_vel"], dtype=np.float64
                )
            else:
                base_actions = np.zeros((actions.shape[0], CMD_VEL_DIM), dtype=np.float64)

            if base_actions.ndim != 2 or base_actions.shape[1] != CMD_VEL_DIM:
                raise ValueError(
                    f"Invalid base action shape {base_actions.shape}, "
                    f"expected (N, {CMD_VEL_DIM})"
                )

            if "timestamp" in demo_group:
                timestamps = np.asarray(demo_group["timestamp"], dtype=np.float64)
            else:
                timestamps = np.arange(actions.shape[0], dtype=np.float64) / fallback_hz

        frame_count = min(actions.shape[0], base_actions.shape[0], timestamps.shape[0])
        if frame_count <= 0:
            raise ValueError("Replay episode is empty")

        actions = actions[:frame_count]
        base_actions = base_actions[:frame_count]
        timestamps = timestamps[:frame_count]

        if frame_count > 1 and np.all(np.diff(timestamps) >= 0.0):
            rel_timestamps = timestamps - timestamps[0]
        else:
            rel_timestamps = np.arange(frame_count, dtype=np.float64) / fallback_hz

        # schema >= 1.1：actions 是"实际下发命令"，直接照发，不做任何平移。
        # schema 1.0：actions 其实是实测 qpos，必须做 hands_up 锚定近似，且会残留误差。
        if _schema_at_least(schema_version, (1, 1)):
            return actions, base_actions, rel_timestamps, schema_version
        return (
            _anchor_actions_to_hands_up(actions),
            base_actions,
            rel_timestamps,
            schema_version,
        )


def _schema_at_least(version: str, minimum: tuple) -> bool:
    try:
        parts = tuple(int(p) for p in str(version).split(".")[:2])
    except ValueError:
        return False
    return parts >= minimum


class OpenArmReplayDriver(Node):
    """通过 ROS 2 话题回放 OpenArm + 底盘（夹爪走 /gripper/*/command）。"""

    def __init__(self, args):
        super().__init__("rbm_openarm_replay")
        self.args = args
        self.pub_left = self.create_publisher(
            Float64MultiArray, args.left_arm_topic, 10
        )
        self.pub_right = self.create_publisher(
            Float64MultiArray, args.right_arm_topic, 10
        )
        self.pub_cmd_vel = self.create_publisher(Twist, args.cmd_vel_topic, 10)
        self.pub_left_gripper = self.create_publisher(
            Float32, args.left_gripper_cmd_topic, 10
        )
        self.pub_right_gripper = self.create_publisher(
            Float32, args.right_gripper_cmd_topic, 10
        )
        self._state_lock = threading.Lock()
        self._measured_qpos: Optional[np.ndarray] = None
        self._has_joint_state = False
        self._last_action = np.zeros(QPOS_DIM, dtype=np.float64)
        self._last_action[LEFT_GRIP_INDEX] = HOME_GRIPPER_OPEN
        self._last_action[RIGHT_GRIP_INDEX] = HOME_GRIPPER_OPEN
        self.create_subscription(
            JointState, args.joint_states_topic, self._on_joint_state, 20
        )

    def _on_joint_state(self, msg: JointState) -> None:
        qpos = _extract_named(list(msg.name), list(msg.position), JOINT_NAMES)
        with self._state_lock:
            self._measured_qpos = qpos
            self._has_joint_state = True

    def wait_for_joints(self, timeout_s: float = 5.0) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            with self._state_lock:
                if self._has_joint_state:
                    return True
        return False

    def seed_from_measurement(self) -> bool:
        """用实测关节作为插值起点。没读到 /joint_states 时保持原命令。"""
        with self._state_lock:
            if self._measured_qpos is None:
                return False
            self._last_action = self._measured_qpos.copy()
        return True

    def _arm_error(self, target: np.ndarray) -> Optional[float]:
        with self._state_lock:
            if self._measured_qpos is None:
                return None
            measured = self._measured_qpos
        return float(np.max(np.abs(measured[ARM_JOINT_INDEXES] - target[ARM_JOINT_INDEXES])))

    def wait_for_servers(self, timeout_s: float = 5.0) -> None:
        """检查夹爪命令话题是否有订阅者（独立 gripper_cmd_node 是否在跑）。"""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self.pub_left_gripper.get_subscription_count() and self.pub_right_gripper.get_subscription_count():
                return
            rclpy.spin_once(self, timeout_sec=0.05)
        self.get_logger().warning(
            "Gripper command topic has no subscriber (%s / %s); "
            "start gripper_cmd_node or the gripper will not move."
            % (self.args.left_gripper_cmd_topic, self.args.right_gripper_cmd_topic)
        )

    def check_exclusive_command_sources(
        self, timeout_s: float = 3.0, settle_s: float = 2.0
    ) -> None:
        """拒绝与其它命令源同时运行。

        回放启动时，四个命令话题上只允许有本节点一个发布者。若 ik_teleop、
        另一个 replay 或底盘遥操作也在发命令，会让双臂抢控制、夹爪高频开合。
        """
        topics = (
            ("左臂", self.args.left_arm_topic),
            ("右臂", self.args.right_arm_topic),
            ("左夹爪", self.args.left_gripper_cmd_topic),
            ("右夹爪", self.args.right_gripper_cmd_topic),
        )
        # 先等 DDS 发现远程发布者（导航/ik_teleop）再统计，否则会漏报冲突
        settle_deadline = time.monotonic() + settle_s
        while time.monotonic() < settle_deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if all(self.count_publishers(topic) >= 1 for _, topic in topics):
                break
            rclpy.spin_once(self, timeout_sec=0.05)

        problems = []
        warnings = []
        for name, topic in topics:
            count = self.count_publishers(topic)
            if count > 1:
                problems.append(
                    "%s命令话题 %s 有 %d 个发布者（本回放 + 其它命令源）"
                    % (name, topic, count)
                )
            elif count == 0:
                warnings.append("%s命令话题 %s 未发现发布者（发现未完成或话题名不对）" % (name, topic))
        if self.args.replay_base:
            count = self.count_publishers(self.args.cmd_vel_topic)
            if count > 1:
                problems.append(
                    "/cmd_vel 有 %d 个发布者（导航/底盘遥操作在跑），回放会与它抢底盘；"
                    "请加 --no-replay-base" % count
                )
        for message in warnings:
            self.get_logger().warning(message)
        if problems:
            raise RuntimeError(
                "检测到命令源冲突，拒绝启动回放（避免抢控制/夹爪高频开合）：\n  - "
                + "\n  - ".join(problems)
            )

    def set_action(self, action: np.ndarray, base: np.ndarray) -> None:
        action = np.asarray(action, dtype=np.float64).reshape(QPOS_DIM)
        base = np.asarray(base, dtype=np.float64).reshape(CMD_VEL_DIM)
        self._last_action = action.copy()

        left = Float64MultiArray()
        left.data = [float(x) for x in action[LEFT_ARM_SLICE]]
        right = Float64MultiArray()
        right.data = [float(x) for x in action[RIGHT_ARM_SLICE]]
        self.pub_left.publish(left)
        self.pub_right.publish(right)

        grip_l = Float32()
        grip_l.data = float(np.clip(action[LEFT_GRIP_INDEX], 0.0, HOME_GRIPPER_OPEN))
        grip_r = Float32()
        grip_r.data = float(np.clip(action[RIGHT_GRIP_INDEX], 0.0, HOME_GRIPPER_OPEN))
        self.pub_left_gripper.publish(grip_l)
        self.pub_right_gripper.publish(grip_r)

        if self.args.replay_base:
            max_lin = float(self.args.max_linear_speed)
            max_ang = float(self.args.max_angular_speed)
            twist = Twist()
            twist.linear.x = float(np.clip(base[0], -max_lin, max_lin))
            twist.linear.y = float(np.clip(base[1], -max_lin, max_lin))
            twist.linear.z = float(np.clip(base[2], -max_lin, max_lin))
            twist.angular.x = float(np.clip(base[3], -max_ang, max_ang))
            twist.angular.y = float(np.clip(base[4], -max_ang, max_ang))
            twist.angular.z = float(np.clip(base[5], -max_ang, max_ang))
            self.pub_cmd_vel.publish(twist)

    def stop_base(self) -> None:
        if self.args.replay_base:
            self.pub_cmd_vel.publish(Twist())

    def hold_last_action(self) -> None:
        self.set_action(self._last_action, np.zeros(CMD_VEL_DIM))

    def hands_up_target(self) -> np.ndarray:
        target = np.zeros(QPOS_DIM, dtype=np.float64)
        target[LEFT_ARM_SLICE] = HANDS_UP_LEFT
        target[RIGHT_ARM_SLICE] = HANDS_UP_RIGHT
        target[LEFT_GRIP_INDEX] = HOME_GRIPPER_OPEN
        target[RIGHT_GRIP_INDEX] = HOME_GRIPPER_OPEN
        return target

    def transition_to(self, action: np.ndarray, duration_s: float) -> None:
        if duration_s <= 0.0:
            self.set_action(action, np.zeros(CMD_VEL_DIM))
            return
        start = self._last_action.copy()
        target = np.asarray(action, dtype=np.float64).reshape(QPOS_DIM)
        zero_base = np.zeros(CMD_VEL_DIM, dtype=np.float64)
        t0 = time.monotonic()
        while True:
            alpha = (time.monotonic() - t0) / duration_s
            if alpha >= 1.0:
                self.set_action(target, zero_base)
                break
            s = alpha * alpha * (3.0 - 2.0 * alpha)
            self.set_action((1.0 - s) * start + s * target, zero_base)
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(0.02)

    def align_to_start(self, action: np.ndarray, min_duration_s: float, label: str = "target") -> None:
        """从实测关节插值到目标姿态，并等到手臂接近该姿态。"""
        target = np.asarray(action, dtype=np.float64).reshape(QPOS_DIM)
        self.seed_from_measurement()
        err = self._arm_error(target)
        if err is not None and err < ALIGN_TOLERANCE:
            self.get_logger().info("Already at %s (max error %.3f rad)." % (label, err))
            self.set_action(target, np.zeros(CMD_VEL_DIM))
            return

        delta = float(
            np.max(np.abs(self._last_action[ARM_JOINT_INDEXES] - target[ARM_JOINT_INDEXES]))
        )
        duration = max(float(min_duration_s), delta / ALIGN_MAX_JOINT_SPEED)
        self.get_logger().info(
            "Moving to %s (%.1fs, max joint delta %.3f rad)..." % (label, duration, delta)
        )
        self.transition_to(target, duration)

        deadline = time.monotonic() + max(2.0, duration)
        last_err = err
        while time.monotonic() < deadline:
            self.set_action(target, np.zeros(CMD_VEL_DIM))
            rclpy.spin_once(self, timeout_sec=0.0)
            last_err = self._arm_error(target)
            if last_err is not None and last_err < ALIGN_TOLERANCE:
                self.get_logger().info("At %s (max error %.3f rad)." % (label, last_err))
                return
            time.sleep(0.02)
        if last_err is None:
            self.get_logger().warning(
                "No /joint_states while aligning; commanded %s anyway." % label
            )
        else:
            self.get_logger().warning(
                "%s not reached (max error %.3f rad). Replay trajectory may diverge."
                % (label, last_err)
            )


class ReplayRunner:
    def __init__(self, args, driver: OpenArmReplayDriver):
        self.args = args
        self.driver = driver
        self.logger = Logger()
        self._lock = threading.RLock()
        self._running = True
        self._playing = False
        self._frame_idx = 0
        self._start_time: Optional[float] = None
        self._pause_until: Optional[float] = None
        self._pause_started_at: Optional[float] = None
        self._actions_since_pause = 0
        self._episode = self._load_episode()
        self._keyboard = StdinKeyboard(self.toggle_playback, self.request_shutdown)

    def run(self):
        # 先做独占性检查，任何冲突都在动机械臂之前退出
        self.driver.check_exclusive_command_sources()
        self.driver.wait_for_servers()
        if not self.driver.wait_for_joints():
            self.logger.warning(
                "No /joint_states yet; alignment uses the last command, not the real arm pose."
            )
        else:
            self.driver.seed_from_measurement()
        legacy_actions = not _schema_at_least(self._episode.schema_version, (1, 1))
        if legacy_actions:
            self.logger.warning(
                "文件 schema_version=%s：其中的 actions 实为实测 qpos，回放只能做 hands_up "
                "锚定近似（实测摆幅压缩 ~0.83、末端落点偏差 ~10 cm）。建议改用 schema 1.1 数据。"
                % self._episode.schema_version
            )
        # 先停到第一帧命令；按下空格时命令不变。
        # schema 1.1：第一帧就是实际下发命令（含 hands_up/回 home 段），不做任何平移。
        # schema 1.0：第一帧已被锚定到 hands_up。
        if not self.args.skip_home and self._episode.frame_count > 0:
            self.driver.align_to_start(
                self._episode.actions[0],
                self.args.transition_duration,
                label="hands_up" if legacy_actions else "首帧命令",
            )

        self._keyboard.start()
        self.logger.info(
            "Replay loaded: file=%s demo=%s frames=%s"
            % (self._episode.path, self._episode.demo_index, self._episode.frame_count)
        )
        self.logger.info("Ready. Press SPACE to start/stop replay, ESC to quit.")

        try:
            period = 1.0 / self.args.control_hz
            while self._running:
                start = time.perf_counter()
                self._step()
                try:
                    rclpy.spin_once(self.driver, timeout_sec=0.0)
                except Exception:
                    pass
                elapsed = time.perf_counter() - start
                time.sleep(max(0.0, period - elapsed))
        finally:
            self.request_shutdown()
            self._keyboard.stop()
            self.driver.stop_base()
            if self.args.home_on_shutdown:
                self._return_home("shutdown")

    def toggle_playback(self):
        with self._lock:
            if self._playing:
                self._playing = False
                self.driver.stop_base()
                self.logger.info("Replay paused at frame %s." % self._frame_idx)
                return

            if self._frame_idx >= self._episode.frame_count:
                self._frame_idx = 0
                self._actions_since_pause = 0
            self._playing = True
            self._pause_until = None
            self._pause_started_at = None
            current_rel_time = self._episode.rel_timestamps[self._frame_idx]
            self._start_time = time.perf_counter() - current_rel_time / self.args.speed
            self.logger.info("Replay started at frame %s." % self._frame_idx)

    def request_shutdown(self):
        with self._lock:
            self._running = False
            self._playing = False
            self._pause_until = None
            self._pause_started_at = None

    def _step(self):
        self._finish_pause_if_needed()
        with self._lock:
            playing = self._playing
            frame_idx = self._frame_idx
            start_time = self._start_time
            pause_until = self._pause_until

        if not playing or start_time is None or pause_until is not None:
            # 未播放时持续发上一帧命令，避免空窗后手臂离开记录姿态。
            self.driver.hold_last_action()
            return

        elapsed = (time.perf_counter() - start_time) * self.args.speed
        rel_timestamps = self._episode.rel_timestamps
        total_frames = self._episode.frame_count

        next_idx = frame_idx
        while next_idx < total_frames and rel_timestamps[next_idx] <= elapsed:
            next_idx += 1

        if next_idx == frame_idx:
            return

        send_idx = next_idx - 1
        try:
            self.driver.set_action(
                self._episode.actions[send_idx],
                self._episode.base_actions[send_idx],
            )
        except Exception as exc:
            self.logger.error("Failed to send replay action: %s" % exc)
            with self._lock:
                self._playing = False
            return

        with self._lock:
            self._frame_idx = next_idx
            return_home = False
            if self._frame_idx >= total_frames:
                self.logger.info("Replay finished.")
                self.driver.stop_base()
                if self.args.loop:
                    self._frame_idx = 0
                    self._start_time = time.perf_counter()
                    self._playing = True
                    self._actions_since_pause = 0
                else:
                    self._playing = False
                    self._start_time = None
                    return_home = self.args.home_after_finish
            else:
                self._actions_since_pause += 1
                if self._actions_since_pause >= self.args.stop_every_actions:
                    self._actions_since_pause = 0
                    self._begin_pause_locked()

        if return_home:
            self._return_home("after finish")

    def _finish_pause_if_needed(self):
        now = time.perf_counter()
        with self._lock:
            if self._pause_until is None:
                return
            if now < self._pause_until:
                return
            pause_started_at = self._pause_started_at
            pause_until = self._pause_until
            if self._start_time is not None and pause_started_at is not None:
                self._start_time += pause_until - pause_started_at
            self._pause_until = None
            self._pause_started_at = None
            self.logger.info(
                "Replay pause finished; resuming at frame %s." % self._frame_idx
            )

    def _begin_pause_locked(self):
        if self.args.stop_every_actions <= 0 or self.args.stop_time <= 0.0:
            return
        now = time.perf_counter()
        self._pause_started_at = now
        self._pause_until = now + self.args.stop_time
        self.driver.stop_base()
        self.logger.info(
            "Replay pause for %.3fs after %s actions."
            % (self.args.stop_time, self.args.stop_every_actions)
        )

    def _return_home(self, reason: str):
        self.logger.info("Returning arms to hands_up (%s)..." % reason)
        try:
            self.driver.align_to_start(
                self.driver.hands_up_target(), self.args.home_wait, label="hands_up"
            )
            self.logger.info("Both arms returned to hands_up.")
        except Exception as exc:
            self.logger.error("Failed to return to hands_up: %s" % exc)

    def _load_episode(self) -> ReplayEpisode:
        replay_path = self._resolve_replay_file()
        return ReplayEpisode(
            path=replay_path,
            demo_index=max(0, self.args.demo_index),
            fallback_hz=self.args.fallback_hz,
        )

    def _resolve_replay_file(self) -> Path:
        if self.args.replay_hdf5_path:
            path = Path(self.args.replay_hdf5_path).expanduser()
            if path.is_absolute():
                return path
            datasets_path = Path(self.args.datasets_dir).expanduser().resolve() / path
            if datasets_path.exists():
                return datasets_path
            return (Path.cwd() / path).resolve()

        datasets_dir = Path(self.args.datasets_dir).expanduser().resolve()
        episodes = _list_episode_files(datasets_dir)
        if not episodes:
            raise FileNotFoundError(
                "No replay file found under %s. Expected files like episode_0.hdf5."
                % datasets_dir
            )
        if self.args.latest:
            return episodes[-1][1]
        return _prompt_select_episode(episodes)


def parse_args(argv=None):
    clean_argv = remove_ros_args(args=argv if argv is not None else sys.argv)
    config_parser = argparse.ArgumentParser(add_help=False)
    config_parser.add_argument("--config", default=str(DEFAULT_CONFIG_PATH))
    config_args, _ = config_parser.parse_known_args(clean_argv[1:])
    try:
        config = _load_config(config_args.config)
    except (OSError, ValueError) as exc:
        raise SystemExit(f"Failed to load config: {exc}") from exc

    paths_config = _section(config, "paths")
    topics_config = _section(config, "topics")
    replay_config = _section(config, "replay")

    parser = argparse.ArgumentParser(
        description="RBM OpenArm HDF5 replay (arms + optional base).",
        parents=[config_parser],
    )
    parser.add_argument(
        "--datasets-dir",
        default=str(_resolve_repo_path(paths_config.get("datasets_dir", "datasets"))),
    )
    parser.add_argument(
        "--replay-hdf5-path",
        default=replay_config.get(
            "dataset", replay_config.get("replay_hdf5_path", "")
        ),
        help="Explicit HDF5 path; skips interactive dataset selection when set.",
    )
    parser.add_argument(
        "--latest",
        action="store_true",
        default=bool(replay_config.get("latest", False)),
        help="Use newest episode_*.hdf5 without prompting.",
    )
    parser.add_argument(
        "--demo-index", type=int, default=replay_config.get("demo_index", 0)
    )
    parser.add_argument(
        "--control-hz", type=float, default=replay_config.get("control_hz", 50.0)
    )
    parser.add_argument(
        "--fallback-hz", type=float, default=replay_config.get("fallback_hz", 30.0)
    )
    parser.add_argument(
        "--home-wait", type=float, default=replay_config.get("home_wait", 2.5)
    )
    parser.add_argument(
        "--skip-home",
        action=argparse.BooleanOptionalAction,
        default=replay_config.get("skip_home", False),
        help="Skip the move to hands_up before playback.",
    )
    parser.add_argument(
        "--joint-states-topic",
        default=topics_config.get("joint_states", "/joint_states"),
    )
    parser.add_argument("--speed", type=float, default=replay_config.get("speed", 1.0))
    parser.add_argument(
        "--stop-every-actions",
        type=int,
        default=replay_config.get("stop_every_actions", 0),
    )
    parser.add_argument(
        "--stop-time",
        type=float,
        default=replay_config.get("stop_time", 0.5),
    )
    parser.add_argument(
        "--transition-duration",
        type=float,
        default=replay_config.get("transition_duration", 1.0),
    )
    parser.add_argument(
        "--loop",
        action=argparse.BooleanOptionalAction,
        default=replay_config.get("loop", False),
    )
    parser.add_argument(
        "--home-after-finish",
        action=argparse.BooleanOptionalAction,
        default=replay_config.get("home_after_finish", True),
    )
    parser.add_argument(
        "--home-on-shutdown",
        action=argparse.BooleanOptionalAction,
        default=replay_config.get("home_on_shutdown", True),
    )
    parser.add_argument(
        "--replay-base",
        action=argparse.BooleanOptionalAction,
        default=replay_config.get("replay_base", True),
    )
    parser.add_argument(
        "--max-linear-speed",
        type=float,
        default=replay_config.get("max_linear_speed", 0.1),
        help="Clamp |cmd_vel.linear.*| during base replay (m/s).",
    )
    parser.add_argument(
        "--max-angular-speed",
        type=float,
        default=replay_config.get("max_angular_speed", 0.2),
        help="Clamp |cmd_vel.angular.*| during base replay (rad/s).",
    )
    parser.add_argument(
        "--left-arm-topic",
        default=topics_config.get(
            "left_arm_cmd", "/left_forward_position_controller/commands"
        ),
    )
    parser.add_argument(
        "--right-arm-topic",
        default=topics_config.get(
            "right_arm_cmd", "/right_forward_position_controller/commands"
        ),
    )
    parser.add_argument(
        "--cmd-vel-topic",
        default=topics_config.get("cmd_vel", "/cmd_vel"),
    )
    parser.add_argument(
        "--left-gripper-cmd-topic",
        default=topics_config.get("left_gripper_cmd", "/gripper/left/command"),
        help="夹爪目标开口话题（Float32, m），由 gripper_cmd_node 消费",
    )
    parser.add_argument(
        "--right-gripper-cmd-topic",
        default=topics_config.get("right_gripper_cmd", "/gripper/right/command"),
        help="夹爪目标开口话题（Float32, m），由 gripper_cmd_node 消费",
    )
    args = parser.parse_args(clean_argv[1:])
    args.config = str(_resolve_config_path(args.config))
    if args.control_hz <= 0.0:
        parser.error("--control-hz must be positive")
    if args.fallback_hz <= 0.0:
        parser.error("--fallback-hz must be positive")
    if args.speed <= 0.0:
        parser.error("--speed must be positive")
    if args.max_linear_speed < 0.0:
        parser.error("--max-linear-speed must be non-negative")
    if args.max_angular_speed < 0.0:
        parser.error("--max-angular-speed must be non-negative")
    if args.stop_every_actions < 0:
        parser.error("--stop-every-actions must be non-negative")
    if args.stop_time < 0.0:
        parser.error("--stop-time must be non-negative")
    if args.transition_duration < 0.0:
        parser.error("--transition-duration must be non-negative")
    return args


def main(argv=None):
    args = parse_args(argv)
    rclpy.init(args=argv)
    driver = None
    runner = None
    try:
        driver = OpenArmReplayDriver(args)
        runner = ReplayRunner(args, driver)
        runner.run()
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        Logger().error(str(exc))
        return 1
    finally:
        if runner is not None:
            runner.request_shutdown()
        if driver is not None:
            driver.stop_base()
            driver.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
