#!/usr/bin/env python3
"""RBM OpenArm 数据采集：相机 + 关节 + 末端位姿 + 底盘 odom/cmd_vel。

用法（需先 source ROS / 工作空间，并启动相机、机械臂、底盘）：
  cd ~/Medibot_openarm
  source source_all.sh
  conda activate openarm   # 需 h5py / opencv
  python data_collection/data_collection.py

操作：
  右手 B 键            开始 / 停止并保存 episode_*.hdf5
  右摇杆按下（录制中）  丢弃当前 episode（不落盘）
  SPACE                键盘兜底：开始/停止并保存
  ESC                  退出
"""

from __future__ import annotations

import argparse
import json
import os
import select
import subprocess
import sys
import termios
import threading
import time
import tty
from pathlib import Path
from typing import Dict, List, Optional

import cv2
import h5py
import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, Twist
from message_filters import ApproximateTimeSynchronizer, Subscriber
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import CompressedImage, JointState, Joy
from std_msgs.msg import Float32, Float64MultiArray
from tf2_ros import Buffer, TransformException, TransformListener

SCRIPT_DIR = Path(__file__).resolve().parent
REPO_DIR = SCRIPT_DIR.parent
DEFAULT_CONFIG_PATH = SCRIPT_DIR / "config.yaml"

# actions 的列序与 ALL_JOINT_NAMES 一致：左臂 7 + 左夹爪 + 右臂 7 + 右夹爪
LEFT_ARM_SLICE = slice(0, 7)
LEFT_GRIPPER_INDEX = 7
RIGHT_ARM_SLICE = slice(8, 15)
RIGHT_GRIPPER_INDEX = 15

# 落盘自检：命令与实测在这些承重关节上的差必须显著非零，否则说明存的是 qpos 副本
LOADED_JOINTS = ("openarm_left_joint1", "openarm_left_joint4", "openarm_left_joint7",
                 "openarm_right_joint1", "openarm_right_joint4", "openarm_right_joint7")
MIN_CMD_GAP_RAD = 0.02
SCHEMA_VERSION = "1.2"
# intent 通道有效期：ik_teleop 只在有笛卡尔目标时按 50 Hz 发布
INTENT_MAX_AGE_S = 0.05
# 命令通道新鲜度门：超过该值的帧直接跳过，避免把陈旧命令当标签
CMD_MAX_AGE_S = 0.5
# 保存时按通道检查 p95（臂 80ms、夹爪 150ms；修复后实测约 20ms / 40ms）
ARM_CMD_P95_LIMIT_S = 0.08
GRIPPER_CMD_P95_LIMIT_S = 0.15
# 录制断档门：单帧间隔超过 0.5s 直接拒绝；0.25s 以上只告警
MAX_FRAME_GAP_S = 0.5
FRAME_GAP_WARN_S = 0.25
PIPELINE_VERSION = "1.3"
# 手柄事件：Joy.buttons = [A,B,X,Y,左菜单,右菜单,左摇杆按下,右摇杆按下]
JOY_BTN_B = 1
JOY_BTN_RIGHT_STICK = 7
BUTTON_DEBOUNCE_S = 0.3

LEFT_ARM_JOINTS = [
    "openarm_left_joint1",
    "openarm_left_joint2",
    "openarm_left_joint3",
    "openarm_left_joint4",
    "openarm_left_joint5",
    "openarm_left_joint6",
    "openarm_left_joint7",
]
RIGHT_ARM_JOINTS = [
    "openarm_right_joint1",
    "openarm_right_joint2",
    "openarm_right_joint3",
    "openarm_right_joint4",
    "openarm_right_joint5",
    "openarm_right_joint6",
    "openarm_right_joint7",
]
LEFT_GRIPPER_JOINT = "openarm_left_finger_joint1"
RIGHT_GRIPPER_JOINT = "openarm_right_finger_joint1"
ALL_JOINT_NAMES = LEFT_ARM_JOINTS + [LEFT_GRIPPER_JOINT] + RIGHT_ARM_JOINTS + [RIGHT_GRIPPER_JOINT]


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


def _code_revision() -> str:
    """当前代码版本：git short hash（工作区有改动时加 -dirty）。"""
    try:
        rev = subprocess.check_output(
            ["git", "-C", str(REPO_DIR), "rev-parse", "--short", "HEAD"],
            text=True, stderr=subprocess.DEVNULL,
        ).strip()
        dirty = subprocess.check_output(
            ["git", "-C", str(REPO_DIR), "status", "--porcelain"],
            text=True, stderr=subprocess.DEVNULL,
        ).strip()
        return rev + ("-dirty" if dirty else "")
    except Exception:
        return "unknown"


def _load_config(config_path: str) -> Dict:
    path = _resolve_config_path(config_path)
    if not path.exists():
        raise FileNotFoundError(f"Config file not found: {path}")
    with path.open("r", encoding="utf-8") as f:
        config = yaml.safe_load(f) or {}
    if not isinstance(config, dict):
        raise ValueError(f"Config file must contain a YAML mapping: {path}")
    return config


def _section(config: Dict, name: str) -> Dict:
    value = config.get(name, {})
    return value if isinstance(value, dict) else {}


def _extract_named(names: List[str], values: List[float], ordered: List[str]) -> np.ndarray:
    name_to_val = {n: float(v) for n, v in zip(names, values)}
    out = np.zeros(len(ordered), dtype=np.float64)
    for i, name in enumerate(ordered):
        if name in name_to_val:
            out[i] = name_to_val[name]
    return out


def _pose_from_transform(transform) -> np.ndarray:
    t = transform.transform.translation
    r = transform.transform.rotation
    return np.asarray([t.x, t.y, t.z, r.x, r.y, r.z, r.w], dtype=np.float64)


_FK_ROBOT = None


def _load_fk_robot():
    """构建正运动学用的 placo 模型（与 ik_teleop / replay 同一套 URDF）。"""
    global _FK_ROBOT
    if _FK_ROBOT is None:
        teleop_dir = REPO_DIR / "openarm_ws" / "src" / "teleop" / "openarm_vr_ik_teleop"
        if str(teleop_dir) not in sys.path:
            sys.path.insert(0, str(teleop_dir))
        try:
            import placo
            from openarm_vr_ik_teleop.urdf_utils import build_openarm_urdf_path
        except ImportError as exc:
            raise RuntimeError(
                "计算 actions_eef 需要 placo 与 openarm_vr_ik_teleop（请先激活 openarm 环境）: %s"
                % exc
            ) from exc
        urdf_path = build_openarm_urdf_path()
        try:
            # placo 装载模型时会打一大段自碰撞警告（stderr），与采集无关，这里静音
            saved_out, saved_err = os.dup(1), os.dup(2)
            devnull = os.open(os.devnull, os.O_WRONLY)
            try:
                os.dup2(devnull, 1)
                os.dup2(devnull, 2)
                _FK_ROBOT = placo.RobotWrapper(urdf_path)
            finally:
                os.dup2(saved_out, 1)
                os.dup2(saved_err, 2)
                os.close(saved_out)
                os.close(saved_err)
                os.close(devnull)
        finally:
            os.unlink(urdf_path)
    return _FK_ROBOT


def _matrix_to_pose(T: np.ndarray) -> np.ndarray:
    """4x4 齐次矩阵 → [x,y,z,qx,qy,qz,qw]（与 observations/eef 同为 xyzw）。"""
    m = np.asarray(T[:3, :3], dtype=np.float64)
    tr = float(m[0, 0] + m[1, 1] + m[2, 2])
    if tr > 0.0:
        s = np.sqrt(tr + 1.0) * 2.0
        qw, qx, qy, qz = (
            0.25 * s,
            (m[2, 1] - m[1, 2]) / s,
            (m[0, 2] - m[2, 0]) / s,
            (m[1, 0] - m[0, 1]) / s,
        )
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        qw, qx, qy, qz = (
            (m[2, 1] - m[1, 2]) / s,
            0.25 * s,
            (m[0, 1] + m[1, 0]) / s,
            (m[0, 2] + m[2, 0]) / s,
        )
    elif m[1, 1] > m[2, 2]:
        s = np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        qw, qx, qy, qz = (
            (m[0, 2] - m[2, 0]) / s,
            (m[0, 1] + m[1, 0]) / s,
            0.25 * s,
            (m[1, 2] + m[2, 1]) / s,
        )
    else:
        s = np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        qw, qx, qy, qz = (
            (m[1, 0] - m[0, 1]) / s,
            (m[0, 2] + m[2, 0]) / s,
            (m[1, 2] + m[2, 1]) / s,
            0.25 * s,
        )
    quat = np.asarray([qx, qy, qz, qw], dtype=np.float64)
    norm = float(np.linalg.norm(quat))
    if norm > 0.0:
        quat = quat / norm
    return np.concatenate([np.asarray(T[:3, 3], dtype=np.float64), quat])


def commands_to_eef(actions: np.ndarray) -> np.ndarray:
    """(N,16) 关节命令 → (N,14) 命令侧 TCP 位姿（左 xyz+quat, 右 xyz+quat）。

    与 observations/eef 同为 world 帧、xyzw 四元数，可直接相减得到 gap。
    """
    robot = _load_fk_robot()
    available = set(robot.joint_names())
    pairs = [(i, name) for i, name in enumerate(ALL_JOINT_NAMES) if name in available]
    missing = [name for i, name in enumerate(ALL_JOINT_NAMES) if name not in available]
    if missing:
        raise RuntimeError("URDF 里找不到这些关节，无法做 FK: %s" % missing)

    out = np.zeros((actions.shape[0], 14), dtype=np.float64)
    for row_index in range(actions.shape[0]):
        row = actions[row_index]
        for joint_index, name in pairs:
            robot.set_joint(name, float(row[joint_index]))
        robot.update_kinematics()
        out[row_index, 0:7] = _matrix_to_pose(robot.get_T_world_frame("openarm_left_hand_tcp"))
        out[row_index, 7:14] = _matrix_to_pose(robot.get_T_world_frame("openarm_right_hand_tcp"))
    return out


def _quat_max_angle_deg(a: np.ndarray, b: np.ndarray, offset: int) -> float:
    """位姿数组里第 offset+3..offset+7 位是四元数；返回最大相对转角（度）。

    用 |dot| 计算，对 q 与 -q 的符号差异不敏感（二者是同一姿态），
    但 wxyz/xyzw 混用会产生接近 180° 的转角，仍能被抓出来。
    """
    qa = a[:, offset + 3 : offset + 7]
    qb = b[:, offset + 3 : offset + 7]
    dot = np.clip(np.abs(np.sum(qa * qb, axis=1)), 0.0, 1.0)
    return float(np.degrees(np.max(2.0 * np.arccos(dot))))


def check_episode(
    actions: np.ndarray,
    qpos: np.ndarray,
    eef_measured: np.ndarray,
    eef_commanded: np.ndarray,
    intent: np.ndarray,
    intent_valid: np.ndarray,
    cmd_age: np.ndarray,
    frame_times: np.ndarray,
    frame_count: int,
    min_frames: int,
    joint_names: List[str],
) -> List[str]:
    """落盘前的自检。返回问题列表（空列表 = 通过）。"""
    problems: List[str] = []
    if frame_count < min_frames:
        problems.append("帧数 %d < 最小帧数 %d" % (frame_count, min_frames))
    if actions.shape != qpos.shape:
        problems.append("actions%s 与 qpos%s 形状不一致" % (actions.shape, qpos.shape))
    if not np.all(np.isfinite(actions)):
        problems.append("actions 含 NaN/Inf：命令通道有帧没数据（遥操作/命令话题没在跑？）")
    if not np.all(np.isfinite(eef_commanded)):
        problems.append("actions_eef 含 NaN/Inf")

    # 防"存了 qpos 副本冒充命令"
    for name in LOADED_JOINTS:
        if name not in joint_names:
            continue
        column = joint_names.index(name)
        gap = float(np.max(np.abs(actions[:, column] - qpos[:, column])))
        if gap < MIN_CMD_GAP_RAD:
            problems.append(
                "%s 上 |actions-qpos| 最大只有 %.3f rad（< %.2f），命令通道疑似是 qpos 副本"
                % (name, gap, MIN_CMD_GAP_RAD)
            )

    # 四元数约定：命令侧与实测侧在同一姿态附近，相对转角应远小于 90°
    # （wxyz/xyzw 混用会产生接近 180° 的差；q 与 -q 的符号差异不算错）
    if np.all(np.isfinite(eef_measured)) and len(eef_measured):
        for offset, side in ((0, "左手"), (7, "右手")):
            angle = _quat_max_angle_deg(eef_commanded, eef_measured, offset)
            if angle > 120.0:
                problems.append(
                    "%s 命令/实测姿态相对转角 %.1f° > 120°（四元数约定错乱或数据异常）"
                    % (side, angle)
                )

    for offset, side in ((0, "左手"), (7, "右手")):
        pos = eef_commanded[:, offset : offset + 3]
        if np.max(np.abs(pos)) > 2.0:
            problems.append("%s 命令位姿超出合理范围（|xyz| > 2 m）" % side)

    # intent：只在有效帧上检查（无效帧是 NaN，属正常）
    if intent is not None and intent_valid is not None and intent_valid.shape[0] == frame_count:
        for column, (offset, side) in enumerate(((0, "左手"), (7, "右手"))):
            # 只检查本侧那 7 维的有限性：另一侧无效（NaN）不应把这一侧也跳过
            mask = intent_valid[:, column] & np.all(
                np.isfinite(intent[:, offset : offset + 7]), axis=1
            )
            if not np.any(mask):
                continue
            dist = np.linalg.norm(
                intent[mask, offset : offset + 3] - eef_commanded[mask, offset : offset + 3],
                axis=1,
            )
            median_m = float(np.median(dist))
            if median_m > 0.10:
                problems.append(
                    "%s intent 与 actions_eef 中位差 %.1f cm > 10 cm：疑似漏了 link7→tcp "
                    "的 18 cm 固定偏移，或 IK 长期未收敛" % (side, median_m * 100.0)
                )
            angle = _quat_max_angle_deg(
                intent[mask], eef_commanded[mask], offset
            )
            if angle > 30.0:
                problems.append(
                    "%s intent/命令姿态相对转角 %.1f° > 30°（四元数约定错乱或 IK 未收敛）"
                    % (side, angle)
                )

    # 命令通道新鲜度：防止节点中途挂掉后把陈旧命令当标签写进数据
    if cmd_age is not None and cmd_age.shape[0] == frame_count:
        if not np.all(np.isfinite(cmd_age)):
            problems.append("cmd_age 含 NaN（有命令通道从未到达）")
        else:
            for column, label, limit in (
                (0, "左臂", ARM_CMD_P95_LIMIT_S),
                (2, "右臂", ARM_CMD_P95_LIMIT_S),
                (1, "左夹爪", GRIPPER_CMD_P95_LIMIT_S),
                (3, "右夹爪", GRIPPER_CMD_P95_LIMIT_S),
            ):
                p95 = float(np.percentile(cmd_age[:, column], 95))
                peak = float(np.max(cmd_age[:, column]))
                if p95 > limit:
                    problems.append(
                        "%s cmd_age p95 %.0f ms > %.0f ms（命令通道陈旧，可能节点中途挂了）"
                        % (label, p95 * 1000.0, limit * 1000.0)
                    )
                if peak > CMD_MAX_AGE_S:
                    problems.append(
                        "%s cmd_age 最大 %.0f ms > %.0f ms（该帧本应被跳过）"
                        % (label, peak * 1000.0, CMD_MAX_AGE_S * 1000.0)
                    )

    # 录制断档：跨过缺口时命令/实测会整体跳变，不能当连续演示
    if frame_times is not None and len(frame_times) > 1:
        dt = np.diff(np.asarray(frame_times, dtype=np.float64))
        if dt.max() > MAX_FRAME_GAP_S:
            problems.append(
                "帧间隔最大 %.2f s > %.2f s（录制断档，数据不连续）"
                % (dt.max(), MAX_FRAME_GAP_S)
            )
    return problems

class EpisodeBuffer:
    def __init__(self):
        self.reset()

    def reset(self):
        self.timestamp: List[float] = []
        self.qpos: List[np.ndarray] = []
        self.qvel: List[np.ndarray] = []
        self.eef: List[np.ndarray] = []
        self.odom: List[np.ndarray] = []
        self.cmd_vel: List[np.ndarray] = []
        # 命令侧：实际下发的关节/夹爪命令（含回 hands_up、回 home 段），与观测同形
        self.actions: List[np.ndarray] = []
        # 每帧 4 个通道（左臂/左夹爪/右臂/右夹爪）命令到达距该帧的秒数
        self.cmd_age: List[np.ndarray] = []
        # 意图层：IK 目标的 TCP 位姿（14），以及每侧是否有效 / 新鲜度
        self.intent: List[np.ndarray] = []
        self.intent_valid: List[np.ndarray] = []
        self.intent_age: List[np.ndarray] = []
        self.wall_clock_start: Optional[float] = None
        # 存的是相机 compressed 话题里已有的 JPEG 字节（不再解码成 RGB 大数组），
        # 否则每帧 4.6MB×30Hz≈138MB/s，一段几十秒的 episode 就会把内存打满。
        self.images_head: List[bytes] = []
        self.images_left: List[bytes] = []
        self.images_right: List[bytes] = []

    @property
    def frame_count(self) -> int:
        return len(self.timestamp)

    def append(
        self,
        timestamp: float,
        qpos: np.ndarray,
        qvel: np.ndarray,
        eef: np.ndarray,
        odom: np.ndarray,
        cmd_vel: np.ndarray,
        action: np.ndarray,
        cmd_age: np.ndarray,
        intent: np.ndarray,
        intent_valid: np.ndarray,
        intent_age: np.ndarray,
        head_img: bytes,
        left_img: bytes,
        right_img: bytes,
    ):
        if self.wall_clock_start is None:
            self.wall_clock_start = time.time()
        self.timestamp.append(float(timestamp))
        self.qpos.append(np.asarray(qpos, dtype=np.float64).reshape(-1).copy())
        self.qvel.append(np.asarray(qvel, dtype=np.float64).reshape(-1).copy())
        self.eef.append(np.asarray(eef, dtype=np.float64).reshape(14).copy())
        self.odom.append(np.asarray(odom, dtype=np.float64).reshape(13).copy())
        self.cmd_vel.append(np.asarray(cmd_vel, dtype=np.float64).reshape(6).copy())
        self.actions.append(np.asarray(action, dtype=np.float64).reshape(len(ALL_JOINT_NAMES)).copy())
        self.cmd_age.append(np.asarray(cmd_age, dtype=np.float64).reshape(4).copy())
        self.intent.append(np.asarray(intent, dtype=np.float64).reshape(14).copy())
        self.intent_valid.append(np.asarray(intent_valid, dtype=bool).reshape(2).copy())
        self.intent_age.append(np.asarray(intent_age, dtype=np.float64).reshape(2).copy())
        self.images_head.append(head_img)
        self.images_left.append(left_img)
        self.images_right.append(right_img)

    def save(self, output_path: Path, config: Dict):
        if self.frame_count == 0:
            raise RuntimeError("No frames to save")

        actions = np.stack(self.actions, axis=0)
        qpos = np.stack(self.qpos, axis=0)
        eef_measured = np.stack(self.eef, axis=0)
        eef_commanded = commands_to_eef(actions)
        intent = np.stack(self.intent, axis=0)
        intent_valid = np.stack(self.intent_valid, axis=0)
        intent_age = np.stack(self.intent_age, axis=0)
        cmd_age = np.stack(self.cmd_age, axis=0)
        frame_times = np.asarray(self.timestamp, dtype=np.float64)
        problems = check_episode(
            actions=actions,
            qpos=qpos,
            eef_measured=eef_measured,
            eef_commanded=eef_commanded,
            intent=intent,
            intent_valid=intent_valid,
            cmd_age=cmd_age,
            frame_times=frame_times,
            frame_count=self.frame_count,
            min_frames=int(config.get("min_episode_frames", 10)),
            joint_names=ALL_JOINT_NAMES,
        )
        if problems:
            raise RuntimeError(
                "落盘自检未通过，已拒绝保存（避免产出不可信数据）：\n  - "
                + "\n  - ".join(problems)
            )
        if not np.any(intent_valid):
            print(
                "[WARN] 本 episode 的 intent 通道全部无效：期间没有握把笛卡尔跟踪，"
                "或 /vr/*_tcp_target 发布端没工作。",
                file=sys.stderr,
            )
        if len(frame_times) > 1:
            dt = np.diff(frame_times)
            if dt.max() > FRAME_GAP_WARN_S:
                print(
                    "[WARN] 帧间隔最大 %.2f s（>%.2f s）：该 episode 存在短暂录制断档，"
                    "已通过硬门（<%.1f s），但训练时建议检查该段。"
                    % (dt.max(), FRAME_GAP_WARN_S, MAX_FRAME_GAP_S),
                    file=sys.stderr,
                )
        # 有效帧上 intent 若与 FK(命令) 几乎完全重合：可能只是静止段 IK 已收敛，
        # 也可能是 intent 通道被伪造，所以只告警、不拒存（避免误杀正常数据）。
        for column, side in ((0, "左手"), (1, "右手")):
            offset = 0 if column == 0 else 7
            mask = intent_valid[:, column] & np.all(
                np.isfinite(intent[:, offset : offset + 7]), axis=1
            )
            if not np.any(mask):
                continue
            dist = np.linalg.norm(
                intent[mask, offset : offset + 3] - eef_commanded[mask, offset : offset + 3],
                axis=1,
            )
            if float(np.median(dist)) < 1e-4:
                print(
                    "[WARN] %s intent 与 actions_eef 中位差 < 0.1 mm：可能是静止段 IK 已充分收敛，"
                    "也可能 intent 通道不是真实 IK 目标。" % side,
                    file=sys.stderr,
                )

        output_path.parent.mkdir(parents=True, exist_ok=True)
        tmp_path = output_path.with_suffix(".tmp.hdf5")

        with h5py.File(str(tmp_path), "w") as h5:
            h5.attrs["schema"] = "rbm_openarm_data_collection"
            h5.attrs["schema_version"] = SCHEMA_VERSION
            data_group = h5.create_group("data")
            demo_group = data_group.create_group("demo_0")
            obs_group = demo_group.create_group("observations")

            demo_group.create_dataset(
                "timestamp", data=np.asarray(self.timestamp, dtype=np.float64)
            )
            obs_group.create_dataset("qpos", data=qpos)
            obs_group.create_dataset("qvel", data=np.stack(self.qvel, axis=0))
            obs_group.create_dataset("eef", data=eef_measured)
            obs_group.create_dataset("odom", data=np.stack(self.odom, axis=0))
            obs_group.create_dataset("cmd_vel", data=np.stack(self.cmd_vel, axis=0))
            # 命令侧：实际下发值（控制器实际收到的关节命令 + 夹爪命令），
            # 不是观测的副本；actions_eef 是它的正运动学像，可直接与 observations/eef 相减得到 gap。
            demo_group.create_dataset("actions", data=actions)
            demo_group.create_dataset("actions_eef", data=eef_commanded)
            demo_group.create_dataset("actions_eef_intent", data=intent)
            demo_group.create_dataset("actions_eef_intent_valid", data=intent_valid)

            image_group = obs_group.create_group("images")
            self._write_compressed_images(image_group, "head", self.images_head)
            self._write_compressed_images(image_group, "left_wrist", self.images_left)
            self._write_compressed_images(image_group, "right_wrist", self.images_right)

            meta_group = h5.create_group("meta")
            meta_group.create_dataset("config", data=json.dumps(config))
            meta_group.create_dataset("num_episodes", data=1)
            meta_group.create_dataset(
                "joint_names",
                data=np.asarray(ALL_JOINT_NAMES, dtype=h5py.string_dtype()),
            )
            meta_group.create_dataset("cmd_age", data=cmd_age)
            meta_group.create_dataset("intent_age", data=intent_age)
            meta_group.create_dataset("pipeline_version", data=PIPELINE_VERSION)
            meta_group.create_dataset("code_version", data=_code_revision())
            meta_group.create_dataset(
                "wall_clock_start",
                data=float(self.wall_clock_start if self.wall_clock_start else time.time()),
            )
            meta_group.create_dataset(
                "action_sources",
                data=json.dumps(
                    {
                        "left_arm": {"topic": config.get("left_arm_cmd_topic"), "unit": "rad"},
                        "left_gripper": {
                            "topic": config.get("left_gripper_issued_topic"),
                            "unit": "m",
                            "note": "实际发出的 GripperCommand.position",
                        },
                        "right_arm": {"topic": config.get("right_arm_cmd_topic"), "unit": "rad"},
                        "right_gripper": {
                            "topic": config.get("right_gripper_issued_topic"),
                            "unit": "m",
                            "note": "实际发出的 GripperCommand.position",
                        },
                        "left_intent": {
                            "topic": config.get("left_tcp_target_topic"),
                            "unit": "m + quat xyzw",
                            "frame": "world",
                        },
                        "right_intent": {
                            "topic": config.get("right_tcp_target_topic"),
                            "unit": "m + quat xyzw",
                            "frame": "world",
                        },
                        "note": "actions = 控制器实际收到的命令；actions_eef = FK(actions) 的 hand_tcp 位姿(world, xyzw)",
                        "gripper_note": "夹爪命令 = 最近一次实际发出的 GripperCommand.position；尚未发过 goal 时按全开 0.044 m 记录",
                        "intent_note": "actions_eef_intent = IK 目标的 hand_tcp 位姿(world, xyzw)，"
                        "仅在 /vr/*_tcp_target 新鲜(<50ms)时有效；无效帧写 NaN，valid 列标 False",
                    },
                    ensure_ascii=False,
                ),
            )

        os.replace(tmp_path, output_path)

    def _write_compressed_images(self, group, name: str, images: List[bytes]):
        padded, lengths = self._pack_jpeg(images)
        group.create_dataset(
            name,
            data=padded,
            chunks=(1,) + padded.shape[1:],
            compression="lzf",
        )
        group.create_dataset(f"{name}_lengths", data=lengths)

    @staticmethod
    def _pack_jpeg(images: List[bytes]):
        """把已是 JPEG 的字节按帧打包成定长二维数组（HDF5 结构与原先一致）。"""
        if not images:
            raise RuntimeError("No images to write")
        arrays = [np.frombuffer(item, dtype=np.uint8) for item in images]
        lengths = np.asarray([a.size for a in arrays], dtype=np.int32)
        max_len = int(lengths.max())
        padded = np.zeros((len(arrays), max_len), dtype=np.uint8)
        for i, arr in enumerate(arrays):
            padded[i, : arr.size] = arr
        return padded, lengths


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


class DataCollectionNode(Node):
    def __init__(self, args):
        super().__init__("openarm_data_collection")
        self.args = args
        self.datasets_dir = Path(args.datasets_dir).expanduser().resolve()
        self.config = vars(args).copy()
        self.config["datasets_dir"] = str(self.datasets_dir)

        self.episode = EpisodeBuffer()
        self._recording = False
        self._saving = False
        self._recording_started_at = 0.0
        # 手柄按键边沿/去抖状态（右手 B、右摇杆按下）
        self._btn_prev = {"b": 0, "stick": 0}
        self._btn_last = {"b": 0.0, "stick": 0.0}
        self._shutdown_requested = False
        self._lock = threading.RLock()
        self._sync_count = 0
        self._last_image_sync = None
        self._received_count = {"head": 0, "left": 0, "right": 0}
        self._last_warning: Dict[str, float] = {}

        self._latest = {
            "qpos": np.zeros(len(ALL_JOINT_NAMES), dtype=np.float64),
            "qvel": np.zeros(len(ALL_JOINT_NAMES), dtype=np.float64),
            "odom": np.zeros(13, dtype=np.float64),
            "cmd_vel": np.zeros(6, dtype=np.float64),
            # 实际下发命令：左臂 7 + 左夹爪 + 右臂 7 + 右夹爪
            "cmd": np.full(len(ALL_JOINT_NAMES), np.nan, dtype=np.float64),
            # 4 个命令通道各自的到达时刻（perf_counter），NaN 表示该通道还没有数据
            "cmd_times": np.full(4, np.nan, dtype=np.float64),
            # 意图层：IK 目标 TCP 位姿（左 xyz+quat, 右 xyz+quat）+ 到达时刻
            "intent": np.full(14, np.nan, dtype=np.float64),
            "intent_times": np.full(2, np.nan, dtype=np.float64),
            "has_joint": False,
            "has_odom": False,
            "has_cmd": False,
        }

        self._tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self.create_subscription(JointState, args.joint_states_topic, self._on_joint, 20)
        self.create_subscription(Odometry, args.odom_topic, self._on_odom, 20)
        self.create_subscription(Twist, args.cmd_vel_topic, self._on_cmd_vel, 20)
        self.create_subscription(
            Float64MultiArray,
            args.left_arm_cmd_topic,
            lambda msg: self._on_arm_cmd(msg, "left"),
            20,
        )
        self.create_subscription(
            Float64MultiArray,
            args.right_arm_cmd_topic,
            lambda msg: self._on_arm_cmd(msg, "right"),
            20,
        )
        self.create_subscription(
            Float32,
            args.left_gripper_issued_topic,
            lambda msg: self._on_gripper_issued(msg, "left"),
            20,
        )
        self.create_subscription(
            Float32,
            args.right_gripper_issued_topic,
            lambda msg: self._on_gripper_issued(msg, "right"),
            20,
        )
        self.create_subscription(
            Joy, args.controller_input_topic, self._on_controller_input, 20
        )
        self.create_subscription(
            PoseStamped,
            args.left_tcp_target_topic,
            lambda msg: self._on_tcp_target(msg, "left"),
            20,
        )
        self.create_subscription(
            PoseStamped,
            args.right_tcp_target_topic,
            lambda msg: self._on_tcp_target(msg, "right"),
            20,
        )

        self._init_image_sync()
        self.create_timer(2.0, self._report_status)
        self.create_timer(0.1, self._check_shutdown)

        self._keyboard = StdinKeyboard(self.toggle_recording, self.request_shutdown)
        self._keyboard.start()

        self.get_logger().info(
            "Collector started. Topics: joints=%s odom=%s cmd_vel=%s ee=[%s, %s]"
            % (
                args.joint_states_topic,
                args.odom_topic,
                args.cmd_vel_topic,
                args.left_ee_frame,
                args.right_ee_frame,
            )
        )
        self.get_logger().info(
            "Controller: right B = start/save, right stick click = discard (during recording)."
        )
        self.get_logger().info("Keyboard fallback: SPACE = start/save, ESC = quit.")

    def _init_image_sync(self):
        self.get_logger().info(
            "Image topics: head=%s left=%s right=%s"
            % (
                self.args.img_head_topic,
                self.args.img_left_topic,
                self.args.img_right_topic,
            )
        )
        self.head_sub = Subscriber(
            self,
            CompressedImage,
            self.args.img_head_topic,
            qos_profile=qos_profile_sensor_data,
        )
        self.left_sub = Subscriber(
            self,
            CompressedImage,
            self.args.img_left_topic,
            qos_profile=qos_profile_sensor_data,
        )
        self.right_sub = Subscriber(
            self,
            CompressedImage,
            self.args.img_right_topic,
            qos_profile=qos_profile_sensor_data,
        )
        self.head_sub.registerCallback(lambda _msg: self._mark_received("head"))
        self.left_sub.registerCallback(lambda _msg: self._mark_received("left"))
        self.right_sub.registerCallback(lambda _msg: self._mark_received("right"))

        self.sync = ApproximateTimeSynchronizer(
            [self.head_sub, self.left_sub, self.right_sub],
            queue_size=self.args.queue_size,
            slop=self.args.sync_slop,
        )
        self.sync.registerCallback(self._on_images_synced)

    def _mark_received(self, key: str):
        self._received_count[key] += 1

    def _on_joint(self, msg: JointState):
        names = list(msg.name)
        pos = list(msg.position) if msg.position else [0.0] * len(names)
        vel = list(msg.velocity) if msg.velocity else [0.0] * len(names)
        if len(vel) < len(names):
            vel = vel + [0.0] * (len(names) - len(vel))
        with self._lock:
            self._latest["qpos"] = _extract_named(names, pos, ALL_JOINT_NAMES)
            self._latest["qvel"] = _extract_named(names, vel, ALL_JOINT_NAMES)
            self._latest["has_joint"] = True
            missing = [name for name in ALL_JOINT_NAMES if name not in names]
            if missing:
                # 不再静默补 0：缺关节必须看得见，否则会造出"恒为 0 的关节"
                self._warn_throttled(
                    "missing_joints",
                    "/joint_states 缺少关节 %s，这些列按 0 记录（数据不可信，请检查驱动）" % missing,
                )

    def _on_odom(self, msg: Odometry):
        pose = msg.pose.pose
        twist = msg.twist.twist
        value = np.asarray(
            [
                pose.position.x,
                pose.position.y,
                pose.position.z,
                pose.orientation.x,
                pose.orientation.y,
                pose.orientation.z,
                pose.orientation.w,
                twist.linear.x,
                twist.linear.y,
                twist.linear.z,
                twist.angular.x,
                twist.angular.y,
                twist.angular.z,
            ],
            dtype=np.float64,
        )
        with self._lock:
            self._latest["odom"] = value
            self._latest["has_odom"] = True

    def _on_cmd_vel(self, msg: Twist):
        value = np.asarray(
            [
                msg.linear.x,
                msg.linear.y,
                msg.linear.z,
                msg.angular.x,
                msg.angular.y,
                msg.angular.z,
            ],
            dtype=np.float64,
        )
        with self._lock:
            self._latest["cmd_vel"] = value

    def _lookup_ee(self, frame: str) -> Optional[np.ndarray]:
        try:
            transform = self._tf_buffer.lookup_transform(
                self.args.world_frame,
                frame,
                Time(),
            )
            return _pose_from_transform(transform)
        except TransformException:
            return None

    def _missing_ee_frames(self) -> List[str]:
        latest = Time()
        return [
            frame for frame in (self.args.left_ee_frame, self.args.right_ee_frame)
            if not self._tf_buffer.can_transform(self.args.world_frame, frame, latest)
        ]

    def _on_arm_cmd(self, msg: Float64MultiArray, side: str):
        if len(msg.data) != 7:
            self._warn_throttled(
                "cmd_size_%s" % side,
                "%s 臂命令话题发了 %d 个值（期望 7），已忽略该消息"
                % (side, len(msg.data)),
            )
            return
        with self._lock:
            if side == "left":
                self._latest["cmd"][LEFT_ARM_SLICE] = np.asarray(msg.data, dtype=np.float64)
                self._latest["cmd_times"][0] = float(time.perf_counter())
            else:
                self._latest["cmd"][RIGHT_ARM_SLICE] = np.asarray(msg.data, dtype=np.float64)
                self._latest["cmd_times"][2] = float(time.perf_counter())
            self._latest["has_cmd"] = bool(np.all(np.isfinite(self._latest["cmd_times"])))

    def _on_gripper_issued(self, msg: Float32, side: str):
        with self._lock:
            if side == "left":
                self._latest["cmd"][LEFT_GRIPPER_INDEX] = float(msg.data)
                self._latest["cmd_times"][1] = float(time.perf_counter())
            else:
                self._latest["cmd"][RIGHT_GRIPPER_INDEX] = float(msg.data)
                self._latest["cmd_times"][3] = float(time.perf_counter())
            self._latest["has_cmd"] = bool(np.all(np.isfinite(self._latest["cmd_times"])))

    def _on_tcp_target(self, msg: PoseStamped, side: str):
        """IK 目标（hand_tcp, world, xyzw）。只在握把跟踪期间由 ik_teleop 发布。"""
        p = msg.pose.position
        q = msg.pose.orientation
        value = np.asarray([p.x, p.y, p.z, q.x, q.y, q.z, q.w], dtype=np.float64)
        with self._lock:
            offset = 0 if side == "left" else 7
            self._latest["intent"][offset : offset + 7] = value
            self._latest["intent_times"][0 if side == "left" else 1] = float(
                time.perf_counter()
            )

    def _on_controller_input(self, msg: Joy):
        """右手 B：开始 / 停止并保存；右摇杆按下（录制中）：丢弃当前 episode。

        按键是 60Hz 的 0/1，做上升沿 + 300ms 去抖；动作放到工作线程，
        避免保存（FK + 写 HDF5）阻塞 ROS 执行器。
        """
        if len(msg.buttons) <= JOY_BTN_RIGHT_STICK:
            return
        b = int(msg.buttons[JOY_BTN_B])
        stick = int(msg.buttons[JOY_BTN_RIGHT_STICK])
        now = time.monotonic()
        # 先处理摇杆：同一条消息里 B 和摇杆同时按下时，不会把刚开始的录制丢掉
        if stick and not self._btn_prev["stick"] and now - self._btn_last["stick"] > BUTTON_DEBOUNCE_S:
            self._btn_last["stick"] = now
            threading.Thread(target=self._discard_from_controller, daemon=True).start()
        if b and not self._btn_prev["b"] and now - self._btn_last["b"] > BUTTON_DEBOUNCE_S:
            self._btn_last["b"] = now
            threading.Thread(target=self._toggle_from_controller, daemon=True).start()
        self._btn_prev["b"] = b
        self._btn_prev["stick"] = stick

    def _toggle_from_controller(self):
        with self._lock:
            if self._saving:
                self.get_logger().warning("Controller B ignored: still saving.")
                return
            recording = self._recording
        if recording:
            self.get_logger().info("Controller B: stop & save.")
            self.stop_recording(save=True)
        else:
            self.toggle_recording()

    def _discard_from_controller(self):
        with self._lock:
            recording = self._recording
            started = self._recording_started_at
        if not recording:
            return
        if time.monotonic() - started < 0.5:
            self.get_logger().warning("Controller stick ignored: recording just started.")
            return
        frames = self.episode.frame_count
        self.get_logger().warning(
            "Controller stick: discard current episode (frames=%d)." % frames
        )
        self.stop_recording(save=False)

    def _warn_throttled(self, key: str, message: str, period: float = 2.0):
        now = time.perf_counter()
        last = self._last_warning.get(key, 0.0)
        if now - last >= period:
            self._last_warning[key] = now
            self.get_logger().warning(message)

    @staticmethod
    def _find_unity_demo_pids() -> List[int]:
        pids: List[int] = []
        for entry in os.listdir("/proc"):
            if not entry.isdigit():
                continue
            try:
                with open("/proc/%s/cmdline" % entry, "rb") as fh:
                    cmdline = fh.read().decode("utf-8", "replace")
            except OSError:
                continue
            if "RobotLinuxDemo" in cmdline:
                pids.append(int(entry))
        return pids

    def _on_images_synced(
        self,
        head_msg: CompressedImage,
        left_msg: CompressedImage,
        right_msg: CompressedImage,
    ):
        now = float(time.perf_counter())
        with self._lock:
            self._sync_count += 1
            if head_msg.data and left_msg.data and right_msg.data:
                self._last_image_sync = now
            recording = self._recording
            state = {k: (v.copy() if isinstance(v, np.ndarray) else v) for k, v in self._latest.items()}

        if not recording:
            return

        if not state["has_joint"] or not state["has_cmd"]:
            self._warn_throttled(
                "missing_state",
                "缺少关节状态或命令通道，跳过该帧 (has_joint=%s has_cmd=%s has_odom=%s)。"
                "命令通道没数据通常意味着遥操作/ik_teleop 没在跑，或夹爪命令未发布。"
                % (state["has_joint"], state["has_cmd"], state["has_odom"]),
            )
            return

        # 命令新鲜度：has_cmd 只会置真、不会自动失效，这里用 age 做真正的门
        cmd_age = now - state["cmd_times"]
        if not np.all(np.isfinite(cmd_age)) or float(np.nanmax(cmd_age)) > CMD_MAX_AGE_S:
            self._warn_throttled(
                "stale_cmd",
                "命令通道陈旧（最大 %.2f s），跳过该帧；检查 ik_teleop / gripper_cmd_node 是否在运行"
                % float(np.nanmax(cmd_age)),
            )
            return

        # eef 与命令都在同一帧回调里取，避免各模态各按自己的节拍快照造成错位
        left_eef = self._lookup_ee(self.args.left_ee_frame)
        right_eef = self._lookup_ee(self.args.right_ee_frame)
        if left_eef is None or right_eef is None:
            missing_frames = [
                frame for frame, pose in (
                    (self.args.left_ee_frame, left_eef),
                    (self.args.right_ee_frame, right_eef),
                ) if pose is None
            ]
            self._warn_throttled(
                "missing_eef",
                "缺少末端 TF %s → [%s]，跳过该帧。请检查 robot_state_publisher。"
                % (self.args.world_frame, ", ".join(missing_frames)),
            )
            return

        try:
            # 直接保存 compressed 话题的 JPEG 字节：不解码、不重编码，内存/CPU 都省。
            head_img = bytes(head_msg.data)
            left_img = bytes(left_msg.data)
            right_img = bytes(right_msg.data)
            if not head_img or not left_img or not right_img:
                raise RuntimeError("Empty compressed image data")
            eef = np.concatenate([left_eef, right_eef])
            # intent：只有发布端在该帧 50ms 内发过才算有效；无效侧写 NaN，并如实标 False
            intent_age = now - state["intent_times"]
            intent_valid = np.isfinite(intent_age) & (intent_age < INTENT_MAX_AGE_S)
            intent = state["intent"].copy()
            for column, offset in ((0, 0), (1, 7)):
                if not intent_valid[column]:
                    intent[offset : offset + 7] = np.nan
            with self._lock:
                if not self._recording:
                    return
                self.episode.append(
                    timestamp=now,
                    qpos=state["qpos"],
                    qvel=state["qvel"],
                    eef=eef,
                    odom=state["odom"],
                    cmd_vel=state["cmd_vel"],
                    action=state["cmd"],
                    cmd_age=cmd_age,
                    intent=intent,
                    intent_valid=intent_valid,
                    intent_age=intent_age,
                    head_img=head_img,
                    left_img=left_img,
                    right_img=right_img,
                )
                frames = self.episode.frame_count
            if frames % 30 == 0:
                self.get_logger().info(f"episode_frames={frames}")
        except Exception as exc:
            self.get_logger().error(f"Failed to record synced frame: {exc}")

    @staticmethod
    def _decode_compressed_image(msg: CompressedImage) -> np.ndarray:
        data = np.frombuffer(msg.data, dtype=np.uint8)
        bgr = cv2.imdecode(data, cv2.IMREAD_COLOR)
        if bgr is None:
            raise RuntimeError("Compressed image decode failed")
        return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)

    def toggle_recording(self):
        with self._lock:
            if self._saving:
                self.get_logger().warning("Still saving; please wait.")
                return
            if not self._recording:
                if not self._images_ready(time.perf_counter()):
                    self.get_logger().warning(
                        "三路相机近期没有同步图像，录制未开始。"
                        "各路累计收帧 head=%d left=%d right=%d。"
                        % (
                            self._received_count["head"],
                            self._received_count["left"],
                            self._received_count["right"],
                        )
                    )
                    return
                missing_frames = self._missing_ee_frames()
                if missing_frames:
                    self.get_logger().warning(
                        "缺少末端 TF %s → [%s]，录制未开始。请检查 robot_state_publisher。"
                        % (self.args.world_frame, ", ".join(missing_frames))
                    )
                    return
                self.episode.reset()
                self._recording = True
                self._recording_started_at = time.monotonic()
                self.get_logger().info("Data collection started.")
                return
        self.stop_recording(save=True)

    def _images_ready(self, now: float) -> bool:
        return self._last_image_sync is not None and now - self._last_image_sync < 1.0

    def stop_recording(self, save: bool):
        with self._lock:
            if not self._recording:
                return
            self._recording = False
            frames = self.episode.frame_count

        self.get_logger().info(f"Data collection stopped, frames={frames}.")
        if save and frames > 0:
            self._save_current_episode()
        elif frames == 0:
            self.get_logger().warning("Episode discarded because it has no frames.")

    def _save_current_episode(self):
        with self._lock:
            self._saving = True
        try:
            output_path = self._next_episode_path()
            self.get_logger().info(f"Saving episode to {output_path}")
            self.episode.save(output_path, self.config)
            self.get_logger().info(f"Saved episode to {output_path}")
        except Exception as exc:
            self.get_logger().error(f"Failed to save episode: {exc}")
        finally:
            with self._lock:
                self._saving = False
                # 保存后立刻释放这一段的图像缓冲，避免内存常驻到下一段录制才开始回收。
                self.episode.reset()

    def _next_episode_path(self) -> Path:
        self.datasets_dir.mkdir(parents=True, exist_ok=True)
        max_index = -1
        for path in self.datasets_dir.glob("episode_*.hdf5"):
            if path.suffixes == [".tmp", ".hdf5"]:
                continue
            try:
                max_index = max(max_index, int(path.stem.split("_", 1)[1]))
            except (IndexError, ValueError):
                continue
        return self.datasets_dir / f"episode_{max_index + 1}.hdf5"

    def _report_status(self):
        unity_pids = self._find_unity_demo_pids()
        if unity_pids:
            self._warn_throttled(
                "unity_demo",
                "检测到 RobotLinuxDemo（Unity 3D 演示）在运行（pid=%s）。它用 llvmpipe 软件渲染、"
                "约占 12 个 CPU 核，会让腕部 D405 每秒丢约 1 帧，三路同步从 30Hz 掉到 25–27Hz。"
                "采集前请关闭它：VR 遥操作只需要 RoboticsServiceProcess，不需要这个 3D 窗口。"
                % unity_pids,
                period=30.0,
            )
        with self._lock:
            recording = self._recording
            now = time.perf_counter()
            images_ready = self._images_ready(now)
            frames = self.episode.frame_count
            has_joint = self._latest["has_joint"]
            has_odom = self._latest["has_odom"]
            has_cmd = self._latest["has_cmd"]
            cmd_times = self._latest["cmd_times"].copy()
            intent_times = self._latest["intent_times"].copy()
        missing_frames = self._missing_ee_frames()
        status = "ready"
        if not images_ready:
            status = "waiting_for_images"
        elif missing_frames:
            status = "waiting_for_tf"
        if recording:
            status = "recording"
        if np.all(np.isfinite(cmd_times)):
            age = np.maximum(0.0, now - cmd_times)
            cmd_text = "%.3f/%.3f/%.3f/%.3f" % tuple(age)
        else:
            cmd_text = "无数据"
        if np.all(np.isfinite(intent_times)):
            ia = np.maximum(0.0, now - intent_times)
            intent_text = "%.3f/%.3f" % tuple(ia)
        elif np.any(np.isfinite(intent_times)):
            intent_text = "仅单侧"
        else:
            intent_text = "无数据"
        self.get_logger().info(
            "Status=%s frames=%s synced=%s recv=h:%s/l:%s/r:%s "
            "joint=%s odom=%s cmd=%s tf=%s cmd_age(L臂/L夹/R臂/R夹)=%s "
            "intent_age(L/R)=%s（大或“无数据”表示当前没有握把跟踪）"
            % (
                status,
                frames,
                self._sync_count,
                self._received_count["head"],
                self._received_count["left"],
                self._received_count["right"],
                has_joint,
                has_odom,
                has_cmd,
                "missing:" + ",".join(missing_frames) if missing_frames else "ready",
                cmd_text,
                intent_text,
            )
        )

    def request_shutdown(self):
        self._shutdown_requested = True

    def _check_shutdown(self):
        if self._shutdown_requested and rclpy.ok():
            rclpy.shutdown()

    def close(self):
        self._keyboard.stop()
        self.stop_recording(save=True)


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
    camera_config = _section(config, "camera")
    collection_config = _section(config, "collection")

    parser = argparse.ArgumentParser(
        description="RBM OpenArm data collection (cameras + arms + base).",
        parents=[config_parser],
    )
    parser.add_argument(
        "--datasets-dir",
        default=str(_resolve_repo_path(paths_config.get("datasets_dir", "datasets"))),
    )
    parser.add_argument(
        "--joint-states-topic",
        default=topics_config.get("joint_states", "/joint_states"),
    )
    parser.add_argument("--odom-topic", default=topics_config.get("odom", "/odom"))
    parser.add_argument("--cmd-vel-topic", default=topics_config.get("cmd_vel", "/cmd_vel"))
    parser.add_argument(
        "--left-arm-cmd-topic",
        default=topics_config.get(
            "left_arm_cmd", "/left_forward_position_controller/commands"
        ),
        help="左臂实际下发的关节命令（Float64MultiArray, 7 维）",
    )
    parser.add_argument(
        "--right-arm-cmd-topic",
        default=topics_config.get(
            "right_arm_cmd", "/right_forward_position_controller/commands"
        ),
        help="右臂实际下发的关节命令（Float64MultiArray, 7 维）",
    )
    parser.add_argument(
        "--left-gripper-issued-topic",
        default=topics_config.get("left_gripper_issued", "/gripper/left/issued"),
        help="左夹爪实际下发的开合量（Float32, m，由 gripper_cmd_node 发布）",
    )
    parser.add_argument(
        "--right-gripper-issued-topic",
        default=topics_config.get("right_gripper_issued", "/gripper/right/issued"),
        help="右夹爪实际下发的开合量（Float32, m，由 gripper_cmd_node 发布）",
    )
    parser.add_argument(
        "--controller-input-topic",
        default=topics_config.get("controller_input", "/vr/controller_input"),
        help="手柄输入（sensor_msgs/Joy）：右手 B 开始/保存，右摇杆按下丢弃",
    )
    parser.add_argument(
        "--left-tcp-target-topic",
        default=topics_config.get("left_tcp_target", "/vr/left_tcp_target"),
        help="左臂 IK 目标 TCP 位姿（PoseStamped, world, xyzw；仅握把跟踪时发布）",
    )
    parser.add_argument(
        "--right-tcp-target-topic",
        default=topics_config.get("right_tcp_target", "/vr/right_tcp_target"),
        help="右臂 IK 目标 TCP 位姿（PoseStamped, world, xyzw；仅握把跟踪时发布）",
    )
    parser.add_argument(
        "--left-ee-frame",
        default=topics_config.get("left_ee_frame", "openarm_left_hand_tcp"),
    )
    parser.add_argument(
        "--right-ee-frame",
        default=topics_config.get("right_ee_frame", "openarm_right_hand_tcp"),
    )
    parser.add_argument(
        "--world-frame",
        default=topics_config.get("world_frame", "world"),
    )
    parser.add_argument(
        "--img-head-topic",
        default=camera_config.get(
            "head_topic", "/camera/camera_h/color/image_rect_raw/compressed"
        ),
    )
    parser.add_argument(
        "--img-left-topic",
        default=camera_config.get(
            "left_topic", "/camera/camera_l/color/image_rect_raw/compressed"
        ),
    )
    parser.add_argument(
        "--img-right-topic",
        default=camera_config.get(
            "right_topic", "/camera/camera_r/color/image_rect_raw/compressed"
        ),
    )
    parser.add_argument(
        "--control-hz",
        type=float,
        default=collection_config.get("control_hz", 30.0),
        help="保留字段；帧率由相机配对决定，不由此值决定",
    )
    parser.add_argument(
        "--queue-size", type=int, default=collection_config.get("queue_size", 10)
    )
    parser.add_argument(
        "--sync-slop", type=float, default=collection_config.get("sync_slop", 0.05)
    )
    parser.add_argument(
        "--min-episode-frames",
        type=int,
        default=collection_config.get("min_episode_frames", 10),
        help="少于该帧数的 episode 直接丢弃，不落盘",
    )
    args = parser.parse_args(clean_argv[1:])
    args.config = str(_resolve_config_path(args.config))
    if args.control_hz <= 0.0:
        parser.error("--control-hz must be positive")
    if args.queue_size <= 0:
        parser.error("--queue-size must be positive")
    if args.sync_slop < 0.0:
        parser.error("--sync-slop must be non-negative")
    return args


def main(argv=None):
    args = parse_args(argv)
    rclpy.init(args=argv)
    node = None
    try:
        node = DataCollectionNode(args)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main(sys.argv)
