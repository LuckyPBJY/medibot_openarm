"""Placo IK for the EEF policy route.

The policy's EEF output is an absolute *command-frame* hand_tcp pose
(world, xyzw).  We solve frame tasks directly on openarm_{left,right}_hand_tcp,
which is also the frame used by data_collection's FK (commands_to_eef).
"""

from __future__ import annotations

import os
from typing import Dict, Optional, Tuple

import numpy as np
import placo

from openarm_vr_ik_teleop.urdf_utils import (
    LEFT_ARM_JOINT_NAMES,
    LEFT_ARM_Q_SLICE,
    RIGHT_ARM_JOINT_NAMES,
    RIGHT_ARM_Q_SLICE,
    build_openarm_urdf_path,
)

from .names import (
    ALL_JOINT_NAMES,
    LEFT_FINGER_Q_SLICE,
    RIGHT_FINGER_Q_SLICE,
)


def _build_robot_silently() -> placo.RobotWrapper:
    """Build the placo model without dumping its self-collision warnings."""
    urdf_path = build_openarm_urdf_path()
    saved_out, saved_err = os.dup(1), os.dup(2)
    devnull = os.open(os.devnull, os.O_WRONLY)
    try:
        os.dup2(devnull, 1)
        os.dup2(devnull, 2)
        robot = placo.RobotWrapper(urdf_path)
    finally:
        os.dup2(saved_out, 1)
        os.dup2(saved_err, 2)
        os.close(saved_out)
        os.close(saved_err)
        os.close(devnull)
        os.unlink(urdf_path)
    return robot


def _normalize_quat(q: np.ndarray) -> np.ndarray:
    q = np.asarray(q, dtype=np.float64)
    n = float(np.linalg.norm(q))
    if n < 1e-9:
        raise ValueError("zero quaternion")
    return q / n


def quat_to_matrix(quat_xyzw: np.ndarray) -> np.ndarray:
    x, y, z, w = _normalize_quat(quat_xyzw)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def matrix_to_quat(rot: np.ndarray) -> np.ndarray:
    """Rotation matrix -> xyzw quaternion (same branch logic as data_collection)."""
    m = np.asarray(rot, dtype=np.float64)[:3, :3]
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
    return _normalize_quat(np.array([qx, qy, qz, qw], dtype=np.float64))


def pose_to_matrix(pose7: np.ndarray) -> np.ndarray:
    pose7 = np.asarray(pose7, dtype=np.float64).reshape(7)
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = quat_to_matrix(pose7[3:7])
    T[:3, 3] = pose7[:3]
    return T


def matrix_to_pose(T: np.ndarray) -> np.ndarray:
    T = np.asarray(T, dtype=np.float64)
    return np.concatenate([T[:3, 3], matrix_to_quat(T[:3, :3])]).astype(np.float64)


def quat_to_rotvec(quat_xyzw: np.ndarray) -> np.ndarray:
    q = _normalize_quat(quat_xyzw)
    vec = q[:3]
    norm = float(np.linalg.norm(vec))
    if norm < 1e-9:
        return np.zeros(3, dtype=np.float64)
    angle = 2.0 * np.arctan2(norm, q[3])
    return (vec / norm) * angle


def _quat_angle_deg(q1: np.ndarray, q2: np.ndarray) -> float:
    dot = float(np.clip(abs(np.dot(_normalize_quat(q1), _normalize_quat(q2))), 0.0, 1.0))
    return float(np.degrees(2.0 * np.arccos(dot)))


class OpenArmIK:
    def __init__(
        self,
        dt: float = 1.0 / 30.0,
        *,
        max_pos_error_m: float = 0.05,
        max_rot_error_deg: float = 15.0,
        iterations: int = 10,
    ) -> None:
        self.robot = _build_robot_silently()
        self.solver = placo.KinematicsSolver(self.robot)
        self.solver.dt = float(dt)
        self.solver.mask_fbase(True)
        self.solver.add_kinetic_energy_regularization_task(1e-4)
        self.max_pos_error_m = float(max_pos_error_m)
        self.max_rot_error_deg = float(max_rot_error_deg)
        self.iterations = max(1, int(iterations))

        self.left_task = self.solver.add_frame_task(
            "openarm_left_hand_tcp",
            self.robot.get_T_world_frame("openarm_left_hand_tcp"),
        )
        self.left_task.configure("left_ee", "soft", 1.0)
        self.right_task = self.solver.add_frame_task(
            "openarm_right_hand_tcp",
            self.robot.get_T_world_frame("openarm_right_hand_tcp"),
        )
        self.right_task.configure("right_ee", "soft", 1.0)

        self.joint_limits: Dict[str, Tuple[float, float]] = {}
        for name in list(LEFT_ARM_JOINT_NAMES) + list(RIGHT_ARM_JOINT_NAMES):
            lo, hi = self.robot.get_joint_limits(name)
            self.joint_limits[name] = (float(lo), float(hi))

    # ------------------------------------------------------------- state
    def _set_joint_state(self, qpos16: np.ndarray) -> None:
        qpos16 = np.asarray(qpos16, dtype=np.float64).reshape(16)
        q = self.robot.state.q
        q[:7] = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0])
        q[LEFT_ARM_Q_SLICE] = qpos16[0:7]
        q[LEFT_FINGER_Q_SLICE] = 0.0
        q[RIGHT_ARM_Q_SLICE] = qpos16[8:15]
        q[RIGHT_FINGER_Q_SLICE] = 0.0
        self.robot.update_kinematics()

    def fk_eef(self, qpos16: np.ndarray) -> np.ndarray:
        """FK of a 16-dim joint vector -> [L xyz+quat, R xyz+quat] (xyzw)."""
        self._set_joint_state(qpos16)
        left = matrix_to_pose(self.robot.get_T_world_frame("openarm_left_hand_tcp"))
        right = matrix_to_pose(self.robot.get_T_world_frame("openarm_right_hand_tcp"))
        return np.concatenate([left, right])

    # ------------------------------------------------------------- limits
    def clamp_arms(self, action: np.ndarray, margin_rad: float = 0.0) -> np.ndarray:
        out = np.asarray(action, dtype=np.float64).reshape(16).copy()
        margin = float(margin_rad)
        for index, name in enumerate(ALL_JOINT_NAMES):
            if name not in self.joint_limits:
                continue
            lo, hi = self.joint_limits[name]
            lo += margin
            hi -= margin
            if lo > hi:
                lo, hi = hi, lo
            out[index] = float(np.clip(out[index], lo, hi))
        return out

    # ------------------------------------------------------------- solve
    def solve(
        self,
        left_pose7: np.ndarray,
        right_pose7: np.ndarray,
        seed_qpos16: np.ndarray,
    ) -> Optional[np.ndarray]:
        """Solve both arms. Returns 14 arm joints, or None on failure."""
        try:
            left_T = pose_to_matrix(left_pose7)
            right_T = pose_to_matrix(right_pose7)
        except ValueError:
            return None

        self._set_joint_state(seed_qpos16)
        self.left_task.T_world_frame = left_T
        self.right_task.T_world_frame = right_T
        self.left_task.configure("left_ee", "soft", 1.0)
        self.right_task.configure("right_ee", "soft", 1.0)

        # The VR loop feeds small per-tick targets; a policy chunk can jump
        # farther, so iterate the QP until the FK error is acceptable.
        converged = False
        for _ in range(self.iterations):
            try:
                self.solver.solve(True)
            except RuntimeError:
                return None
            self.robot.update_kinematics()
            if self._within_tolerance(left_T, right_T):
                converged = True
                break
        if not converged:
            return None

        q = np.asarray(self.robot.state.q, dtype=np.float64)
        left_q = q[LEFT_ARM_Q_SLICE].copy()
        right_q = q[RIGHT_ARM_Q_SLICE].copy()
        if not (np.all(np.isfinite(left_q)) and np.all(np.isfinite(right_q))):
            return None

        # Explicitly clamp to URDF limits; the controller also enforces them.
        for i, name in enumerate(LEFT_ARM_JOINT_NAMES):
            lo, hi = self.joint_limits[name]
            left_q[i] = float(np.clip(left_q[i], lo, hi))
        for i, name in enumerate(RIGHT_ARM_JOINT_NAMES):
            lo, hi = self.joint_limits[name]
            right_q[i] = float(np.clip(right_q[i], lo, hi))
        return np.concatenate([left_q, right_q])

    def _within_tolerance(self, left_T: np.ndarray, right_T: np.ndarray) -> bool:
        for prefix, target_T in (("left", left_T), ("right", right_T)):
            fk_T = self.robot.get_T_world_frame("openarm_%s_hand_tcp" % prefix)
            pos_err = float(np.linalg.norm(fk_T[:3, 3] - target_T[:3, 3]))
            rot_err = _quat_angle_deg(
                matrix_to_pose(fk_T)[3:7], matrix_to_pose(target_T)[3:7]
            )
            if pos_err > self.max_pos_error_m or rot_err > self.max_rot_error_deg:
                return False
        return True
