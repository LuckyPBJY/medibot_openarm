#!/usr/bin/env python3
"""Sanity-check the EEF observation/command frames before an EEF rollout.

At a static pose it compares:
  * TF world -> openarm_*_hand_tcp        (observation frame, used by the policy)
  * FK(qpos) via placo/URDF hand_tcp      (command frame, used by the policy output)

and prints the body-frame gap. Training fitted this gap as roughly 0.22 m /
0.65 rad (per arm); after correction the dynamic residual is ~3 cm / 4 deg.
If the measured gap is near zero or the rotation is ~180 deg, the TF/URDF or
quaternion convention does not match training -- do not run the EEF policy.

Run with ROS sourced and the openarm conda env:
    python openarm_ws/scripts/policy/check_eef_frames.py
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformException, TransformListener

# Allow running directly from the repository without installing the package.
_POLICY_SRC = Path(__file__).resolve().parents[2] / "src" / "policy" / "openarm_policy_client"
if str(_POLICY_SRC) not in sys.path:
    sys.path.insert(0, str(_POLICY_SRC))

from openarm_policy_client.eef_ik import (  # noqa: E402
    OpenArmIK,
    matrix_to_quat,
    quat_to_matrix,
    quat_to_rotvec,
)
from openarm_policy_client.names import ALL_JOINT_NAMES, extract_named  # noqa: E402

EXPECTED = {
    "left": (np.array([0.2156, -0.0031, -0.0344]), np.array([0.0088, 0.6453, 0.0306])),
    "right": (np.array([0.2191, -0.0037, -0.0333]), np.array([0.0131, 0.6257, -0.0263])),
}


def _pose_from_transform(transform) -> np.ndarray:
    t = transform.transform.translation
    r = transform.transform.rotation
    return np.asarray([t.x, t.y, t.z, r.x, r.y, r.z, r.w], dtype=np.float64)


def _body_gap(obs_pose: np.ndarray, cmd_pose: np.ndarray):
    r_obs = quat_to_matrix(obs_pose[3:7])
    r_cmd = quat_to_matrix(cmd_pose[3:7])
    t_tool = r_obs.T @ (cmd_pose[:3] - obs_pose[:3])
    r_delta = r_obs.T @ r_cmd
    return t_tool, quat_to_rotvec(matrix_to_quat(r_delta))


class FrameCheck(Node):
    def __init__(self) -> None:
        super().__init__("openarm_eef_frame_check")
        self._buffer = Buffer(cache_time=Duration(seconds=10.0))
        TransformListener(self._buffer, self)
        self._qpos = None
        self.create_subscription(JointState, "/joint_states", self._on_joint, 20)
        self._ik = OpenArmIK()

    def _on_joint(self, msg: JointState) -> None:
        if msg.position:
            self._qpos = extract_named(list(msg.name), list(msg.position), ALL_JOINT_NAMES)

    def sample(self):
        if self._qpos is None:
            return None
        poses = {}
        for side in ("left", "right"):
            try:
                tf = self._buffer.lookup_transform(
                    "world", "openarm_%s_hand_tcp" % side, Time(), timeout=Duration(seconds=0.05)
                )
            except TransformException:
                return None
            poses[side] = _pose_from_transform(tf)
        fk = self._ik.fk_eef(self._qpos)
        return {
            "left": (poses["left"], fk[0:7]),
            "right": (poses["right"], fk[7:14]),
            "qpos": self._qpos.copy(),
        }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--samples", type=int, default=5)
    parser.add_argument("--timeout", type=float, default=15.0)
    args = parser.parse_args()

    rclpy.init()
    node = FrameCheck()
    collected = []
    try:
        deadline = time.monotonic() + args.timeout
        while len(collected) < args.samples:
            rclpy.spin_once(node, timeout_sec=0.1)
            sample = node.sample()
            if sample is not None:
                collected.append(sample)
            if time.monotonic() > deadline:
                break
    finally:
        node.destroy_node()
        rclpy.shutdown()

    if not collected:
        print("ERROR: no /joint_states or TF world->openarm_*_hand_tcp samples.", file=sys.stderr)
        return 1

    print("EEF frame check (%d samples)" % len(collected))
    for side in ("left", "right"):
        t_list = []
        r_list = []
        for sample in collected:
            obs_pose, cmd_pose = sample[side]
            t_tool, rotvec = _body_gap(obs_pose, cmd_pose)
            t_list.append(t_tool)
            r_list.append(rotvec)
        t_mean = np.mean(t_list, axis=0)
        r_mean = np.mean(r_list, axis=0)
        t_exp, r_exp = EXPECTED[side]
        print()
        print("[%s]" % side)
        print("  measured t_tool (m)   :", np.round(t_mean, 4).tolist())
        print("  expected t_tool (m)   :", np.round(t_exp, 4).tolist())
        print("  measured rotvec (rad) :", np.round(r_mean, 4).tolist())
        print("  expected rotvec (rad) :", np.round(r_exp, 4).tolist())
        print("  |t| = %.3f m, |rotvec| = %.3f rad" % (np.linalg.norm(t_mean), np.linalg.norm(r_mean)))
        if np.linalg.norm(t_mean) < 0.05:
            print("  WARN: gap is close to zero; TF and FK may already be in the same frame.")
        if np.linalg.norm(r_mean) > 2.0:
            print("  WARN: rotation near 180 deg; quaternion/frame convention mismatch.")
        if np.linalg.norm(t_mean) > 0.5:
            print("  WARN: gap is much larger than the training calibration (~0.22 m).")

    print()
    print("Interpretation: the policy applies this training-fitted transform to state_eef.")
    print("If the numbers above differ substantially from EXPECTED, do not run EEF closed-loop.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
