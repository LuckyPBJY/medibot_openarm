"""Publish 16-dim OpenArm commands, with the same topic semantics as replay.

The policy node never talks to the gripper ActionServer directly: it writes the
target opening to /gripper/{left,right}/command, and the existing
gripper_cmd_node performs clamping, throttling and the issued-value feedback.
"""

from __future__ import annotations

import threading
import time
from typing import Optional

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32, Float64MultiArray

from .names import (
    ALL_JOINT_NAMES,
    GRIPPER_OPEN_M,
    HANDS_UP_ACTION,
    LEFT_ARM_SLICE,
    LEFT_GRIPPER_INDEX,
    RIGHT_ARM_SLICE,
    RIGHT_GRIPPER_INDEX,
    extract_named,
)

HOME_ACTION = np.zeros(16, dtype=np.float64)
HOME_ACTION[LEFT_GRIPPER_INDEX] = GRIPPER_OPEN_M
HOME_ACTION[RIGHT_GRIPPER_INDEX] = GRIPPER_OPEN_M


class CommandSink:
    """Owns the four command publishers and the measured joint state."""

    def __init__(
        self,
        node: Node,
        *,
        joint_states_topic: str,
        left_arm_topic: str,
        right_arm_topic: str,
        left_gripper_topic: str,
        right_gripper_topic: str,
        callback_group=None,
    ) -> None:
        self._node = node
        self._joint_states_topic = joint_states_topic
        self._left_arm_topic = left_arm_topic
        self._right_arm_topic = right_arm_topic
        self._left_gripper_topic = left_gripper_topic
        self._right_gripper_topic = right_gripper_topic

        self._lock = threading.Lock()
        self._measured_qpos: Optional[np.ndarray] = None
        self._measured_time = 0.0
        self._last_action = HOME_ACTION.copy()
        self._has_seed = False

        self.pub_left = node.create_publisher(Float64MultiArray, left_arm_topic, 10)
        self.pub_right = node.create_publisher(Float64MultiArray, right_arm_topic, 10)
        self.pub_left_gripper = node.create_publisher(Float32, left_gripper_topic, 10)
        self.pub_right_gripper = node.create_publisher(Float32, right_gripper_topic, 10)
        node.create_subscription(
            JointState,
            joint_states_topic,
            self._on_joint_state,
            20,
            callback_group=callback_group,
        )
        self._warn_times: dict[str, float] = {}

    # ---------------------------------------------------------------- state
    def _on_joint_state(self, msg: JointState) -> None:
        if not msg.position:
            return
        qpos = extract_named(list(msg.name), list(msg.position), ALL_JOINT_NAMES)
        with self._lock:
            self._measured_qpos = qpos
            self._measured_time = time.monotonic()

    def wait_for_joints(self, timeout_s: float = 10.0) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self._node, timeout_sec=0.05)
            with self._lock:
                if self._measured_qpos is not None:
                    return True
        return False

    def seed_from_measurement(self) -> bool:
        with self._lock:
            if self._measured_qpos is None:
                return False
            self._last_action = self._measured_qpos.copy()
            self._last_action[LEFT_GRIPPER_INDEX] = float(
                np.clip(self._last_action[LEFT_GRIPPER_INDEX], 0.0, GRIPPER_OPEN_M)
            )
            self._last_action[RIGHT_GRIPPER_INDEX] = float(
                np.clip(self._last_action[RIGHT_GRIPPER_INDEX], 0.0, GRIPPER_OPEN_M)
            )
            self._has_seed = True
            return True

    @property
    def measured_qpos(self) -> Optional[np.ndarray]:
        with self._lock:
            return None if self._measured_qpos is None else self._measured_qpos.copy()

    @property
    def last_action(self) -> np.ndarray:
        with self._lock:
            return self._last_action.copy()

    @property
    def has_seed(self) -> bool:
        with self._lock:
            return self._has_seed

    # -------------------------------------------------------------- publish
    def set_action(self, action: np.ndarray) -> None:
        action = np.asarray(action, dtype=np.float64).reshape(16).copy()
        action[LEFT_GRIPPER_INDEX] = float(
            np.clip(action[LEFT_GRIPPER_INDEX], 0.0, GRIPPER_OPEN_M)
        )
        action[RIGHT_GRIPPER_INDEX] = float(
            np.clip(action[RIGHT_GRIPPER_INDEX], 0.0, GRIPPER_OPEN_M)
        )
        with self._lock:
            self._last_action = action.copy()
            self._has_seed = True

        left = Float64MultiArray()
        left.data = [float(x) for x in action[LEFT_ARM_SLICE]]
        right = Float64MultiArray()
        right.data = [float(x) for x in action[RIGHT_ARM_SLICE]]
        self.pub_left.publish(left)
        self.pub_right.publish(right)

        grip_l = Float32()
        grip_l.data = float(action[LEFT_GRIPPER_INDEX])
        grip_r = Float32()
        grip_r.data = float(action[RIGHT_GRIPPER_INDEX])
        self.pub_left_gripper.publish(grip_l)
        self.pub_right_gripper.publish(grip_r)

    def hold_last_action(self) -> None:
        with self._lock:
            if not self._has_seed:
                return
            action = self._last_action.copy()
        self.set_action(action)

    def move_to(
        self, target: np.ndarray, duration_s: float = 2.5, hz: float = 50.0, label: str = "target"
    ) -> bool:
        """Smoothly interpolate the 16-dim command to a target pose."""
        target = np.asarray(target, dtype=np.float64).reshape(16)
        with self._lock:
            if not self._has_seed:
                return False
            start = self._last_action.copy()
        duration_s = max(0.2, float(duration_s))
        period = 1.0 / max(1.0, hz)
        self._node.get_logger().info(
            "Moving both arms to %s (%.1fs)..." % (label, duration_s)
        )
        t0 = time.monotonic()
        while True:
            alpha = (time.monotonic() - t0) / duration_s
            if alpha >= 1.0:
                self.set_action(target)
                break
            s = alpha * alpha * (3.0 - 2.0 * alpha)
            self.set_action((1.0 - s) * start + s * target)
            time.sleep(period)
        for _ in range(5):
            self.set_action(target)
            time.sleep(0.05)
        self._node.get_logger().info("Both arms at %s." % label)
        return True

    def go_home(self, duration_s: float = 2.5, hz: float = 50.0) -> None:
        """Move both arms to the MoveIt home pose (all zero joints)."""
        self.move_to(HOME_ACTION, duration_s, hz, label="home")

    def go_hands_up(self, duration_s: float = 2.5, hz: float = 50.0) -> bool:
        """Move both arms to the data-collection / replay start pose."""
        return self.move_to(HANDS_UP_ACTION, duration_s, hz, label="hands_up")

    # ---------------------------------------------------------- preflight
    def wait_for_gripper_subscribers(self, timeout_s: float = 5.0) -> None:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if (
                self.pub_left_gripper.get_subscription_count()
                and self.pub_right_gripper.get_subscription_count()
            ):
                return
            rclpy.spin_once(self._node, timeout_sec=0.05)
        self._node.get_logger().warning(
            "Gripper command topic has no subscriber (%s / %s); start "
            "gripper_cmd_node or the gripper will not move."
            % (self._left_gripper_topic, self._right_gripper_topic)
        )

    def check_exclusive_command_sources(
        self, timeout_s: float = 3.0, settle_s: float = 2.0
    ) -> None:
        """Refuse to run with another command source on any of the four topics."""
        topics = (
            ("左臂", self._left_arm_topic),
            ("右臂", self._right_arm_topic),
            ("左夹爪", self._left_gripper_topic),
            ("右夹爪", self._right_gripper_topic),
        )
        settle_deadline = time.monotonic() + settle_s
        while time.monotonic() < settle_deadline:
            rclpy.spin_once(self._node, timeout_sec=0.05)

        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if all(self._node.count_publishers(topic) >= 1 for _, topic in topics):
                break
            rclpy.spin_once(self._node, timeout_sec=0.05)

        problems = []
        warnings = []
        for name, topic in topics:
            count = self._node.count_publishers(topic)
            if count > 1:
                problems.append(
                    "%s命令话题 %s 有 %d 个发布者（本策略节点 + 其它命令源）"
                    % (name, topic, count)
                )
            elif count == 0:
                warnings.append("%s命令话题 %s 未发现发布者" % (name, topic))
        for message in warnings:
            self._node.get_logger().warning(message)
        if problems:
            raise RuntimeError(
                "检测到命令源冲突，拒绝启动策略推理（避免抢控制器/夹爪高频开合）：\n  - "
                + "\n  - ".join(problems)
            )

    def warn_throttled(self, key: str, message: str, period: float = 2.0) -> None:
        now = time.monotonic()
        last = self._warn_times.get(key, 0.0)
        if now - last >= period:
            self._warn_times[key] = now
            self._node.get_logger().warning(message)
