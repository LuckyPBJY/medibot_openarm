#!/usr/bin/env python3
"""OpenArm pi0.5 policy client (joint and EEF routes).

Run in the conda ``openarm`` environment with ROS 2 Humble sourced:

    python -m openarm_policy_client.policy_client_node \
        --ros-args -p mode:=joint -p config_path:=/path/to/data_collection/config.yaml

Safety:
  * refuses to start if another publisher owns the four command topics;
  * publishes only after the measured joint state is available;
  * ``dry_run:=true`` computes (and for EEF, solves IK) but never publishes
    policy actions - it keeps holding the seeded measured pose;
  * joint/Eef actions are clamped, slew-limited and watchdog-protected.
"""

from __future__ import annotations

import os
import signal
import sys
import threading
import time
from collections import deque
from pathlib import Path
from typing import Optional

import numpy as np
import rclpy
import yaml
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import SetBool, Trigger

from .command_sink import HOME_ACTION, CommandSink
from .eef_ik import OpenArmIK
from .inference_worker import InferenceWorker
from .names import (
    ARM_JOINT_INDEXES,
    GRIPPER_INDEXES,
    GRIPPER_OPEN_M,
    HANDS_UP_ACTION,
    PROMPT,
)
from .observations import ObservationBuilder

DEFAULT_TOPICS = {
    "joint_states": "/joint_states",
    "left_arm_cmd": "/left_forward_position_controller/commands",
    "right_arm_cmd": "/right_forward_position_controller/commands",
    "left_gripper_cmd": "/gripper/left/command",
    "right_gripper_cmd": "/gripper/right/command",
}
DEFAULT_CAMERAS = {
    "head": "/camera/camera_h/color/image_rect_raw/compressed",
    "left_wrist": "/camera/camera_l/color/image_rect_raw/compressed",
    "right_wrist": "/camera/camera_r/color/image_rect_raw/compressed",
}


def _load_yaml(path: str) -> dict:
    if not path:
        return {}
    p = Path(path).expanduser()
    if not p.exists():
        return {}
    with p.open("r", encoding="utf-8") as fh:
        data = yaml.safe_load(fh) or {}
    return data if isinstance(data, dict) else {}


def _env_config_path() -> str:
    root = os.environ.get("MEDIBOT_OPENARM_ROOT", "")
    if not root:
        return ""
    candidate = Path(root) / "data_collection" / "config.yaml"
    return str(candidate) if candidate.exists() else ""


def _quat_angle_rad(q1: np.ndarray, q2: np.ndarray) -> float:
    q1 = np.asarray(q1, dtype=np.float64)
    q2 = np.asarray(q2, dtype=np.float64)
    q1 = q1 / max(1e-9, float(np.linalg.norm(q1)))
    q2 = q2 / max(1e-9, float(np.linalg.norm(q2)))
    return float(2.0 * np.arccos(np.clip(abs(float(np.dot(q1, q2))), 0.0, 1.0)))


class PolicyClientNode(Node):
    def __init__(self) -> None:
        super().__init__("openarm_policy_client")
        # Keep image decoding/joint callbacks away from the 30 Hz control timer.
        self._sensor_cb_group = MutuallyExclusiveCallbackGroup()
        self._control_cb_group = MutuallyExclusiveCallbackGroup()
        self._service_cb_group = MutuallyExclusiveCallbackGroup()
        self._home_flag = Path("/tmp/rbm-openarm-policy-home-%d" % os.getuid())
        self._home_flag.unlink(missing_ok=True)
        self._buffer: deque = deque()
        self._enabled = False
        self._shutdown_requested = False
        self._tick = 0
        self._last_ee_target: Optional[np.ndarray] = None
        self._dry_action: Optional[np.ndarray] = None
        self._control_timer = None
        self._worker: Optional[InferenceWorker] = None
        self._home_done = False
        self._stopped = False
        self._last_status_tick = 0

        # config_path is needed before declaring all other parameters.
        config_path = self._param("config_path", _env_config_path())
        self._config = _load_yaml(config_path)
        if config_path and not self._config:
            self.get_logger().warning("Config file not readable: %s" % config_path)

        topics = self._config.get("topics", {}) if isinstance(self._config.get("topics"), dict) else {}
        cameras = self._config.get("camera", {}) if isinstance(self._config.get("camera"), dict) else {}
        policy_cfg = self._config.get("policy", {}) if isinstance(self._config.get("policy"), dict) else {}

        self._mode = str(self._param("mode", str(policy_cfg.get("mode", "joint")))).lower()
        if self._mode not in ("joint", "eef"):
            raise ValueError("mode must be 'joint' or 'eef', got %r" % self._mode)

        self._dry_run = bool(self._param("dry_run", False))
        self._auto_enable = bool(self._param("auto_enable", False))
        self._keyboard_enabled = bool(self._param("keyboard", True))
        self._control_hz = float(self._param("control_hz", float(policy_cfg.get("control_hz", 30.0))))
        self._action_horizon = int(self._param("action_horizon", int(policy_cfg.get("action_horizon", 30))))
        self._prefetch_actions = int(
            self._param("prefetch_actions", int(policy_cfg.get("prefetch_actions", 12)))
        )
        self._chunk_max_age_s = float(
            self._param("chunk_max_age_s", float(policy_cfg.get("chunk_max_age_s", 1.0)))
        )
        self._obs_max_age_s = float(
            self._param("obs_max_age_s", float(policy_cfg.get("obs_max_age_s", 0.5)))
        )
        self._watchdog_timeout_s = float(
            self._param("watchdog_timeout_s", float(policy_cfg.get("watchdog_timeout_s", 1.5)))
        )
        self._max_joint_vel = float(
            self._param("max_joint_vel_rad_s", float(policy_cfg.get("max_joint_vel_rad_s", 1.5)))
        )
        self._joint_margin = float(
            self._param("joint_limit_margin_rad", float(policy_cfg.get("joint_limit_margin_rad", 0.02)))
        )
        self._max_target_jump_m = float(
            self._param("max_target_jump_m", float(policy_cfg.get("max_target_jump_m", 0.30)))
        )
        self._max_target_rot_rad = float(
            self._param("max_target_rot_rad", float(policy_cfg.get("max_target_rot_rad", 1.0)))
        )
        self._home_duration_s = float(
            self._param("home_duration_s", float(policy_cfg.get("home_duration_s", 2.5)))
        )
        self._home_on_shutdown = bool(
            self._param("home_on_shutdown", bool(policy_cfg.get("home_on_shutdown", True)))
        )
        self._start_pose = str(
            self._param("start_pose", str(policy_cfg.get("start_pose", "hands_up")))
        ).lower()
        if self._start_pose not in ("hands_up", "current"):
            raise ValueError("start_pose must be 'hands_up' or 'current'")
        self._shutdown_pose = str(
            self._param("shutdown_pose", str(policy_cfg.get("shutdown_pose", "hands_up")))
        ).lower()
        if self._shutdown_pose not in ("hands_up", "home", "none"):
            raise ValueError("shutdown_pose must be 'hands_up', 'home' or 'none'")
        self._hands_up_duration_s = float(
            self._param(
                "hands_up_duration_s",
                float(policy_cfg.get("hands_up_duration_s", 2.5)),
            )
        )
        self._hands_up_settle_s = float(
            self._param("hands_up_settle_s", float(policy_cfg.get("hands_up_settle_s", 1.0)))
        )
        self._hands_up_tolerance = float(
            self._param(
                "hands_up_measured_tolerance_rad",
                float(policy_cfg.get("hands_up_measured_tolerance_rad", 0.20)),
            )
        )
        self._hands_up_ref: Optional[np.ndarray] = None
        self._resetting = False
        self._log_every_n = max(1, int(self._param("log_every_n", 30)))
        self._image_size = int(self._param("image_size", 224))
        self._prompt = str(self._param("prompt", str(policy_cfg.get("prompt", PROMPT))))
        self._server_host = str(
            self._param("server_host", str(policy_cfg.get("server_host", "127.0.0.1")))
        )
        self._server_port = int(
            self._param("server_port", int(policy_cfg.get("server_port", 8000)))
        )
        self._sync_slop = float(
            self._param("sync_slop", float(policy_cfg.get("sync_slop", 0.05)))
        )

        joint_states_topic = str(
            self._param("joint_states_topic", str(topics.get("joint_states", DEFAULT_TOPICS["joint_states"])))
        )
        left_arm_topic = str(
            self._param("left_arm_cmd_topic", str(topics.get("left_arm_cmd", DEFAULT_TOPICS["left_arm_cmd"])))
        )
        right_arm_topic = str(
            self._param("right_arm_cmd_topic", str(topics.get("right_arm_cmd", DEFAULT_TOPICS["right_arm_cmd"])))
        )
        left_gripper_topic = str(
            self._param(
                "left_gripper_cmd_topic",
                str(topics.get("left_gripper_cmd", DEFAULT_TOPICS["left_gripper_cmd"])),
            )
        )
        right_gripper_topic = str(
            self._param(
                "right_gripper_cmd_topic",
                str(topics.get("right_gripper_cmd", DEFAULT_TOPICS["right_gripper_cmd"])),
            )
        )
        image_topics = {
            "head": str(
                self._param(
                    "img_head_topic", str(cameras.get("head_topic", DEFAULT_CAMERAS["head"]))
                )
            ),
            "left_wrist": str(
                self._param(
                    "img_left_wrist_topic",
                    str(cameras.get("left_topic", DEFAULT_CAMERAS["left_wrist"])),
                )
            ),
            "right_wrist": str(
                self._param(
                    "img_right_wrist_topic",
                    str(cameras.get("right_topic", DEFAULT_CAMERAS["right_wrist"])),
                )
            ),
        }
        self._world_frame = str(self._param("world_frame", str(topics.get("world_frame", "world"))))
        self._left_ee_frame = str(
            self._param("left_ee_frame", str(topics.get("left_ee_frame", "openarm_left_hand_tcp")))
        )
        self._right_ee_frame = str(
            self._param("right_ee_frame", str(topics.get("right_ee_frame", "openarm_right_hand_tcp")))
        )

        self.sink = CommandSink(
            self,
            joint_states_topic=joint_states_topic,
            left_arm_topic=left_arm_topic,
            right_arm_topic=right_arm_topic,
            left_gripper_topic=left_gripper_topic,
            right_gripper_topic=right_gripper_topic,
            callback_group=self._sensor_cb_group,
        )
        self.obs = ObservationBuilder(
            self,
            mode=self._mode,
            joint_states_topic=joint_states_topic,
            image_topics=image_topics,
            world_frame=self._world_frame,
            left_ee_frame=self._left_ee_frame,
            right_ee_frame=self._right_ee_frame,
            image_size=self._image_size,
            prompt=self._prompt,
            sync_slop=self._sync_slop,
            obs_max_age_s=self._obs_max_age_s,
            callback_group=self._sensor_cb_group,
        )
        self.worker = InferenceWorker(
            host=self._server_host,
            port=self._server_port,
            obs_builder=self.obs,
            logger=self.get_logger(),
            obs_max_age_s=self._obs_max_age_s,
        )
        self.ik = OpenArmIK(
            dt=1.0 / max(1.0, self._control_hz),
            max_pos_error_m=float(
                self._param("max_ik_pos_error_m", 0.05)
            ),
            max_rot_error_deg=float(
                self._param("max_ik_rot_error_deg", 15.0)
            ),
        )

        self.create_service(
            SetBool, "~/enable", self._on_enable, callback_group=self._service_cb_group
        )
        self.create_service(
            Trigger,
            "~/reset_episode",
            self._on_reset_episode,
            callback_group=self._service_cb_group,
        )
        self.create_service(
            Trigger,
            "~/start_episode",
            self._on_start_episode,
            callback_group=self._service_cb_group,
        )
        self.create_timer(0.2, self._shutdown_check, callback_group=self._control_cb_group)

        self.get_logger().info(
            "policy client: mode=%s server=%s:%d dry_run=%s auto_enable=%s"
            % (self._mode, self._server_host, self._server_port, self._dry_run, self._auto_enable)
        )
        self.get_logger().info(
            "joint limit sample left1=%s left4=%s right7=%s"
            % (
                self.ik.joint_limits.get("openarm_left_joint1"),
                self.ik.joint_limits.get("openarm_left_joint4"),
                self.ik.joint_limits.get("openarm_right_joint7"),
            )
        )
        if self._keyboard_enabled and sys.stdin.isatty():
            threading.Thread(target=self._keyboard_loop, name="policy-keyboard", daemon=True).start()

    # ----------------------------------------------------------- parameters
    def _param(self, name: str, default):
        if not self.has_parameter(name):
            self.declare_parameter(name, default)
        return self.get_parameter(name).value

    # ------------------------------------------------------------- startup
    def startup(self) -> None:
        self.get_logger().info(
            "Startup: checking exclusive command sources and gpio-free topics..."
        )
        self.sink.check_exclusive_command_sources()
        self.sink.wait_for_gripper_subscribers()
        if self.sink.wait_for_joints(timeout_s=10.0):
            self.sink.seed_from_measurement()
            self.get_logger().info("Seeded policy command from /joint_states.")
        else:
            self.get_logger().warning(
                "No /joint_states yet; policy will not publish until a measurement is available."
            )

        if self._start_pose == "hands_up" and self.sink.has_seed:
            measured = self._align_to_hands_up(spin=True)
            if measured is not None:
                self._hands_up_ref = measured.copy()
        else:
            self.get_logger().info(
                "start_pose=%s; holding the measured pose." % self._start_pose
            )

        # Start the 30 Hz hold loop before warmup: once /joint_states is
        # available, the node must hold the measured pose even if cameras or
        # the policy server are not ready yet.
        self._control_timer = self.create_timer(
            1.0 / max(1.0, self._control_hz),
            self._control_tick,
            callback_group=self._control_cb_group,
        )

        self.worker.start()

        # Warm up JIT / server while the operator can still hit Ctrl-C.
        obs = self._wait_for_first_obs(timeout_s=15.0)
        if obs is not None:
            self.worker.request_chunk()
            chunk = self._wait_for_chunk(timeout_s=60.0)
            if chunk is not None:
                actions, obs_time, _ = chunk
                if time.monotonic() - obs_time <= self._chunk_max_age_s:
                    self._buffer = deque(actions)
                    self.get_logger().info(
                        "Warmup chunk ready (%d actions); waiting for enable."
                        % len(actions)
                    )
                else:
                    self.get_logger().warning("Warmup chunk was stale; will re-query on enable.")
            else:
                self.get_logger().warning(
                    "No policy chunk during warmup. Is the server running at %s:%d?"
                    % (self._server_host, self._server_port)
                )
        else:
            self.get_logger().warning(
                "No camera/joint observation during warmup; start topics, then enable."
            )

        self.get_logger().info(
            "Ready. Press Enter in this terminal to enable/disable; 'q' to quit. "
            "You can also call: ros2 service call /openarm_policy_client/enable "
            "std_srvs/srv/SetBool \"{data: true}\""
        )
        if self._auto_enable:
            if self._set_enabled(True, "auto_enable"):
                self.get_logger().info("Auto-enabled.")
            else:
                self.get_logger().error("auto_enable requested but startup is not safe yet.")

    def _move_duration(self, target: np.ndarray, min_duration_s: float) -> float:
        current = self.sink.last_action
        delta = max(
            abs(float(target[i]) - float(current[i])) for i in ARM_JOINT_INDEXES
        )
        # Same 0.6 rad/s planning speed as replay's align_to_start.
        return max(float(min_duration_s), delta / 0.6)

    def _align_to_hands_up(self, spin: bool) -> Optional[np.ndarray]:
        duration = self._move_duration(HANDS_UP_ACTION, self._hands_up_duration_s)
        self._resetting = True
        try:
            self.get_logger().info("Aligning to hands_up over %.1fs..." % duration)
            if not self.sink.move_to(HANDS_UP_ACTION, duration, label="hands_up"):
                return None
            deadline = (
                time.monotonic() + max(2.0, duration) + self._hands_up_settle_s
            )
            prev = None
            stable_since = None
            measured = None
            while time.monotonic() < deadline:
                # Keep commanding the target while waiting for the compliant arm.
                self.sink.set_action(HANDS_UP_ACTION)
                if spin:
                    rclpy.spin_once(self, timeout_sec=0.0)
                m = self.sink.measured_qpos
                if m is not None:
                    measured = m
                    if prev is not None:
                        delta = max(
                            abs(float(m[i]) - float(prev[i]))
                            for i in ARM_JOINT_INDEXES
                        )
                        if delta < 0.005:
                            if stable_since is None:
                                stable_since = time.monotonic()
                            elif time.monotonic() - stable_since >= 0.5:
                                break
                        else:
                            stable_since = None
                    prev = m.copy()
                time.sleep(0.02)
            self.sink.set_action(HANDS_UP_ACTION)
            if measured is None:
                self.get_logger().warning(
                    "No /joint_states while aligning to hands_up; commanded target anyway."
                )
                return None
            cmd_err = max(
                abs(float(measured[i]) - float(HANDS_UP_ACTION[i]))
                for i in ARM_JOINT_INDEXES
            )
            self.get_logger().info(
                "hands_up settled (command error %.3f rad; compliance)." % cmd_err
            )
            return measured
        finally:
            self._resetting = False

    def _wait_for_first_obs(self, timeout_s: float) -> Optional[tuple]:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            obs = self.obs.latest_obs()
            if obs is not None:
                return obs
        return None

    def _wait_for_chunk(self, timeout_s: float) -> Optional[tuple]:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            chunk = self.worker.take_chunk()
            if chunk is not None:
                return chunk
        return None

    # ------------------------------------------------------------- enable
    def _on_enable(self, request: SetBool.Request, response: SetBool.Response):
        ok = self._set_enabled(bool(request.data), "service")
        response.success = bool(ok)
        response.message = "enabled" if ok else "not enabled (check logs)"
        return response

    def _on_reset_episode(self, request: Trigger.Request, response: Trigger.Response):
        ok, message = self._reset_to_hands_up(spin=False)
        response.success = bool(ok)
        response.message = message
        return response

    def _on_start_episode(self, request: Trigger.Request, response: Trigger.Response):
        ok, message = self._reset_to_hands_up(spin=False)
        if ok:
            if self._set_enabled(True, "start_episode"):
                message += "; policy enabled"
            else:
                ok = False
                message += "; enable failed"
        response.success = bool(ok)
        response.message = message
        return response

    def _reset_to_hands_up(self, spin: bool) -> tuple[bool, str]:
        self._set_enabled(False, "reset")
        if not self.sink.has_seed and not self.sink.seed_from_measurement():
            return False, "no /joint_states"
        measured = self._align_to_hands_up(spin=spin)
        if measured is None:
            return False, "no /joint_states during hands_up alignment"
        grips = (float(measured[7]), float(measured[15]))
        if self._hands_up_ref is None:
            self._hands_up_ref = measured.copy()
            ref_text = "reference captured"
        else:
            diff = max(
                abs(float(measured[i]) - float(self._hands_up_ref[i]))
                for i in ARM_JOINT_INDEXES
            )
            if diff > self._hands_up_tolerance:
                return False, (
                    "measured hands_up differs from reference by %.3f rad "
                    "(tolerance %.3f); check arm/workspace"
                    % (diff, self._hands_up_tolerance)
                )
            ref_text = "ref diff %.3f rad" % diff
        return True, (
            "hands_up L4=%.3f R4=%.3f grips=(%.3f,%.3f); %s"
            % (measured[3], measured[11], grips[0], grips[1], ref_text)
        )

    def _set_enabled(self, enabled: bool, reason: str) -> bool:
        if enabled:
            if not self.sink.has_seed and not self.sink.seed_from_measurement():
                self.get_logger().warning(
                    "Cannot enable (%s): no measured joint state yet." % reason
                )
                return False
            self._buffer.clear()
            self._last_ee_target = None
            self._dry_action = self.sink.last_action
            self._enabled = True
            self.worker.request_chunk()
            self.get_logger().info(
                "POLICY ENABLED (%s, mode=%s, dry_run=%s)" % (reason, self._mode, self._dry_run)
            )
        else:
            if self._enabled:
                self.get_logger().info("POLICY DISABLED (%s)" % reason)
            self._enabled = False
            self._buffer.clear()
            self._last_ee_target = None
            self._dry_action = None
            self.sink.hold_last_action()
        return True

    # --------------------------------------------------------------- tick
    def _control_tick(self) -> None:
        if self._resetting:
            return
        self._tick += 1
        if not self.sink.has_seed and self.sink.measured_qpos is not None:
            if self.sink.seed_from_measurement():
                self.get_logger().info(
                    "Seeded from /joint_states in the control loop; holding measured pose."
                )
        if not self._enabled:
            self.sink.hold_last_action()
            return

        obs_age = self.obs.last_obs_age()
        if obs_age > self._watchdog_timeout_s:
            self.get_logger().error(
                "Observation watchdog: no fresh camera/joint frame for %.2fs; disabling."
                % obs_age
            )
            self._set_enabled(False, "observation watchdog")
            return

        chunk = self.worker.take_chunk()
        if chunk is not None:
            actions, obs_time, _ = chunk
            age = time.monotonic() - obs_time
            if age <= self._chunk_max_age_s:
                self._buffer = deque(actions)
                if actions.shape[0] != self._action_horizon:
                    self.get_logger().warning(
                        "Chunk horizon %d != expected %d; executing as-is."
                        % (actions.shape[0], self._action_horizon)
                    )
                self.get_logger().info(
                    "New chunk: %d actions, obs age %.2fs." % (len(actions), age)
                )
            else:
                self.get_logger().warning(
                    "Discarded stale chunk (obs age %.2fs > %.2fs)."
                    % (age, self._chunk_max_age_s)
                )

        if not self._buffer:
            self.worker.request_chunk()
            self.sink.hold_last_action()
            return

        action = self._buffer.popleft()
        if len(self._buffer) <= self._prefetch_actions:
            self.worker.request_chunk()

        try:
            if self._mode == "joint":
                command = self._prepare_joint(action)
            else:
                command = self._prepare_eef(action)
        except Exception as exc:  # noqa: BLE001 - never crash the control loop
            self.get_logger().error("Action preparation failed: %s" % exc)
            self.sink.hold_last_action()
            return

        if command is None:
            self.sink.hold_last_action()
            return

        if self._dry_run:
            if self._tick - self._last_status_tick >= self._log_every_n:
                self._last_status_tick = self._tick
                self.get_logger().info(
                    "DRY-RUN action: buffer=%d arms=[%.3f..%.3f] grips=[%.3f, %.3f]"
                    % (
                        len(self._buffer),
                        float(np.min(command[ARM_JOINT_INDEXES])),
                        float(np.max(command[ARM_JOINT_INDEXES])),
                        float(command[GRIPPER_INDEXES[0]]),
                        float(command[GRIPPER_INDEXES[1]]),
                    )
                )
            self.sink.hold_last_action()
            return

        self.sink.set_action(command)
        if self._tick - self._last_status_tick >= self._log_every_n:
            self._last_status_tick = self._tick
            self.get_logger().info(
                "tick=%d buffer=%d latency=%.3fs arms=[%.3f..%.3f]"
                % (
                    self._tick,
                    len(self._buffer),
                    self.worker.last_latency_s,
                    float(np.min(command[ARM_JOINT_INDEXES])),
                    float(np.max(command[ARM_JOINT_INDEXES])),
                )
            )

    # ----------------------------------------------------------- actions
    def _prepare_joint(self, action: np.ndarray) -> Optional[np.ndarray]:
        action = np.asarray(action, dtype=np.float64).reshape(16)
        if not np.all(np.isfinite(action)):
            self.get_logger().warning("Joint action contains NaN/Inf; holding.")
            return None
        action = self.ik.clamp_arms(action, self._joint_margin)
        action[GRIPPER_INDEXES[0]] = float(
            np.clip(action[GRIPPER_INDEXES[0]], 0.0, GRIPPER_OPEN_M)
        )
        action[GRIPPER_INDEXES[1]] = float(
            np.clip(action[GRIPPER_INDEXES[1]], 0.0, GRIPPER_OPEN_M)
        )
        last = self._dry_action if (self._dry_run and self._dry_action is not None) else self.sink.last_action
        command = self._slew(last, action)
        if self._dry_run:
            self._dry_action = command.copy()
        return command

    def _prepare_eef(self, action: np.ndarray) -> Optional[np.ndarray]:
        action = np.asarray(action, dtype=np.float64).reshape(16)
        if not np.all(np.isfinite(action)):
            self.get_logger().warning("EEF action contains NaN/Inf; holding.")
            return None

        left = action[0:8].copy()
        right = action[8:16].copy()
        for name, pose in (("left", left), ("right", right)):
            q = pose[3:7]
            norm = float(np.linalg.norm(q))
            if norm < 0.5:
                self.get_logger().warning("%s EEF quaternion norm %.3f invalid; holding." % (name, norm))
                return None
            pose[3:7] = q / norm

        target = np.concatenate([left, right])
        if self._last_ee_target is not None:
            pos_jump = float(
                np.linalg.norm(target[[0, 1, 2]] - self._last_ee_target[[0, 1, 2]])
            )
            rot_jump = _quat_angle_rad(target[3:7], self._last_ee_target[3:7])
            pos_jump = max(
                pos_jump,
                float(np.linalg.norm(target[[8, 9, 10]] - self._last_ee_target[[8, 9, 10]])),
            )
            rot_jump = max(rot_jump, _quat_angle_rad(target[11:15], self._last_ee_target[11:15]))
            if pos_jump > self._max_target_jump_m or rot_jump > self._max_target_rot_rad:
                # A chunk boundary can legitimately replan; the joint slew
                # limiter is the real safety net. Warn once and re-anchor.
                self.sink.warn_throttled(
                    "eef_target_jump",
                    "EEF target jump (pos %.3fm, rot %.2frad); holding one tick."
                    % (pos_jump, rot_jump),
                )
                self._last_ee_target = target
                return None

        seed = self._dry_action if (self._dry_run and self._dry_action is not None) else self.sink.last_action
        q14 = self.ik.solve(left[0:7], right[0:7], seed)
        if q14 is None:
            self.get_logger().warning("IK failed or target unreachable; holding.")
            return None

        command = seed.copy()
        command[0:7] = q14[0:7]
        command[8:15] = q14[7:14]
        command[GRIPPER_INDEXES[0]] = float(np.clip(left[7], 0.0, GRIPPER_OPEN_M))
        command[GRIPPER_INDEXES[1]] = float(np.clip(right[7], 0.0, GRIPPER_OPEN_M))
        command = self.ik.clamp_arms(command, self._joint_margin)
        self._last_ee_target = target
        command = self._slew(seed, command)
        if self._dry_run:
            self._dry_action = command.copy()
        return command

    def _slew(self, last: np.ndarray, target: np.ndarray) -> np.ndarray:
        max_step = max(1e-4, self._max_joint_vel) / max(1.0, self._control_hz)
        out = np.asarray(target, dtype=np.float64).copy()
        last = np.asarray(last, dtype=np.float64).reshape(16)
        for index in ARM_JOINT_INDEXES:
            delta = out[index] - last[index]
            out[index] = last[index] + float(np.clip(delta, -max_step, max_step))
        return out

    # ------------------------------------------------------------- shutdown
    def _shutdown_check(self) -> None:
        if self._shutdown_requested and not self._stopped and rclpy.ok():
            # Home while the ROS context is still valid, then stop the executor.
            self.shutdown()
            rclpy.shutdown()

    def _keyboard_loop(self) -> None:
        try:
            for line in sys.stdin:
                command = line.strip().lower()
                if command in ("q", "quit", "exit"):
                    self._shutdown_requested = True
                    return
                if command in ("", "e", "t"):
                    self._set_enabled(not self._enabled, "keyboard")
                elif command == "d":
                    self._dry_run = not self._dry_run
                    self._dry_action = self.sink.last_action if self._dry_run else None
                    self._last_ee_target = None
                    self.get_logger().info("dry_run -> %s" % self._dry_run)
                elif command == "h":
                    self._set_enabled(False, "keyboard home")
                    self.sink.go_home(self._home_duration_s)
                elif command == "u":
                    self._set_enabled(False, "keyboard hands_up")
                    self.sink.go_hands_up(
                        self._move_duration(HANDS_UP_ACTION, self._hands_up_duration_s)
                    )
                else:
                    self.get_logger().info(
                        "keys: Enter=enable/disable, d=dry-run, h=home, u=hands_up, q=quit"
                    )
        except Exception:
            return

    def shutdown(self) -> None:
        if self._stopped:
            return
        self._stopped = True
        try:
            self._set_enabled(False, "shutdown")
        except Exception:
            pass
        if self._control_timer is not None:
            self._control_timer.cancel()
        if self._worker is not None:
            self._worker.stop()
        if not self._dry_run and self._home_on_shutdown and self.sink.has_seed:
            if not rclpy.ok():
                self.get_logger().warning(
                    "ROS context already shut down; launch script must run go_home_arms.sh."
                )
            else:
                try:
                    if self._shutdown_pose != "none":
                        target = (
                            HANDS_UP_ACTION
                            if self._shutdown_pose == "hands_up"
                            else HOME_ACTION
                        )
                        duration = self._move_duration(target, self._home_duration_s)
                        self.sink.move_to(
                            target, duration, label=self._shutdown_pose
                        )
                        self._home_flag.write_text("ok\n")
                        self._home_done = True
                except Exception as exc:  # noqa: BLE001
                    self.get_logger().error("shutdown move failed: %s" % exc)
        self.get_logger().info("Policy client stopped (home_done=%s)." % self._home_done)


def main(args=None) -> int:
    rclpy.init(args=args)
    node: Optional[PolicyClientNode] = None
    exit_code = 0
    try:
        node = PolicyClientNode()

        def _signal_handler(_signum, _frame):
            # Do NOT let rclpy's default handler shut the context down first:
            # the node must publish its home trajectory while ROS is still valid.
            raise KeyboardInterrupt

        signal.signal(signal.SIGINT, _signal_handler)
        signal.signal(signal.SIGTERM, _signal_handler)
        node.startup()
        executor = MultiThreadedExecutor(num_threads=3)
        executor.add_node(node)
        try:
            executor.spin()
        finally:
            try:
                executor.remove_node(node)
            except Exception:
                pass
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as exc:  # noqa: BLE001
        print("policy client failed: %s" % exc, file=sys.stderr)
        exit_code = 1
    finally:
        if node is not None:
            try:
                node.shutdown()
            finally:
                try:
                    node.destroy_node()
                except Exception:
                    pass
        try:
            if hasattr(rclpy, "try_shutdown"):
                rclpy.try_shutdown()
            else:
                rclpy.shutdown()
        except Exception:
            pass
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
