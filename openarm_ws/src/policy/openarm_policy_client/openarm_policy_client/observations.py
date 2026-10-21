"""Build the exact observation dicts used during training.

Joint route:
    {"images": {...}, "state": qpos16, "prompt": ...}
EEF route:
    {"images": {...}, "state_eef": tf14, "state_joint": qpos16, "prompt": ...}

The EEF state is the *observation frame* (TF world -> openarm_*_hand_tcp), never
FK(qpos) and never a previous policy command: the server applies the fitted
observation->command tool transform itself.
"""

from __future__ import annotations

import threading
import time
from typing import Dict, Optional, Tuple

import cv2
import numpy as np
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage, JointState
from tf2_ros import Buffer, TransformException, TransformListener

from openpi_client import image_tools

from .names import ALL_JOINT_NAMES, IMAGE_KEYS, PROMPT, extract_named

ObsTuple = Tuple[dict, int, float]


def _pose_from_transform(transform) -> np.ndarray:
    t = transform.transform.translation
    r = transform.transform.rotation
    return np.asarray([t.x, t.y, t.z, r.x, r.y, r.z, r.w], dtype=np.float64)


class ObservationBuilder:
    def __init__(
        self,
        node: Node,
        *,
        mode: str,
        joint_states_topic: str,
        image_topics: Dict[str, str],
        world_frame: str = "world",
        left_ee_frame: str = "openarm_left_hand_tcp",
        right_ee_frame: str = "openarm_right_hand_tcp",
        image_size: int = 224,
        prompt: str = PROMPT,
        sync_slop: float = 0.05,
        queue_size: int = 10,
        obs_max_age_s: float = 0.5,
        qpos_max_age_s: float = 0.5,
        callback_group=None,
    ) -> None:
        if mode not in ("joint", "eef"):
            raise ValueError("mode must be joint or eef")
        self._node = node
        self._mode = mode
        self._prompt = prompt
        self._image_size = int(image_size)
        self._obs_max_age_s = float(obs_max_age_s)
        self._qpos_max_age_s = float(qpos_max_age_s)
        self._world_frame = world_frame
        self._left_ee_frame = left_ee_frame
        self._right_ee_frame = right_ee_frame

        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._qpos: Optional[np.ndarray] = None
        self._qpos_time = 0.0
        self._obs: Optional[dict] = None
        self._obs_time = 0.0
        self._obs_seq = 0
        self._warn_times: Dict[str, float] = {}

        self._tf_buffer: Optional[Buffer] = None
        self._tf_listener: Optional[TransformListener] = None
        if mode == "eef":
            self._tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
            self._tf_listener = TransformListener(self._tf_buffer, node)

        node.create_subscription(
            JointState,
            joint_states_topic,
            self._on_joint_state,
            20,
            callback_group=callback_group,
        )

        subs = []
        for key in IMAGE_KEYS:
            topic = image_topics[key]
            subs.append(
                Subscriber(
                    node,
                    CompressedImage,
                    topic,
                    qos_profile=qos_profile_sensor_data,
                    callback_group=callback_group,
                )
            )
        self._sync = ApproximateTimeSynchronizer(subs, queue_size=queue_size, slop=sync_slop)
        self._sync.registerCallback(self._on_images)

    # ------------------------------------------------------------- callbacks
    def _on_joint_state(self, msg: JointState) -> None:
        if not msg.position:
            return
        qpos = extract_named(list(msg.name), list(msg.position), ALL_JOINT_NAMES)
        with self._cond:
            self._qpos = qpos
            self._qpos_time = time.monotonic()

    def _on_images(
        self,
        head_msg: CompressedImage,
        left_msg: CompressedImage,
        right_msg: CompressedImage,
    ) -> None:
        now = time.monotonic()
        with self._cond:
            qpos = None if self._qpos is None else self._qpos.copy()
            qpos_age = now - self._qpos_time
        if qpos is None or qpos_age > self._qpos_max_age_s:
            self.warn_throttled(
                "qpos",
                "policy observation skipped: /joint_states is missing or stale (%.2fs)"
                % qpos_age,
            )
            return

        try:
            images = {
                "head": self._decode(head_msg),
                "left_wrist": self._decode(left_msg),
                "right_wrist": self._decode(right_msg),
            }
        except Exception as exc:  # noqa: BLE001 - a bad JPEG must not kill the node
            self.warn_throttled("image", "policy observation skipped: image decode failed: %s" % exc)
            return

        if self._mode == "eef":
            left_eef = self._lookup_ee(self._left_ee_frame)
            right_eef = self._lookup_ee(self._right_ee_frame)
            if left_eef is None or right_eef is None:
                self.warn_throttled(
                    "tf",
                    "policy observation skipped: TF %s->%s / %s missing"
                    % (self._world_frame, self._left_ee_frame, self._right_ee_frame),
                )
                return
            obs = {
                "images": images,
                "state_eef": np.concatenate([left_eef, right_eef]).astype(np.float32),
                "state_joint": qpos.astype(np.float32),
                "prompt": self._prompt,
            }
        else:
            obs = {
                "images": images,
                "state": qpos.astype(np.float32),
                "prompt": self._prompt,
            }

        with self._cond:
            self._obs = obs
            self._obs_time = now
            self._obs_seq += 1
            self._cond.notify_all()

    # ------------------------------------------------------------- helpers
    def _decode(self, msg: CompressedImage) -> np.ndarray:
        raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
        bgr = cv2.imdecode(raw, cv2.IMREAD_COLOR)
        if bgr is None:
            raise RuntimeError("cv2.imdecode returned None")
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        return image_tools.resize_with_pad(rgb, self._image_size, self._image_size)

    def _lookup_ee(self, frame: str) -> Optional[np.ndarray]:
        assert self._tf_buffer is not None
        try:
            transform = self._tf_buffer.lookup_transform(
                self._world_frame, frame, Time(), timeout=Duration(seconds=0.05)
            )
            return _pose_from_transform(transform)
        except TransformException:
            return None

    def warn_throttled(self, key: str, message: str, period: float = 2.0) -> None:
        now = time.monotonic()
        last = self._warn_times.get(key, 0.0)
        if now - last >= period:
            self._warn_times[key] = now
            self._node.get_logger().warning(message)

    # ------------------------------------------------------------- queries
    def latest_obs(self, max_age_s: Optional[float] = None) -> Optional[ObsTuple]:
        max_age = self._obs_max_age_s if max_age_s is None else float(max_age_s)
        with self._cond:
            if self._obs is None:
                return None
            age = time.monotonic() - self._obs_time
            if age > max_age:
                return None
            return self._obs, self._obs_seq, self._obs_time

    def wait_for_obs(
        self, after_seq: int = 0, timeout_s: float = 1.0, max_age_s: Optional[float] = None
    ) -> Optional[ObsTuple]:
        max_age = self._obs_max_age_s if max_age_s is None else float(max_age_s)
        deadline = time.monotonic() + float(timeout_s)
        with self._cond:
            while True:
                now = time.monotonic()
                if (
                    self._obs is not None
                    and self._obs_seq > after_seq
                    and now - self._obs_time <= max_age
                ):
                    return self._obs, self._obs_seq, self._obs_time
                remaining = deadline - now
                if remaining <= 0.0:
                    return None
                self._cond.wait(min(0.1, remaining))

    def last_obs_age(self) -> float:
        with self._cond:
            if self._obs is None:
                return float("inf")
            return time.monotonic() - self._obs_time

    @property
    def obs_seq(self) -> int:
        with self._cond:
            return self._obs_seq
