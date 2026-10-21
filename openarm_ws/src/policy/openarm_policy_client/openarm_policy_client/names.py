"""Joint ordering and constants shared by the policy client.

The 16-dim layout is the one used by data_collection and by both policy routes:
    [L joint1..7, L gripper, R joint1..7, R gripper]
"""

from __future__ import annotations

from typing import List, Sequence

import numpy as np

from openarm_vr_ik_teleop.urdf_utils import (
    LEFT_ARM_JOINT_NAMES,
    LEFT_ARM_Q_SLICE,
    RIGHT_ARM_JOINT_NAMES,
    RIGHT_ARM_Q_SLICE,
)

LEFT_GRIPPER_JOINT = "openarm_left_finger_joint1"
RIGHT_GRIPPER_JOINT = "openarm_right_finger_joint1"

# Same order as data_collection.ALL_JOINT_NAMES.
ALL_JOINT_NAMES: List[str] = (
    list(LEFT_ARM_JOINT_NAMES)
    + [LEFT_GRIPPER_JOINT]
    + list(RIGHT_ARM_JOINT_NAMES)
    + [RIGHT_GRIPPER_JOINT]
)

LEFT_ARM_SLICE = slice(0, 7)
LEFT_GRIPPER_INDEX = 7
RIGHT_ARM_SLICE = slice(8, 15)
RIGHT_GRIPPER_INDEX = 15

ARM_JOINT_INDEXES = list(range(0, 7)) + list(range(8, 15))
GRIPPER_INDEXES = [LEFT_GRIPPER_INDEX, RIGHT_GRIPPER_INDEX]
GRIPPER_OPEN_M = 0.044

# Same start/end pose as ik_teleop / replay / data collection.
HANDS_UP_LEFT = np.array([0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0], dtype=np.float64)
HANDS_UP_RIGHT = np.array([0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0], dtype=np.float64)
HANDS_UP_ACTION = np.zeros(16, dtype=np.float64)
HANDS_UP_ACTION[LEFT_ARM_SLICE] = HANDS_UP_LEFT
HANDS_UP_ACTION[RIGHT_ARM_SLICE] = HANDS_UP_RIGHT
HANDS_UP_ACTION[LEFT_GRIPPER_INDEX] = GRIPPER_OPEN_M
HANDS_UP_ACTION[RIGHT_GRIPPER_INDEX] = GRIPPER_OPEN_M

PROMPT = "manipulate the object with both arms"
IMAGE_KEYS = ("head", "left_wrist", "right_wrist")

# Placo q layout (fixed base): q[0:7] base, q[7:14] left arm, q[14:16] left
# fingers, q[16:23] right arm, q[23:25] right fingers.
LEFT_FINGER_Q_SLICE = slice(14, 16)
RIGHT_FINGER_Q_SLICE = slice(23, 25)

__all__ = [
    "ALL_JOINT_NAMES",
    "ARM_JOINT_INDEXES",
    "GRIPPER_INDEXES",
    "GRIPPER_OPEN_M",
    "HANDS_UP_ACTION",
    "HANDS_UP_LEFT",
    "HANDS_UP_RIGHT",
    "IMAGE_KEYS",
    "LEFT_ARM_JOINT_NAMES",
    "LEFT_ARM_Q_SLICE",
    "LEFT_ARM_SLICE",
    "LEFT_FINGER_Q_SLICE",
    "LEFT_GRIPPER_INDEX",
    "LEFT_GRIPPER_JOINT",
    "PROMPT",
    "RIGHT_ARM_JOINT_NAMES",
    "RIGHT_ARM_Q_SLICE",
    "RIGHT_ARM_SLICE",
    "RIGHT_FINGER_Q_SLICE",
    "RIGHT_GRIPPER_INDEX",
    "RIGHT_GRIPPER_JOINT",
    "extract_named",
]


def extract_named(names: Sequence[str], values: Sequence[float], ordered: Sequence[str]) -> np.ndarray:
    """Build an ordered vector from ROS name/value lists, like data_collection."""
    name_to_value = {str(n): float(v) for n, v in zip(names, values)}
    out = np.zeros(len(ordered), dtype=np.float64)
    for index, name in enumerate(ordered):
        if name in name_to_value:
            out[index] = name_to_value[name]
    return out
