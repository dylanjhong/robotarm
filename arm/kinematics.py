"""Hand-derived forward kinematics for the arm's tip position (J1-J4 only).

Formula and check poses are from Robotic_Arm_Software_RL_Handoff_Guide.pdf, section 3.
J5 (wrist roll) and J6 (gripper) do not move the tip, so they are not part of this.
"""
from __future__ import annotations

import math
from pathlib import Path
from typing import NamedTuple

import yaml

CONFIG_PATH = Path(__file__).resolve().parent.parent / "config" / "arm.yaml"


class Lengths(NamedTuple):
    L0: float
    L1: float
    L2: float
    L3: float


def load_lengths(config_path: Path = CONFIG_PATH) -> Lengths:
    with open(config_path) as f:
        cfg = yaml.safe_load(f)
    lengths = cfg["lengths"]
    return Lengths(lengths["L0"], lengths["L1"], lengths["L2"], lengths["L3"])


def forward_kinematics(
    theta1: float, theta2: float, theta3: float, theta4: float, lengths: Lengths
) -> tuple[float, float, float]:
    """theta1..theta4 in radians. Returns tip (x, y, z) in meters, base frame."""
    L0, L1, L2, L3 = lengths
    r = (
        L1 * math.cos(theta2)
        + L2 * math.cos(theta2 + theta3)
        + L3 * math.cos(theta2 + theta3 + theta4)
    )
    x = r * math.sin(theta1)
    y = r * math.cos(theta1)
    z = (
        L0
        + L1 * math.sin(theta2)
        + L2 * math.sin(theta2 + theta3)
        + L3 * math.sin(theta2 + theta3 + theta4)
    )
    return x, y, z
