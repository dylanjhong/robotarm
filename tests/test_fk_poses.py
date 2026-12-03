import math
from pathlib import Path

import pytest
import yaml

from arm.kinematics import Lengths, forward_kinematics

CONFIG_PATH = Path(__file__).resolve().parent.parent / "config" / "arm.yaml"
TOLERANCE_M = 0.001  # 1 mm, per the guide

with open(CONFIG_PATH) as f:
    CONFIG = yaml.safe_load(f)

LENGTHS = Lengths(**CONFIG["lengths"])


def _cm_to_m(value_cm: float) -> float:
    return value_cm / 100.0


@pytest.mark.parametrize(
    "pose", CONFIG["fk_check_poses"], ids=lambda pose: pose["name"]
)
def test_fk_check_pose(pose):
    theta1, theta2, theta3, theta4 = (math.radians(deg) for deg in pose["theta"])
    x, y, z = forward_kinematics(theta1, theta2, theta3, theta4, LENGTHS)

    expected_x = _cm_to_m(pose["tip"][0])
    expected_y = _cm_to_m(pose["tip"][1])
    expected_z = _cm_to_m(pose["tip"][2]) + LENGTHS.L0  # guide reports z - L0

    assert x == pytest.approx(expected_x, abs=TOLERANCE_M)
    assert y == pytest.approx(expected_y, abs=TOLERANCE_M)
    assert z == pytest.approx(expected_z, abs=TOLERANCE_M)
