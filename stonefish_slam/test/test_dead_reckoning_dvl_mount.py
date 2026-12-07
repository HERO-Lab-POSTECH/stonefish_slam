"""The DVL velocity reaches the dead-reckoning step in the body frame.

Stonefish's DVL reports velocity in its sensor frame, and bluerov2.scn mounts
it facing down (<origin rpy="3.14 0 0">): on the 2026-09-03 tilt30-shallow bag
the DVL velocity against the ground-truth body twist has gain x +1.000,
y -1.000, z -1.000 (overnight/eval-loc/ana/ana_dvl_shallow.txt). The node used
the raw sensor-frame velocity, so every sideways and vertical component entered
the dead reckoning with the wrong sign.

1. dvl_body_rotation composes Rz(yaw) Ry(pitch) Rx(roll), the simulator's order.
2. dead_reckoning.yaml's dvl_mount_rpy equals the DVL <origin rpy> in bluerov2.scn
   (sibling stonefish_sim checkout, or STONEFISH_SIM_DIR; skipped without it, like
   test_sonar_tilt_matches_sim_scenario.py).
"""
import os
import re
from pathlib import Path

import numpy as np
import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
DR_YAML = REPO_ROOT / "config" / "dead_reckoning.yaml"
SCN_REL = Path("stonefish_description") / "data" / "robots" / "bluerov2" / "bluerov2.scn"


@pytest.fixture
def depth(load_module):
    return load_module("stonefish_slam/core/depth.py", "depth_dvl_under_test")


def test_downward_dvl_flips_y_and_z(depth):
    r = depth.dvl_body_rotation(np.pi, 0.0, 0.0)
    assert r @ np.array([0.5, 0.1, 0.02]) == pytest.approx([0.5, -0.1, -0.02])


def test_rotation_order_is_z_y_x(depth):
    r = depth.dvl_body_rotation(0.3, -0.2, 1.1)
    # yaw alone moves x toward y; composed rotation must match Rz @ Ry @ Rx built by hand
    c, s = np.cos, np.sin
    rz = np.array([[c(1.1), -s(1.1), 0], [s(1.1), c(1.1), 0], [0, 0, 1]])
    ry = np.array([[c(-0.2), 0, s(-0.2)], [0, 1, 0], [-s(-0.2), 0, c(-0.2)]])
    rx = np.array([[1, 0, 0], [0, c(0.3), -s(0.3)], [0, s(0.3), c(0.3)]])
    assert r == pytest.approx(rz @ ry @ rx)
    assert r @ r.T == pytest.approx(np.eye(3))


def _scn_path():
    candidates = [REPO_ROOT.parent / "stonefish_sim" / SCN_REL]
    if os.environ.get("STONEFISH_SIM_DIR"):
        candidates.append(Path(os.environ["STONEFISH_SIM_DIR"]) / SCN_REL)
    return next((p for p in candidates if p.exists()), None)


def test_yaml_mount_matches_the_simulator():
    scn = _scn_path()
    if scn is None:
        pytest.skip("stonefish_sim checkout not found (sibling dir or STONEFISH_SIM_DIR)")
    yaml = pytest.importorskip("yaml")
    sensor = re.search(r'<sensor name="dvl"[^>]*>(.*?)</sensor>', scn.read_text(), re.S)
    assert sensor, 'no <sensor name="dvl"> block in the scenario'
    origin = re.search(r'<origin[^>]*\brpy="([^"]+)"', sensor.group(1))
    scn_rpy = [float(v) for v in origin.group(1).split()]
    cfg = yaml.safe_load(DR_YAML.read_text())["dead_reckoning_node"]["ros__parameters"]
    assert cfg["dvl_mount_rpy"] == pytest.approx(scn_rpy)
