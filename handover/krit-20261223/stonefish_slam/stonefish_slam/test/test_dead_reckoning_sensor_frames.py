"""The dead-reckoning node reads its sensors in the frames and units they report.

Measured on the simulator bags (overnight/eval-loc/ana/ana_dvl_shallow.txt,
ana_imu_press.txt), each a defect of the node before 2026-12-07:

- DVL: Stonefish reports velocity in the sensor frame and bluerov2.scn mounts the
  DVL facing down (<origin rpy="3.14 0 0">): DVL vs ground-truth body twist gain
  x +1.000, y -1.000, z -1.000. The node used the raw sensor-frame velocity.
- IMU: the IMU attitude equals ground truth (imu_filter <origin rpy="0 0 0">), but
  the node added +90 deg to roll in code.
- Pressure: Stonefish publishes gauge pressure (0 Pa intercept against depth); the
  node subtracted the atmosphere, ~10 m too shallow.

The fixes read the mounting and the pressure reference from parameters, never a
sign or offset in code. Here: the rotation helper, the gauge conversion, and
dead_reckoning.yaml's mountings held to bluerov2.scn (sibling stonefish_sim
checkout, or STONEFISH_SIM_DIR; skipped without it, like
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
    return load_module("stonefish_slam/core/depth.py", "depth_frames_under_test")


def test_downward_dvl_flips_y_and_z(depth):
    r = depth.dvl_body_rotation(np.pi, 0.0, 0.0)
    assert r @ np.array([0.5, 0.1, 0.02]) == pytest.approx([0.5, -0.1, -0.02])


def test_rotation_order_is_z_y_x(depth):
    r = depth.dvl_body_rotation(0.3, -0.2, 1.1)
    c, s = np.cos, np.sin
    rz = np.array([[c(1.1), -s(1.1), 0], [s(1.1), c(1.1), 0], [0, 0, 1]])
    ry = np.array([[c(-0.2), 0, s(-0.2)], [0, 1, 0], [-s(-0.2), 0, c(-0.2)]])
    rx = np.array([[1, 0, 0], [0, c(0.3), -s(0.3)], [0, s(0.3), c(0.3)]])
    assert r == pytest.approx(rz @ ry @ rx)
    assert r @ r.T == pytest.approx(np.eye(3))


def test_gauge_pressure_has_no_atmosphere(depth):
    p = depth.RHO_SEAWATER * depth.G * 2.5               # gauge reading at 2.5 m
    assert depth.pressure_to_depth(p, reference_pa=0.0) == pytest.approx(2.5)
    # the same reading taken as absolute is the ~-7.6 m the node used to produce
    assert depth.pressure_to_depth(p) == pytest.approx(2.5 - depth.P_ATM_PA / (depth.RHO_SEAWATER * depth.G))


def _scn_text():
    candidates = [REPO_ROOT.parent / "stonefish_sim" / SCN_REL]
    if os.environ.get("STONEFISH_SIM_DIR"):
        candidates.append(Path(os.environ["STONEFISH_SIM_DIR"]) / SCN_REL)
    found = next((p for p in candidates if p.exists()), None)
    if found is None:
        pytest.skip("stonefish_sim checkout not found (sibling dir or STONEFISH_SIM_DIR)")
    return found.read_text()


def _origin_rpy(scn_text, sensor_name):
    sensor = re.search(rf'<sensor name="{sensor_name}"[^>]*>(.*?)</sensor>', scn_text, re.S)
    assert sensor, f'no <sensor name="{sensor_name}"> block in the scenario'
    origin = re.search(r'<origin[^>]*\brpy="([^"]+)"', sensor.group(1))
    return [float(v) for v in origin.group(1).split()]


def _dr_params():
    yaml = pytest.importorskip("yaml")
    return yaml.safe_load(DR_YAML.read_text())["dead_reckoning_node"]["ros__parameters"]


def test_yaml_dvl_mount_matches_the_simulator():
    scn = _scn_text()
    assert _dr_params()["dvl_mount_rpy"] == pytest.approx(_origin_rpy(scn, "dvl"))


def test_yaml_imu_mount_matches_the_simulator():
    scn = _scn_text()
    imu_pose = _dr_params()["imu_pose"]                     # [x y z roll pitch yaw]
    assert imu_pose[3:] == pytest.approx(_origin_rpy(scn, "imu_filter"))


def _quat_matrix(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def test_dvl_mount_with_yaw_matches_the_v27_static_transform(depth):
    """The Girona500 DVL (V2.7 data guide: rpy 3.1416 0 -0.785) also turns -45 deg in yaw.
    Its quaternion as Stonefish published it in /tf_static of the kaist_v2.7 bag
    (base_link -> girona500/dvl) must equal the helper's Rz @ Ry @ Rx; the other order
    puts the 180-deg axis at +22.5 instead of -22.5 deg and must not."""
    q = (0.9238791810859804, -0.38268428076210026, 1.405677853075343e-06, -3.3935977228635713e-06)
    r_tf = _quat_matrix(*q)
    assert depth.dvl_body_rotation(3.1416, 0.0, -0.785) == pytest.approx(r_tf, abs=2e-3)
    c, s = np.cos(-0.785), np.sin(-0.785)
    rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    rx = np.diag([1.0, -1.0, -1.0])
    assert np.abs(rx @ rz - r_tf).max() > 0.5
