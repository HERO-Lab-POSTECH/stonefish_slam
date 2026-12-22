"""core/camera_vo_input.py — the dead-reckoning motion between image and keyframe instants."""
import numpy as np
import pytest

pytest.importorskip("gtsam")
pytest.importorskip("nav_msgs")

REL = "stonefish_slam/core/camera_vo_input.py"


def _quat_yaw_pitch(yaw, pitch):
    """xyzw of Rz(yaw) Ry(pitch)."""
    cy, sy, cp, sp = np.cos(yaw / 2), np.sin(yaw / 2), np.cos(pitch / 2), np.sin(pitch / 2)
    return (-sy * sp, cy * sp, sy * cp, cy * cp)


def test_motion_is_in_the_first_body_frame(load_module):
    # the sibling import resolves from sys.modules, so the package __init__ (C++ modules) is not run
    load_module("stonefish_slam/core/visual_odometry.py", "stonefish_slam.core.visual_odometry")
    m = load_module(REL, "camera_vo_input_under_test")
    buf = m.PoseBuffer(10.0)
    # heading 90 deg (body x = world y), moving along world +y at 1 m/s, turning 0.1 rad/s
    for k in range(11):
        t = 0.1 * k
        buf.add(t, (0.0, t, 2.0), _quat_yaw_pitch(np.pi / 2 + 0.1 * t, 0.0))
    T = buf.motion(0.2, 0.7)
    # 0.5 m along world +y seen from the heading at 0.2 s (pi/2 + 0.02)
    np.testing.assert_allclose(T[:3, 3], (0.5 * np.cos(0.02), -0.5 * np.sin(0.02), 0.0), atol=1e-9)
    np.testing.assert_allclose(np.arctan2(T[1, 0], T[0, 0]), 0.05, atol=1e-6)
    assert buf.motion(0.5, 1.5) is None            # beyond one more sample interval: unknown
    # within one interval past the newest sample: the last interval's velocity continues
    T = buf.motion(0.9, 1.05)
    np.testing.assert_allclose(T[:3, 3], (0.15 * np.cos(0.09), -0.15 * np.sin(0.09), 0.0), atol=1e-9)
    np.testing.assert_allclose(np.arctan2(T[1, 0], T[0, 0]), 0.015, atol=1e-6)


def test_gyro_rotation_integrates_the_rate(load_module):
    load_module("stonefish_slam/core/visual_odometry.py", "stonefish_slam.core.visual_odometry")
    m = load_module(REL, "camera_vo_input_under_test")
    g = m.GyroBuffer(10.0)
    for k in range(5):
        g.add(0.05 * k, (0.0, 0.5, 0.2 * 0.05 * k))      # pitch 0.5 rad/s, yaw rate ramping
    R = g.rotation(0.01, 0.04)
    rv = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / 2
    np.testing.assert_allclose(rv, (0.0, 0.5 * 0.03, 0.2 * 0.5 * (0.04 ** 2 - 0.01 ** 2)), atol=1e-6)
    assert g.rotation(0.0, 0.3) is None


def test_pitch_rate_reaches_the_motion(load_module):
    load_module("stonefish_slam/core/visual_odometry.py", "stonefish_slam.core.visual_odometry")
    m = load_module(REL, "camera_vo_input_under_test")
    buf = m.PoseBuffer(10.0)
    for k in range(3):
        buf.add(0.05 * k, (0.0, 0.0, 0.0), _quat_yaw_pitch(0.0, 0.5 * 0.05 * k))   # 0.5 rad/s pitch
    T = buf.motion(0.0, 0.034)
    np.testing.assert_allclose(np.arctan2(-T[2, 0], T[0, 0]), 0.017, atol=2e-4)
