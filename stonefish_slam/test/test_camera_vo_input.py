"""core/camera_vo_input.py — the dead-reckoning carry between image and keyframe instants."""
import numpy as np
import pytest

pytest.importorskip("gtsam")
pytest.importorskip("nav_msgs")

REL = "stonefish_slam/core/camera_vo_input.py"


def test_planar_motion_is_in_the_first_body_frame(load_module):
    # the sibling import resolves from sys.modules, so the package __init__ (C++ modules) is not run
    load_module("stonefish_slam/core/visual_odometry.py", "stonefish_slam.core.visual_odometry")
    m = load_module(REL, "camera_vo_input_under_test")
    buf = m.PlanarPoseBuffer(10.0)
    # heading 90 deg (body x = world y), moving along world +y at 1 m/s, turning 0.1 rad/s
    for k in range(11):
        t = 0.1 * k
        buf.add(t, 0.0, t, 2.0, np.pi / 2 + 0.1 * t)
    T = buf.motion(0.2, 0.7)
    # 0.5 m along world +y seen from the heading at 0.2 s (pi/2 + 0.02)
    np.testing.assert_allclose(T[:3, 3], (0.5 * np.cos(0.02), -0.5 * np.sin(0.02), 0.0), atol=1e-9)
    np.testing.assert_allclose(np.arctan2(T[1, 0], T[0, 0]), 0.05, atol=1e-9)
    assert buf.motion(0.5, 1.5) is None            # outside the buffer: unknown, not extrapolated
