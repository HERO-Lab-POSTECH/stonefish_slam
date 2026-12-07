"""LIGnav (local-frame dead reckoning) → world_ned: the conversion /lig_nav goes through.

`odom_type: lignav` feeds every SLAM frame through `core/lignav.py`, and the v2.7
bags that exercise it are not on the build machine — this file is the only
check the conversion gets. Two contracts:

1. the Euler → quaternion formula is the ZYX rotation gtsam calls ``Ypr``
   (a sign or order slip here silently rotates the whole trajectory);
2. the ground-truth anchor pins the first pose to ground truth and leaves
   relative motion untouched.

core/lignav.py imports gtsam and numpy only, so it path-loads with load_module.
"""
import types

import numpy as np
import pytest

gtsam = pytest.importorskip("gtsam")

REL = "stonefish_slam/core/lignav.py"


@pytest.fixture
def lignav(load_module):
    return load_module(REL, "lignav_under_test")


def _msg(x, y, z, roll, pitch, yaw):
    """Duck-typed nav_interfaces/LIGnav (the fields lignav_local_pose3 reads)."""
    return types.SimpleNamespace(
        position=types.SimpleNamespace(x=x, y=y, z=z),
        attitude=types.SimpleNamespace(roll=roll, pitch=pitch, yaw=yaw))


@pytest.mark.parametrize("roll,pitch,yaw", [
    (0.0, 0.0, 0.0), (0.1, -0.2, 0.7), (-0.3, 0.25, -2.9), (0.0, 0.0, np.pi / 2),
])
def test_quaternion_is_the_zyx_rotation(lignav, roll, pitch, yaw):
    w, x, y, z = lignav.euler_to_quaternion(roll, pitch, yaw)
    assert np.allclose(
        gtsam.Rot3.Quaternion(w, x, y, z).matrix(),
        gtsam.Rot3.Ypr(yaw, pitch, roll).matrix(), atol=1e-12)


def test_local_pose_reads_position_and_attitude(lignav):
    pose = lignav.lignav_local_pose3(_msg(1.0, -2.0, 3.5, 0.1, -0.2, 0.7))
    assert np.allclose(pose.translation(), [1.0, -2.0, 3.5])
    assert np.allclose(pose.rotation().matrix(), gtsam.Rot3.Ypr(0.7, -0.2, 0.1).matrix(), atol=1e-12)


def test_no_world_pose_before_ground_truth(lignav):
    anchor = lignav.LIGnavAnchor()
    assert anchor.to_world(lignav.lignav_local_pose3(_msg(0, 0, 0, 0, 0, 0))) is None
    assert anchor.T0 is None


def test_anchor_pins_first_pose_and_keeps_relative_motion(lignav):
    gt = gtsam.Pose3(gtsam.Rot3.Ypr(1.2, 0.05, -0.02), gtsam.Point3(105.0, -40.0, 12.0))
    l0 = lignav.lignav_local_pose3(_msg(0.3, 0.1, 0.0, 0.01, 0.02, 0.4))
    l1 = lignav.lignav_local_pose3(_msg(2.3, 1.4, 0.5, 0.0, 0.03, 0.9))
    anchor = lignav.LIGnavAnchor()
    anchor.latch_ground_truth(gt)

    w0 = anchor.to_world(l0)
    w1 = anchor.to_world(l1)
    assert w0.equals(gt, 1e-9), "the first anchored pose must coincide with ground truth"
    assert w0.between(w1).equals(l0.between(l1), 1e-9), "relative DR motion must be preserved"


def test_anchor_is_fixed_after_first_use(lignav):
    anchor = lignav.LIGnavAnchor()
    anchor.latch_ground_truth(gtsam.Pose3(gtsam.Rot3.Ypr(0.5, 0, 0), gtsam.Point3(1, 2, 3)))
    local = lignav.lignav_local_pose3(_msg(4.0, 5.0, 1.0, 0, 0, 0.2))
    first = anchor.to_world(local)
    anchor.latch_ground_truth(gtsam.Pose3(gtsam.Rot3.Ypr(-1.0, 0, 0), gtsam.Point3(-9, 9, 0)))
    assert anchor.to_world(local).equals(first, 1e-12), \
        "later ground truth must not move an anchor that is already set"
