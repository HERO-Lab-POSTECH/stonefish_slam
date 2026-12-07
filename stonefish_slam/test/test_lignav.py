"""LIGnav (local-frame dead reckoning) → world_ned: the conversion /lig_nav goes through.

`odom_type: lignav` feeds every SLAM frame through `core/lignav.py`, and the v2.7
bags that exercise it are not on the build machine — this file is the only
check the conversion gets. Two contracts:

1. the Euler → quaternion formula is the ZYX rotation gtsam calls ``Ypr``
   (a sign or order slip here silently rotates the whole trajectory);
2. the privileged ground-truth anchor (opt-in) pins the first pose to ground
   truth **interpolated at the LIGnav stamp** — not whichever ground truth arrived
   last — and leaves relative motion untouched.

test_lignav_gt_anchor_off.py pins that the anchor is off by default.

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


SEC = 1_000_000_000
# Two ground-truth samples 0.2 s apart; the vehicle moves 2 m and turns 0.4 rad between them.
GT_A = gtsam.Pose3(gtsam.Rot3.Ypr(1.0, 0.0, 0.0), gtsam.Point3(100.0, -40.0, 12.0))
GT_B = gtsam.Pose3(gtsam.Rot3.Ypr(1.4, 0.0, 0.0), gtsam.Point3(102.0, -40.0, 12.0))
T_A, T_B = 50 * SEC, 50 * SEC + SEC // 5


def _anchor_with_ab(lignav):
    anchor = lignav.LIGnavAnchor()
    anchor.add_ground_truth(T_A, GT_A)
    anchor.add_ground_truth(T_B, GT_B)
    return anchor


def test_no_world_pose_without_ground_truth_around_the_stamp(lignav):
    local = lignav.lignav_local_pose3(_msg(0, 0, 0, 0, 0, 0))
    anchor = lignav.LIGnavAnchor()
    assert anchor.to_world(local, T_A) is None, "no ground truth at all"
    anchor = _anchor_with_ab(lignav)
    assert anchor.to_world(local, T_B + SEC // 10) is None, "stamp newer than any ground truth"
    assert anchor.to_world(local, T_A - SEC // 10) is None, "stamp older than any ground truth"
    assert anchor.T0 is None


def test_anchor_uses_ground_truth_interpolated_at_a_non_identical_stamp(lignav):
    """LIGnav stamp 50 ms after GT_A: the anchor must use GT at that stamp, not A or B."""
    anchor = _anchor_with_ab(lignav)
    l0 = lignav.lignav_local_pose3(_msg(0.3, 0.1, 0.0, 0.01, 0.02, 0.4))
    w0 = anchor.to_world(l0, T_A + SEC // 20)          # alpha = 0.25

    expected = gtsam.Pose3(GT_A.rotation().slerp(0.25, GT_B.rotation()),
                           gtsam.Point3(100.5, -40.0, 12.0))
    assert w0.equals(expected, 1e-9)
    assert not w0.equals(GT_B, 1e-3), "anchored on the latest ground truth, not the stamp"
    r = anchor.residual
    assert r['dt_prev_s'] == pytest.approx(0.05) and r['dt_next_s'] == pytest.approx(0.15)
    assert r['nearest_trans_m'] == pytest.approx(0.5, abs=1e-9)   # 0.25 x 2 m from A
    assert r['latest_trans_m'] == pytest.approx(1.5, abs=1e-9)    # 0.75 x 2 m from B
    assert r['latest_rot_deg'] == pytest.approx(np.degrees(0.3), abs=1e-6)


def test_anchor_keeps_relative_motion_and_is_fixed_after_first_use(lignav):
    anchor = _anchor_with_ab(lignav)
    l0 = lignav.lignav_local_pose3(_msg(0.3, 0.1, 0.0, 0.01, 0.02, 0.4))
    l1 = lignav.lignav_local_pose3(_msg(2.3, 1.4, 0.5, 0.0, 0.03, 0.9))
    w0 = anchor.to_world(l0, T_A + SEC // 20)
    anchor.add_ground_truth(T_B + SEC, gtsam.Pose3(gtsam.Rot3.Ypr(-1.0, 0, 0), gtsam.Point3(-9, 9, 0)))
    w1 = anchor.to_world(l1, T_B + SEC // 2)
    assert w0.between(w1).equals(l0.between(l1), 1e-9), "relative DR motion must be preserved"
    assert anchor.to_world(l0, T_B).equals(w0, 1e-12), \
        "later ground truth must not move an anchor that is already set"


def test_ground_truth_buffer_drops_old_and_out_of_order_samples(lignav):
    anchor = lignav.LIGnavAnchor(buffer_s=1.0)
    for k in range(30):                                   # 3 s of 10 Hz ground truth
        anchor.add_ground_truth(k * SEC // 10, GT_A)
    anchor.add_ground_truth(SEC, GT_B)                    # out of order: ignored
    assert anchor.ground_truth_at(SEC // 2) is None, "older than the 1 s buffer"
    assert anchor.ground_truth_at(25 * SEC // 10)[0].equals(GT_A, 1e-12)
