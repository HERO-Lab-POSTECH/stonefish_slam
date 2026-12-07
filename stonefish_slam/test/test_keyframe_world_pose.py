"""keyframe_world_pose: the keyframe -> world transform the maps use (the sensor-pose seam).

x, y, yaw come from the 2D (SLAM) pose, z from the 3D pose, roll and pitch are 0 -- the policy
SonarMapping3D.keyframe_pose_dict already applies. Checked against gtsam's own Pose3.
"""
import gtsam
import numpy as np
import pytest

from stonefish_slam.core.types import DeadReckoningPoseView, Keyframe, keyframe_world_pose


def _keyframe(slam_pose, dr_pose3):
    kf = Keyframe(True, "t0", dr_pose3)
    kf.update(slam_pose)
    return kf


@pytest.mark.parametrize("x, y, yaw", [(0.0, 0.0, 0.0), (3.0, -2.0, 0.7), (-10.5, 4.25, -3.0)])
def test_matches_a_yaw_only_pose3(x, y, yaw):
    dr = gtsam.Pose3(gtsam.Rot3.Ypr(0.3, 0.1, -0.2), gtsam.Point3(1.0, 2.0, 4.5))
    kf = _keyframe(gtsam.Pose2(x, y, yaw), dr)
    expected = gtsam.Pose3(gtsam.Rot3.Yaw(yaw), gtsam.Point3(x, y, 4.5)).matrix()
    np.testing.assert_allclose(keyframe_world_pose(kf), expected, atol=1e-12)


def test_dead_reckoning_view_gives_the_dr_placement():
    dr = gtsam.Pose3(gtsam.Rot3.Yaw(0.4), gtsam.Point3(5.0, 6.0, 2.0))
    kf = _keyframe(gtsam.Pose2(9.0, 9.0, 1.0), dr)
    view = DeadReckoningPoseView(kf)
    T = keyframe_world_pose(view)
    np.testing.assert_allclose(T[:2, 3], [5.0, 6.0], atol=1e-12)
    assert T[2, 3] == pytest.approx(2.0)
    assert np.arctan2(T[1, 0], T[0, 0]) == pytest.approx(0.4)
