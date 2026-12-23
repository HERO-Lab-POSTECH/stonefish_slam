# SPDX-FileCopyrightText: 2025 Seungmin Kim
#
# SPDX-License-Identifier: GPL-3.0-or-later
"""The pose the 3D map receives for a keyframe carries that keyframe's roll and pitch.

`SonarMapping3D.keyframe_pose_dict` is the one place a `Keyframe` becomes the pose
the map and the semantic back-projection use. `Keyframe.update` builds
`pose3 = Rot3.Ypr(yaw, pitch, roll)` with the navigation roll and pitch
(`core/types.py`), so the rotation the map gets must be `Rz(yaw) · Ry(pitch) · Rx(roll)`.
The reference matrix here is written out with numpy so that the test does not
share an Euler convention with the code it checks.
"""
from types import SimpleNamespace

import gtsam
import numpy as np
import pytest

from test_mapping_3d_voxel_labels import _config, _cpp_placement


def _rz_ry_rx(yaw, pitch, roll):
    cy, sy, cp, sp, cr, sr = (np.cos(yaw), np.sin(yaw), np.cos(pitch),
                              np.sin(pitch), np.cos(roll), np.sin(roll))
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    return rz @ ry @ rx


def _keyframe(x, y, z, roll, pitch, yaw):
    """What `Keyframe.update` leaves behind, without the ROS-bound class."""
    return SimpleNamespace(
        pose=gtsam.Pose2(x, y, yaw),
        pose3=gtsam.Pose3(gtsam.Rot3.Ypr(yaw, pitch, roll), gtsam.Point3(x, y, z)))


# Angles far from zero and from each other, so that a swapped axis or a reversed
# order moves the matrix by tenths, not by rounding error.
POSES = [(1.5, -2.0, 3.0, 0.30, -0.20, 2.50),
         (0.0, 0.0, 0.0, -0.45, 0.35, -1.10),
         (-4.0, 7.0, 1.2, 0.05, 0.02, 3.10),
         (2.0, 1.0, 0.5, 0.0, 0.0, 0.70)]


@pytest.mark.parametrize("x,y,z,roll,pitch,yaw", POSES)
def test_keyframe_pose_is_yaw_then_pitch_then_roll(load_mapping_3d,
                                                   x, y, z, roll, pitch, yaw):
    kf = _keyframe(x, y, z, roll, pitch, yaw)

    transform = load_mapping_3d.pose_msg_to_transform(
        load_mapping_3d.SonarMapping3D.keyframe_pose_dict(kf))

    np.testing.assert_allclose(transform[:3, :3], _rz_ry_rx(yaw, pitch, roll), atol=1e-12)
    np.testing.assert_allclose(transform[:3, :3], kf.pose3.rotation().matrix(), atol=1e-12)
    np.testing.assert_allclose(transform[:3, 3], [x, y, z], atol=1e-12)


def test_the_reference_would_catch_a_reversed_order():
    """The check above is only worth something if the two orders differ here."""
    roll, pitch, yaw = POSES[0][3:]
    reversed_order = _rz_ry_rx(0.0, 0.0, roll) @ _rz_ry_rx(0.0, pitch, 0.0) @ _rz_ry_rx(yaw, 0.0, 0.0)
    assert np.abs(reversed_order - _rz_ry_rx(yaw, pitch, roll)).max() > 0.1


def test_a_voxel_seen_from_a_tilted_keyframe_projects_back_to_its_pixel(load_mapping_3d):
    """The semantic back-projection reads the same pose dict as the map update.

    A point placed where the tilted sonar saw pixel (40, 128), 8° above the beam
    axis, has to come back to that pixel through `label_voxels_from_keyframe`.
    With the tilt dropped from the pose the same point lands 3.5 columns away
    (roll turns its height into bearing); the 0.1 m voxel allows 1.7.
    """
    mapper = load_mapping_3d.SonarMapping3D({**_config(), "voxel_resolution": 0.1})
    kf = _keyframe(3.0, -1.0, 2.0, 0.20, -0.15, 0.80)
    tilted = mapper.keyframe_pose_dict(kf)
    world = (load_mapping_3d.pose_msg_to_transform(tilted) @ mapper.T_sonar_to_base
             @ np.append(_cpp_placement(40, 128, 8.0), 1.0))[:3].reshape(1, 3)
    box = np.array([[0, 0.9, 128.0, 40.0, 128.0, 40.0]])

    assert mapper.label_voxels_from_keyframe(tilted, box, points=world) == 1

    half = kf.pose.theta() / 2.0
    yaw_only = {'position': tilted['position'],
                'orientation': {'x': 0.0, 'y': 0.0, 'z': np.sin(half), 'w': np.cos(half)}}
    mapper.voxel_labels.clear()
    assert mapper.label_voxels_from_keyframe(yaw_only, box, points=world) == 0
