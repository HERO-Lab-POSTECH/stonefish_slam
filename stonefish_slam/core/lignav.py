"""nav_interfaces/LIGnav → world_ned pose (the /lig_nav input of the v2.7 scenario).

LIGnav is dead reckoning in a **local frame** whose origin is wherever the
navigator started. Fed to SLAM as is, every output would sit off world_ned, so
the first time a LIGnav pose is used it is pinned to ground truth by a fixed
transform T0 = W0 · L0⁻¹; after that world = T0 · L(t). Relative motion is
preserved exactly — only the frame moves.

This is the pure part of `SLAMNode._lignav_to_world_odom` from 김민종's
colcon_ws2 (08-26~27 work, received 2026-12-07), with the ROS message assembly
left in `core/slam.py`. It needs gtsam and numpy only, so it is testable
without rclpy (test/test_lignav.py).
"""
from typing import Optional, Tuple

import gtsam
import numpy as np


def euler_to_quaternion(roll: float, pitch: float, yaw: float) -> Tuple[float, float, float, float]:
    """ZYX (yaw, then pitch, then roll) Euler angles → unit quaternion.

    The same rotation as ``gtsam.Rot3.Ypr(yaw, pitch, roll)``; the test pins it.

    Args:
        roll (float): rad
        pitch (float): rad
        yaw (float): rad

    Returns:
        tuple: ``(w, x, y, z)``
    """
    cr, sr = np.cos(roll * 0.5), np.sin(roll * 0.5)
    cp, sp = np.cos(pitch * 0.5), np.sin(pitch * 0.5)
    cy, sy = np.cos(yaw * 0.5), np.sin(yaw * 0.5)
    return (cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy)


def lignav_local_pose3(msg) -> gtsam.Pose3:
    """Position and attitude of a LIGnav message as a local-frame Pose3.

    Args:
        msg: ``nav_interfaces/LIGnav`` — reads ``position.{x,y,z}`` and
            ``attitude.{roll,pitch,yaw}`` (rad).

    Returns:
        gtsam.Pose3: the pose in the LIGnav local frame.
    """
    w, x, y, z = euler_to_quaternion(float(msg.attitude.roll),
                                     float(msg.attitude.pitch),
                                     float(msg.attitude.yaw))
    return gtsam.Pose3(
        gtsam.Rot3.Quaternion(w, x, y, z),
        gtsam.Point3(float(msg.position.x), float(msg.position.y), float(msg.position.z)))


class LIGnavAnchor(object):
    """Fixed transform world_ned ← LIGnav local frame, set from ground truth once.

    Ground truth is latched continuously; the transform is fixed by the first
    `to_world` call that finds a ground-truth pose and never changes after.
    """

    def __init__(self):
        self.ground_truth = None  # gtsam.Pose3, latest ground truth (world_ned)
        self.T0 = None            # gtsam.Pose3, world_ned <- LIGnav local frame

    def latch_ground_truth(self, pose3: gtsam.Pose3) -> None:
        """Keep the latest ground-truth pose for the anchor.

        Args:
            pose3 (gtsam.Pose3): ground-truth pose in world_ned
        """
        self.ground_truth = pose3

    def to_world(self, local: gtsam.Pose3) -> Optional[gtsam.Pose3]:
        """Map a local-frame pose to world_ned, fixing the anchor on first use.

        Args:
            local (gtsam.Pose3): pose in the LIGnav local frame

        Returns:
            gtsam.Pose3 in world_ned, or None while no ground truth has arrived
            (the caller skips that frame).
        """
        if self.T0 is None:
            if self.ground_truth is None:
                return None
            self.T0 = self.ground_truth.compose(local.inverse())
        return self.T0.compose(local)
