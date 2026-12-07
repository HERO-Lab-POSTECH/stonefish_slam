"""nav_interfaces/LIGnav → pose (the /lig_nav input of the v2.7 scenario).

LIGnav is dead reckoning in a **local frame** whose origin is wherever the
navigator started. By default SLAM uses it in that frame as is: no ground truth
anywhere in the estimation path, which is the only mode that carries over to
tank and sea runs. Evaluation then aligns the first pose (scripts/
run_v2_7_scenario.sh runs traj_2d_error_accumulator with align_first_pose).

`LIGnavAnchor` is the **privileged, opt-in** alternative from 김민종's colcon_ws2
(08-26~27 work, received 2026-12-07): pin the local frame to world_ned with a
fixed transform T0 = W(t0) · L(t0)⁻¹ taken from ground truth, after which
world = T0 · L(t). Relative motion is preserved exactly — only the frame moves.
It exists for evaluation and multi-institution integration, never for runs
that would not have ground truth. Ground truth is buffered and **interpolated at
the LIGnav stamp** t0 rather than taking whichever ground-truth message arrived
last, which can be seconds off when two bags are played side by side.

Pure gtsam + numpy, testable without rclpy (test/test_lignav.py); the ROS
message assembly is in `core/slam.py`.
"""
from collections import deque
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


def _pose_gap(a: gtsam.Pose3, b: gtsam.Pose3) -> Tuple[float, float]:
    """(translation m, rotation deg) between two poses."""
    d = a.between(b)
    return (float(np.linalg.norm(d.translation())),
            float(np.degrees(np.linalg.norm(gtsam.Rot3.Logmap(d.rotation())))))


class LIGnavAnchor(object):
    """PRIVILEGED: world_ned ← LIGnav local frame, fixed once from ground truth.

    Evaluation and multi-institution integration only — see the module docstring.
    Ground truth is kept for `buffer_s` seconds of stamps; the transform is fixed
    by the first `to_world` call whose stamp falls between two buffered ground-truth
    samples, and never changes after.
    """

    def __init__(self, buffer_s: float = 30.0):
        self._gt = deque()                    # (stamp_ns, gtsam.Pose3), increasing stamps
        self._buffer_ns = int(buffer_s * 1e9)
        self.T0 = None                        # gtsam.Pose3, world_ned <- LIGnav local frame
        self.residual = None                  # dict, set when T0 is fixed (see ground_truth_at)

    def add_ground_truth(self, stamp_ns: int, pose3: gtsam.Pose3) -> None:
        """Buffer one ground-truth pose (world_ned). Out-of-order stamps are ignored.

        Args:
            stamp_ns (int): header stamp, ns
            pose3 (gtsam.Pose3): ground-truth pose
        """
        if self._gt and stamp_ns <= self._gt[-1][0]:
            return
        self._gt.append((stamp_ns, pose3))
        while self._gt[0][0] < stamp_ns - self._buffer_ns:
            self._gt.popleft()

    def ground_truth_at(self, stamp_ns: int):
        """Ground truth interpolated at `stamp_ns`, with how far that is from the samples.

        Translation is interpolated linearly, rotation by slerp, between the two
        buffered samples around the stamp.

        Args:
            stamp_ns (int): the LIGnav stamp, ns

        Returns:
            ``(pose3, residual)`` or None when the stamp is not between two buffered
            samples (ground truth not there yet, or already dropped). ``residual``:
            ``dt_prev_s``/``dt_next_s`` to the bracketing samples, and the translation
            (m) / rotation (deg) between the interpolated pose and the nearest sample
            (``nearest_*``) and the newest buffered sample (``latest_*`` — what
            anchoring on the last-received ground truth would have used).
        """
        if len(self._gt) < 2 or not self._gt[0][0] <= stamp_ns <= self._gt[-1][0]:
            return None
        for (t0, p0), (t1, p1) in zip(self._gt, list(self._gt)[1:]):
            if t0 <= stamp_ns <= t1:
                break
        alpha = (stamp_ns - t0) / (t1 - t0)
        trans = (1.0 - alpha) * np.asarray(p0.translation()) + alpha * np.asarray(p1.translation())
        pose = gtsam.Pose3(p0.rotation().slerp(alpha, p1.rotation()), gtsam.Point3(*trans))
        nearest = p0 if alpha <= 0.5 else p1
        n_trans, n_rot = _pose_gap(pose, nearest)
        l_trans, l_rot = _pose_gap(pose, self._gt[-1][1])
        return pose, {
            'dt_prev_s': (stamp_ns - t0) * 1e-9, 'dt_next_s': (t1 - stamp_ns) * 1e-9,
            'nearest_trans_m': n_trans, 'nearest_rot_deg': n_rot,
            'latest_trans_m': l_trans, 'latest_rot_deg': l_rot,
        }

    def to_world(self, local: gtsam.Pose3, stamp_ns: int) -> Optional[gtsam.Pose3]:
        """Map a local-frame pose to world_ned, fixing the anchor on first use.

        Args:
            local (gtsam.Pose3): pose in the LIGnav local frame
            stamp_ns (int): its stamp, ns

        Returns:
            gtsam.Pose3 in world_ned, or None while the anchor cannot be fixed yet
            (no ground truth around this stamp) — the caller skips that frame.
        """
        if self.T0 is None:
            found = self.ground_truth_at(stamp_ns)
            if found is None:
                return None
            ground_truth, self.residual = found
            self.T0 = ground_truth.compose(local.inverse())
        return self.T0.compose(local)
