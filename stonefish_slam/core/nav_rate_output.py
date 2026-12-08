"""SLAM pose at the navigation rate: the latest optimized keyframe ⊕ the navigation since it.

The factor graph moves only when a keyframe has been processed (feature extraction,
FFT, ICP, graph update, and loop / camera factors when they are on), which takes longer
than the gap between sonar frames. Publishing the pose from that path stopped the output
for every keyframe (live replay of evaluation recording B: gaps up to 3.5 s, then jumps
up to 2.1 m). REP-105 splits the job in two: navigation is continuous and drifts, the
map correction is discrete and removes the drift. Here the correction is the latest
keyframe — its optimized pose and the navigation pose at its own stamp — and every
navigation sample is published as

    pose = keyframe.pose ⊕ (keyframe.nav ⊖ nav_now)        (SE(2): x, y, yaw)

with height, roll and pitch taken from the navigation sample. That is exactly what the
per-frame output computed for a sonar frame that was not a keyframe (`Keyframe.update`),
now at the navigation rate and on a thread of its own. The correction changes when an
optimization finishes.

`NavRateOutput` is written by the keyframe thread and read by the navigation thread. One
lock guards one reference, so a reader always gets the pose, the navigation pose and the
covariance of the same keyframe.
"""
import threading

from stonefish_slam.utils.conversions import n2g, pose322


def compose_output_pose(kf_pose, kf_nav_pose, nav_pose3):
    """The SLAM pose at one navigation sample.

    Args:
        kf_pose (gtsam.Pose2): the latest keyframe's optimized pose (world_ned)
        kf_nav_pose (gtsam.Pose2): the navigation pose at that keyframe's stamp
        nav_pose3 (gtsam.Pose3): the navigation sample, in the frame of `kf_nav_pose`

    Returns:
        gtsam.Pose3: x, y, yaw of kf_pose ⊕ (kf_nav_pose ⊖ nav_now); z, roll, pitch of the
        navigation sample (SLAM estimates none of them) — the lifting `Keyframe.update` does.
    """
    pose = kf_pose.compose(kf_nav_pose.between(pose322(nav_pose3)))
    r = nav_pose3.rotation()
    return n2g((pose.x(), pose.y(), nav_pose3.z(), r.roll(), r.pitch(), pose.theta()), "Pose3")


class NavRateOutput(object):
    """The reference the navigation-rate output composes on, shared by two threads."""

    def __init__(self):
        self._lock = threading.Lock()
        self._reference = None          # (kf pose, kf navigation pose, covariance) of one keyframe

    def set_reference(self, kf_pose, kf_nav_pose, covariance) -> None:
        """The keyframe thread, after an optimization: the latest keyframe.

        Args:
            kf_pose (gtsam.Pose2): its optimized pose. gtsam poses are not changed in place
                here (`Keyframe.update` assigns new ones), so they are kept as they are.
            kf_nav_pose (gtsam.Pose2): the navigation pose at its stamp
            covariance: 36 values, row-major 6x6, published as they are (copied)
        """
        reference = (kf_pose, kf_nav_pose, tuple(covariance))
        with self._lock:
            self._reference = reference

    def pose_at(self, nav_pose3):
        """The navigation thread: the SLAM pose at one navigation sample.

        Args:
            nav_pose3 (gtsam.Pose3): the navigation sample

        Returns:
            ``(gtsam.Pose3, list covariance)``, or None before the first keyframe.
        """
        with self._lock:
            reference = self._reference
        if reference is None:
            return None
        kf_pose, kf_nav_pose, covariance = reference
        return compose_output_pose(kf_pose, kf_nav_pose, nav_pose3), list(covariance)
