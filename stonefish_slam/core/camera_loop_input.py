#!/usr/bin/env python3
"""ROS wiring of the camera loop source (core/camera_place_recognition.py).

The SLAM node creates one ``CameraLoopInput`` together with the loop module (loop.enable, slam mode,
odom_type 'odometry'). It subscribes to the left image, its CameraInfo and the dead-reckoning odometry,
buffering a few seconds; image callbacks only store the message. At each keyframe the image nearest
the keyframe stamp whose instant the dead-reckoning buffer covers is decoded and handed to
``CameraPlaceRecognition.add`` with the altitude, the dead-reckoning attitude's roll and pitch at the
image instant (the IMU's) and D = the keyframe's own dead-reckoning pose (the node's navigation pairing)
to the dead-reckoning pose at the image instant. The subscriptions share the node's default callback
group with the keyframe processing, so during a keyframe they lag by up to its duration: in the first
live replay, which took D from the buffer at both instants, 95 of 110 keyframes found no buffered pose. When no image arrives nothing is added: the camera is never a candidate
source and the loop module runs on the sonar alone. Runtime inputs only — no ground truth.
"""

import os
import time
from collections import deque

import cv2
import gtsam
import numpy as np
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image

from stonefish_slam.core.camera_place_recognition import CameraPlaceRecognition, Vocabulary, level_from_body
from stonefish_slam.core.camera_vo_input import PoseBuffer, _decode, _stamp_s
from stonefish_slam.core.visual_odometry import CameraRig


def nearest_covered(images, t: float, pose_at):
    """(stamp, message, world <- body at the stamp) of the image nearest t whose instant pose_at
    covers, or None. images: (stamp, message) pairs; pose_at(stamp) -> 4x4 or None."""
    for t_img, msg in sorted(images, key=lambda e: abs(e[0] - t)):
        T = pose_at(t_img)
        if T is not None:
            return t_img, msg, T
    return None


def default_vocabulary() -> str:
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('stonefish_slam'), 'config', 'camera_vocabulary.npz')


class CameraLoopInput:
    """Subscriptions and the per-keyframe camera entry of the loop module's camera source."""

    BUFFER_SECONDS = 3.0   # images and dead reckoning kept (keyframe callback latency bound)

    def __init__(self, node, odom_topic: str, qos):
        d = node.declare_parameter
        d('loop.camera.image_topic', '/bluerov2/stereo/left/image_color')
        d('loop.camera.camera_info_topic', '/bluerov2/stereo/left/camera_info')
        d('loop.camera.camera_xyz', [0.30, -0.06, 0.0])       # m, body FRD (left camera)
        d('loop.camera.camera_rpy', [1.0472, 0.0, 1.571])     # Stonefish rpy of the optical frame
        d('loop.camera.vocabulary', '')                         # '' = share/stonefish_slam/config/camera_vocabulary.npz
        d('loop.camera.ground_sigma', 0.503)
        d('loop.camera.covariance_scale', 0.353)
        d('loop.camera.alpha', 0.001)
        d('loop.camera.top_k', 5)
        g = lambda k: node.get_parameter(k).value  # noqa: E731
        self.log = node.get_logger()
        self.xyz = np.asarray(g('loop.camera.camera_xyz'), np.float64)
        self.rpy = np.asarray(g('loop.camera.camera_rpy'), np.float64)
        path = g('loop.camera.vocabulary') or default_vocabulary()
        self.recognition = CameraPlaceRecognition(
            Vocabulary.load(path), g('loop.camera.ground_sigma'), g('loop.camera.covariance_scale'),
            alpha=g('loop.camera.alpha'), top_k=g('loop.camera.top_k'),
            null_per_attempt=g('loop.null_per_attempt'))
        self.images = deque()
        self.dr = PoseBuffer(self.BUFFER_SECONDS)
        self.count = dict(keyframes=0, added=0, no_image=0, no_pose=0, no_floor=0, error=0)
        node.create_subscription(CameraInfo, g('loop.camera.camera_info_topic'), self._on_info, qos)
        node.create_subscription(Image, g('loop.camera.image_topic'), self._on_image, qos)
        node.create_subscription(Odometry, odom_topic, self._on_odom, qos)
        self.log.info(f"loop camera: {g('loop.camera.image_topic')}, vocabulary {path}, ground_sigma "
                      f"{self.recognition.ground_sigma} m, covariance_scale {self.recognition.cov_scale}, "
                      f"alpha {self.recognition.alpha}, top_k {self.recognition.top_k}")

    def _on_info(self, msg: CameraInfo) -> None:
        if self.recognition.ground is None:
            rig = CameraRig(msg.k, msg.width, msg.height, [self.xyz], [self.rpy])
            self.recognition.set_camera(rig.K, rig.T_bc[0])

    def _on_image(self, msg) -> None:
        t = _stamp_s(msg.header.stamp)
        self.images.append((t, msg))
        while self.images and self.images[0][0] < t - self.BUFFER_SECONDS:
            self.images.popleft()

    def _on_odom(self, msg: Odometry) -> None:
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.dr.add(_stamp_s(msg.header.stamp), (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))

    def keyframe(self, key: int, t_kf: float, altitude, dr_pose: gtsam.Pose2) -> bool:
        """Hand keyframe ``key``'s image to the place recognition (call before the loop attempt).

        Any failure is counted and logged, never raised: the camera must not take the SLAM callback
        down (the loop module's own boundary, LoopClosure.on_keyframe)."""
        self.count['keyframes'] += 1
        t0 = time.perf_counter()
        try:
            return self._keyframe(key, t_kf, altitude, dr_pose)
        except Exception as e:  # noqa: BLE001 — module boundary: count, log, keep the node alive
            self.count['error'] += 1
            self.log.warn(f"[LOOPCAM] keyframe {key} error {type(e).__name__}: {e}")
            return False
        finally:
            self.recognition.last_add_s = time.perf_counter() - t0

    def _keyframe(self, key: int, t_kf: float, altitude, dr_pose: gtsam.Pose2) -> bool:
        if not self.images or self.recognition.ground is None:
            self.count['no_image'] += 1
            return False
        pick = nearest_covered(self.images, t_kf, self.dr.at)
        if pick is None:
            self.count['no_pose'] += 1
            return False
        _, msg, T_img = pick
        img = _decode(msg)
        gray = img[..., 0] if img.shape[2] == 1 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        D = dr_pose.between(gtsam.Pose2(float(T_img[0, 3]), float(T_img[1, 3]),
                                        float(np.arctan2(T_img[1, 0], T_img[0, 0]))))
        ok = self.recognition.add(key, gray, altitude, level_from_body(T_img[:3, :3]), D)
        self.count['added' if ok else 'no_floor'] += 1
        return ok
