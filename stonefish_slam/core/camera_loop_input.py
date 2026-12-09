#!/usr/bin/env python3
"""ROS wiring of the camera loop source (core/camera_place_recognition.py).

The SLAM node asks ``CameraLoopInput.create`` for one together with the loop module (loop.enable,
slam mode, odom_type 'odometry'). It is None — the loop module runs on the sonar alone — when
``loop.camera.image_topic`` is empty or the vocabulary cannot be read (logged as an error). Otherwise
it subscribes to the left image and its CameraInfo, buffering the images back to the last keyframe
processed (at most the navigation pairing's 30 s history, ``HISTORY_S``); image callbacks only store the
message (and count it: ``count['received']``, the arrival rate in the node's [INSTR] line; ``count['lost']``,
the images the middleware reports lost in transport). The buffer used to keep the 3 s before the newest
image: once the images arrived on time, a keyframe processed more than 3 s behind the stream found its own
image gone (live replays 12-09 at server load ~40: 72 and 44 % of keyframes with an image, the rest
`no_pose` / `stale`). Each keyframe logs ``[CAMIN] key ahead_s buffered received lost span_s`` — how far
it is processed behind the image stream.
Both subscriptions are in a callback group of their own, which the node spins on a thread of its own
(core/slam.py main). In the default group, behind the sonar and keyframe callbacks, an image reached
27-48 of 266-311 keyframes, with fewer than two buffered at about two thirds of them (live replays
12-09, lawnmower r3/r4, server load 37-49). The buffer is shared with the keyframe thread under a
lock. The calibration recordings' null pool (``loop.camera.null_prior``, '' = the package's
config/camera_null_prior.npz, 'none' = no prior) tests candidates until the run's own pool is ready;
unreadable, or drawn under other conditions than this run's (``load_null_prior``: gate, top_k,
vocabulary, ORB feature count, bird's-eye grid), it is an error in the log and the run waits for its own
pool as before. Poses come from the node's own navigation pairing (``SonarNavPairer.pose_at``: the
dead-reckoning samples the keyframes are paired with, 30 s of history). At each keyframe the image
nearest the keyframe stamp that the history covers is decoded and handed to
``CameraPlaceRecognition.add`` with the altitude, the navigation attitude's roll and pitch at the
image instant (the IMU's), D = the keyframe's navigation pose to the one at the image instant, and D's
covariance: the navigation increment's random walk over |image - keyframe| (``odom_noise_density``; the
graph's navigation factor uses it only when the navigation reports no covariance and ``odom_heading_sigma`` is
0 — the ponytail note in ``_keyframe``). However far the image lies from the keyframe it is used, with that
wider covariance — the earlier rule that dropped an image more than one image period away was a hand
threshold, and at server load ~40 it dropped a third of the keyframes (tracks/camera-loop.md §12.4, §13).
(A dead-reckoning subscription of this input's own, in the
default callback group with the keyframe processing, lagged behind it: live replay 12-08, 95 of 110
and then 28 of 73 keyframes without a pose.) When no image arrives nothing is added. Runtime inputs
only — no ground truth.
"""

import bisect
import os
import threading
import time
import zipfile
from collections import deque

import cv2
import gtsam
import numpy as np
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos_event import SubscriptionEventCallbacks
from sensor_msgs.msg import CameraInfo, Image

from stonefish_slam.core.camera_place_recognition import (CameraPlaceRecognition, Vocabulary, level_from_body,
                                                           load_null_prior)
from stonefish_slam.core.camera_vo_input import _decode, _stamp_s
from stonefish_slam.core.scan_match_covariance import random_walk_covariance
from stonefish_slam.core.visual_odometry import CameraRig


def nearest_covered(images, t: float, pose_at):
    """(stamp, message, world <- body at the stamp) of the image nearest t whose instant pose_at
    covers, or None. images: (stamp, message) pairs; pose_at(stamp) -> 4x4 or None."""
    for t_img, msg in sorted(images, key=lambda e: abs(e[0] - t)):
        T = pose_at(t_img)
        if T is not None:
            return t_img, msg, T
    return None


def default_config(name: str) -> str:
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('stonefish_slam'), 'config', name)


def default_vocabulary() -> str:
    return default_config('camera_vocabulary.npz')


class CameraLoopInput:
    """Subscriptions and the per-keyframe camera entry of the loop module's camera source."""

    # Images are kept back to the last keyframe processed (no later keyframe is nearer to an older one), so the
    # buffer reaches as far back as the keyframe processing runs behind the image stream.
    # ponytail: ceiling = the navigation pairing's history (lignav.SonarNavPairer buffer_s, 30 s): an image further
    # back than that has no navigation pose to be placed with (`no_pose`). Memory at that ceiling: 30 s x 10 Hz x
    # 921,600 B (the simulator's 640x480 rgb8 left image) = 276 MB resident. Upgrade path if that is too much on the
    # vehicle: keep only the image nearest each sonar frame still waiting in the pairing, or its grayscale.
    HISTORY_S = 30.0

    @classmethod
    def create(cls, node, qos, pose3_at):
        """Declare loop.camera.*; the input, or None (empty image topic / unreadable vocabulary).

        pose3_at(stamp_ns) -> gtsam.Pose3 (navigation, world <- body) or None: SonarNavPairer.pose_at."""
        d = node.declare_parameter
        d('loop.camera.image_topic', '/bluerov2/stereo/left/image_color')   # '' = no camera source
        d('loop.camera.camera_info_topic', '/bluerov2/stereo/left/camera_info')
        d('loop.camera.camera_xyz', [0.30, -0.06, 0.0])       # m, body FRD (left camera)
        d('loop.camera.camera_rpy', [1.0472, 0.0, 1.571])     # Stonefish rpy of the optical frame
        d('loop.camera.vocabulary', '')                         # '' = share/stonefish_slam/config/camera_vocabulary.npz
        d('loop.camera.ground_sigma', 0.503)
        d('loop.camera.covariance_scale', 0.0369)
        d('loop.camera.scale_sigma', 0.129)
        d('loop.camera.tolerance', 1.0)                         # m: the project's correct-loop bound (PLAN §2.1)
        d('loop.camera.null_prior', '')    # '' = share/stonefish_slam/config/camera_null_prior.npz, 'none' = no prior
        d('loop.camera.top_k', 5)
        g = lambda k: node.get_parameter(k).value  # noqa: E731
        log = node.get_logger()
        if not g('loop.camera.image_topic'):
            log.info('loop camera: off (loop.camera.image_topic is empty) — sonar loops only')
            return None
        path = g('loop.camera.vocabulary') or default_vocabulary()
        try:
            voc = Vocabulary.load(path)
        except (OSError, ValueError, KeyError, EOFError, zipfile.BadZipFile) as e:
            log.error(f'loop camera: off — vocabulary {path} unreadable ({type(e).__name__}: {e}); sonar loops only')
            return None
        rec = CameraPlaceRecognition(voc, g('loop.camera.ground_sigma'), g('loop.camera.covariance_scale'),
                                     confidence=g('loop.confidence'), top_k=g('loop.camera.top_k'),
                                     scale_sigma=g('loop.camera.scale_sigma'), tolerance=g('loop.camera.tolerance'),
                                     mount=[*g('loop.camera.camera_xyz'), *g('loop.camera.camera_rpy')])
        prior_path = g('loop.camera.null_prior')
        if prior_path == 'none':
            log.info("loop camera: no null prior (loop.camera.null_prior 'none'); candidates wait for the run's own "
                     "null pool")
        else:
            prior_path = prior_path or 'camera_null_prior.npz'
            try:
                prior_path = g('loop.camera.null_prior') or default_config('camera_null_prior.npz')
                prior, why = load_null_prior(prior_path, rec)
            except (OSError, ValueError, KeyError, EOFError, zipfile.BadZipFile) as e:
                prior, why = None, f'{prior_path} unreadable ({type(e).__name__}: {e})'
            if prior is None:
                log.error(f"loop camera: null prior not used — {why}; candidates wait for the run's own null pool")
            rec.use_null_prior(prior)
        # D's covariance: the random-walk density of the navigation increment (declared by the node; see the
        # ponytail note in _keyframe for how it differs from the graph's model in the default setting)
        return cls(node, qos, pose3_at, rec, path, nav_density=g('odom_noise_density'))

    def __init__(self, node, qos, pose3_at, recognition: CameraPlaceRecognition, vocabulary_path: str = '',
                 nav_density=None):
        g = lambda k: node.get_parameter(k).value  # noqa: E731
        self.log = node.get_logger()
        self.xyz = np.asarray(g('loop.camera.camera_xyz'), np.float64)
        self.rpy = np.asarray(g('loop.camera.camera_rpy'), np.float64)
        self.recognition = recognition
        self.images = deque()
        self._lock = threading.Lock()   # the image buffer: image thread appends, keyframe thread reads
        self._t_done = None             # stamp of the last keyframe processed
        self._t_first = None            # first image stamp received (with `received`: images missing in the stream)
        self.pose3_at = pose3_at
        self.nav_density = np.zeros(3) if nav_density is None else np.asarray(nav_density, np.float64)
        # received: images that reached the callback; lost: images the middleware reports lost in transport
        self.count = dict(keyframes=0, added=0, no_image=0, no_pose=0, no_floor=0, error=0, received=0, lost=0)
        group = MutuallyExclusiveCallbackGroup()   # not the default group: the keyframe processing is there
        node.create_subscription(CameraInfo, g('loop.camera.camera_info_topic'), self._on_info, qos,
                                 callback_group=group)
        node.create_subscription(Image, g('loop.camera.image_topic'), self._on_image, qos, callback_group=group,
                                 event_callbacks=SubscriptionEventCallbacks(message_lost=self._on_lost))
        r = recognition
        self.log.info(f"loop camera: {g('loop.camera.image_topic')}, vocabulary {vocabulary_path}, ground_sigma "
                      f"{r.ground_sigma} m (gate {r.gate:.3f} m), covariance_scale {r.cov_scale}, scale_sigma "
                      f"{r.scale_sigma}, tolerance {r.tolerance} m, alpha {r.alpha:.4f} (null minimum {r.null_min}, "
                      f"prior {len(r.null_prior)}), top_k {r.top_k}")

    def _on_info(self, msg: CameraInfo) -> None:
        if self.recognition.ground is None:
            rig = CameraRig(msg.k, msg.width, msg.height, [self.xyz], [self.rpy])
            self.recognition.set_camera(rig.K, rig.T_bc[0])

    def _prune(self, t: float) -> None:
        """Drop the images stamped before t."""
        while self.images and self.images[0][0] < t:
            self.images.popleft()

    def _on_image(self, msg) -> None:
        t = _stamp_s(msg.header.stamp)
        with self._lock:
            if (self.images and t < self.images[0][0]) or (self._t_done is not None and t < self._t_done):
                # time went back past everything buffered or processed (the same bag played again with the node
                # alive): the buffered images, the last keyframe processed and the first stamp belong to the old
                # timeline — start them again, or the old images at the front are never pruned (review 12-09:
                # 7,070 images, 6.5 GB)
                # ponytail: from stamps alone, one image later than the processing lag (2-3 s at server load ~40)
                # cannot be told from a rewind without a threshold — it empties the buffer and the next 1-2 keyframes
                # lose their images. Upgrade: the node's clock jump callback (rclpy Clock.create_jump_callback with
                # a JumpThreshold on backward jumps, as /clock goes back on a replay) resets the buffer instead.
                self.images.clear()
                self._t_done = self._t_first = None
            if self.images and t < self.images[-1][0]:
                # a late image (stamps out of order: two neighbours swapped, a second writer): in its place — it may
                # be a keyframe's own image, and the prunes need the stamps in order (third review 12-09)
                bisect.insort(self.images, (t, msg), key=lambda e: e[0])
            else:
                self.images.append((t, msg))
            self.count['received'] += 1
            if self._t_first is None:
                self._t_first = t
            self._prune(t - self.HISTORY_S)

    def _on_lost(self, status) -> None:
        self.count['lost'] = status.total_count

    def _pose(self, t: float):
        p = self.pose3_at(int(round(t * 1e9)))
        return None if p is None else np.asarray(p.matrix())

    def keyframe(self, key: int, t_kf: float, altitude, dr_pose: gtsam.Pose2) -> bool:
        """Hand keyframe ``key``'s image to the place recognition (call before the loop attempt).

        Any failure is counted and logged, never raised: the camera must not take the SLAM callback
        down (the loop module's own boundary, LoopClosure.on_keyframe)."""
        self.count['keyframes'] += 1
        t0 = time.perf_counter()
        self.recognition.last_dt_img = float('nan')
        try:
            return self._keyframe(key, t_kf, altitude, dr_pose)
        except Exception as e:  # noqa: BLE001 — module boundary: count, log, keep the node alive
            self.count['error'] += 1
            self.log.warn(f"[LOOPCAM] keyframe {key} error {type(e).__name__}: {e}")
            return False
        finally:
            self.recognition.last_add_s = time.perf_counter() - t0

    def _keyframe(self, key: int, t_kf: float, altitude, dr_pose: gtsam.Pose2) -> bool:
        with self._lock:
            if self._t_done is not None and t_kf >= self._t_done:   # (earlier: time went back, a bag played again)
                self._prune(self._t_done)
            images = list(self.images)
            t_first = self._t_first
            self._t_done = t_kf     # under the lock: the image thread resets it when time goes back
        # how far this keyframe is processed behind the image stream, and the stream so far (images missing =
        # span x rate + 1 - received, of which `lost` in transport)
        self.log.info(f"[CAMIN] key={key} ahead_s={(images[-1][0] - t_kf) if images else float('nan'):.2f} "
                      f"buffered={len(images)} received={self.count['received']} lost={self.count['lost']} "
                      f"span_s={(images[-1][0] - t_first) if images and t_first is not None else float('nan'):.2f}")
        if not images or self.recognition.ground is None:
            self.count['no_image'] += 1
            return False
        pick = nearest_covered(images, t_kf, self._pose)
        if pick is None:
            self.count['no_pose'] += 1
            return False
        t_img, msg, T_img = pick
        self.recognition.last_dt_img = t_img - t_kf
        img = _decode(msg)
        gray = img[..., 0] if img.shape[2] == 1 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        D = dr_pose.between(gtsam.Pose2(float(T_img[0, 3]), float(T_img[1, 3]),
                                        float(np.arctan2(T_img[1, 0], T_img[0, 0]))))
        # ponytail: D's covariance is the random-walk density model alone, not the graph's model in the default
        # setting. (1) The navigation's reported covariance is not used: the graph takes the increment's position
        # part from P(t_j) - P(t_i) when the navigation reports one (it grows over a DVL dropout); the pairing
        # does not hand the image instant's P here. (2) With odom_heading_sigma > 0 (default 4.36e-3) the graph
        # holds heading by a unary factor per keyframe: relative heading sigma sqrt(2) sigma_h = 6.17e-3 rad at
        # any |dt|, where the random walk gives 6.17e-3 sqrt(|dt|) — 3-6x optimistic at 0.03-0.1 s (about 4-6 cm
        # over a 6 m baseline, small against the camera's 0.17-0.33 m), conservative beyond 1 s. Upgrade: the
        # pairing returns the navigation covariance with the pose (increment_position_covariance, as
        # slam._navigation_increment_cov) and yaw takes 2 sigma_h^2 when the heading factor is on; a model change
        # re-runs the pre-live gate and the live judgement (krit tracks/camera-loop.md §13).
        ok = self.recognition.add(key, gray, altitude, level_from_body(T_img[:3, :3]), D,
                                  random_walk_covariance(self.nav_density, abs(t_img - t_kf)))
        self.count['added' if ok else 'no_floor'] += 1
        return ok
