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

``loop.camera.method`` 'stereo' registers learned stereo features instead of the bird's-eye floor
(core/stereo_camera_backend.py). The entry then takes two images, as the offline experiment did: the item
image — the one above, nearest the keyframe stamp, for the word vector, the footprint and D's covariance — and
the stereo image, the left image nearest ``stamp - loop.camera.stereo_time_offset`` (tau, -0.028 s: the camera
latency the offline experiment used, feat2.py --tau) with its right partner (the right image nearest the left's
stamp and within half the left image period), for the registration; their D (the navigation at the image's content
instant, stamp + tau), level <- body (the navigation attitude's roll and pitch at the image's stamp) and T_rl (the
right camera at its own stamp, the gyro's rotation and the navigation's translation between the two stamps; the
navigation attitude's difference without gyro samples) are its own, the same two images when the two rules pick
one — each at the time the offline experiment read it (feat2.py). Without a right partner, or a navigation pose at
either stamp of the pair, there is no stereo frame (the pair is not attempted; ``count['no_right']``,
``['right_too_far']``, ``['no_motion']``): a synchronous rectified pair is never assumed. The right image, the IMU
and the camera mounts are ``camera_vo.*``'s, read here, not declared twice; tau is this input's own key — with tau 0
the two rules pick the same image and the experiment's two-image rule is gone, and ``camera_vo.time_offset`` (0.0,
never run at -0.028) is not moved for it. The stereo method needs torch, LightGlue, a CUDA device and the weights
on disk: without them the camera source is off (an error in the log), never silently the bird's-eye method.
"""

import bisect
import math
import os
import threading
import time
import zipfile
from collections import deque

import cv2
import gtsam
import numpy as np
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.exceptions import ParameterAlreadyDeclaredException
from rclpy.qos_event import SubscriptionEventCallbacks
from sensor_msgs.msg import CameraInfo, Image, Imu

from stonefish_slam.core.camera_place_recognition import (CameraPlaceRecognition, Vocabulary, level_from_body,
                                                           load_null_prior)
from stonefish_slam.core.camera_vo_input import GyroBuffer, _decode, _stamp_s
from stonefish_slam.core.scan_match_covariance import random_walk_covariance
from stonefish_slam.core.visual_odometry import CameraRig, right_from_left


def nearest_covered(images, t: float, pose_at):
    """(stamp, message, world <- body at the stamp) of the image nearest t whose instant pose_at
    covers, or None. images: (stamp, message) pairs; pose_at(stamp) -> 4x4 or None."""
    for t_img, msg in sorted(images, key=lambda e: abs(e[0] - t)):
        T = pose_at(t_img)
        if T is not None:
            return t_img, msg, T
    return None


def _declare_once(node, name, default) -> None:
    """declare_parameter unless another input of the node (camera_vo) has declared it with the same default."""
    try:
        node.declare_parameter(name, default)
    except ParameterAlreadyDeclaredException:
        pass


def _gray(msg) -> np.ndarray:
    img = _decode(msg)
    return img[..., 0] if img.shape[2] == 1 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)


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
        d('loop.camera.method', 'ground')         # 'ground' = the bird's-eye floor, 'stereo' = learned stereo features
        d('loop.camera.stereo_cov_scale', 21.36)  # stereo: the BA covariance's multiplier (see config/slam.yaml)
        d('loop.camera.stereo_time_offset', -0.028)   # stereo: tau, s — image content = stamp + tau (config/slam.yaml)
        d('loop.camera.device', 'auto')           # stereo: 'auto' (CUDA, else off), 'cuda', 'cpu'
        d('loop.camera.max_keypoints', 2048)
        d('loop.camera.detector_resize', 1024)
        d('loop.camera.torch_threads', 2)
        d('loop.camera.weights_dir', '')          # stereo: '' = TORCH_HOME; <dir>/checkpoints/<weights>.pth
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
        method = g('loop.camera.method')
        backend = None
        if method == 'stereo':
            # the right image, the IMU and the two mounts are camera_vo's (declared there when it is on, here
            # otherwise — same defaults); the camera latency tau is loop.camera.stereo_time_offset
            _declare_once(node, 'camera_vo.image_topics', ['/bluerov2/stereo/left/image_color',
                                                           '/bluerov2/stereo/right/image_color'])
            _declare_once(node, 'camera_vo.imu_topic', '/bluerov2/imu')
            _declare_once(node, 'camera_vo.camera_xyz', [0.30, -0.06, 0.0, 0.30, 0.06, 0.0])
            _declare_once(node, 'camera_vo.camera_rpy', [1.0472, 0.0, 1.571, 1.0472, 0.0, 1.571])
            if len(g('camera_vo.image_topics')) < 2:
                log.error('loop camera: off — loop.camera.method stereo needs camera_vo.image_topics = [left, right]; '
                          'sonar loops only')
                return None
            bad = cls._stereo_value_error(g)
            if bad:
                log.error(f'loop camera: off — {bad}; sonar loops only')
                return None
            backend = cls._stereo_backend(g, log)
            if backend is None:
                return None
        elif method != 'ground':
            log.error(f"loop camera: off — loop.camera.method '{method}' is not 'ground' or 'stereo'; sonar loops only")
            return None
        rec = CameraPlaceRecognition(voc, g('loop.camera.ground_sigma'), g('loop.camera.covariance_scale'),
                                     confidence=g('loop.confidence'), top_k=g('loop.camera.top_k'),
                                     scale_sigma=g('loop.camera.scale_sigma'), tolerance=g('loop.camera.tolerance'),
                                     mount=[*g('loop.camera.camera_xyz'), *g('loop.camera.camera_rpy')],
                                     backend=backend)
        prior_path = g('loop.camera.null_prior')
        if method == 'stereo':
            # the calibration runs' pool is the bird's-eye method's null; the stereo method has none yet (a pool drawn
            # by one method is refused by the other, null_conditions) — it waits for the run's own
            if prior_path not in ('', 'none'):
                log.warn(f"loop camera: loop.camera.null_prior {prior_path} ignored — the stereo method has no prior pool")
            log.info("loop camera: stereo — no null prior; candidates wait for the run's own null pool")
        elif prior_path == 'none':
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

    @staticmethod
    def _stereo_value_error(g):
        """The first stereo setting whose value cannot be used, as a message naming it and its value, or None. A value
        error is not a missing dependency (``_stereo_backend``): the two are told apart in the log."""
        scale, tau = g('loop.camera.stereo_cov_scale'), g('loop.camera.stereo_time_offset')
        if not (math.isfinite(scale) and scale > 0):
            return f"loop.camera.stereo_cov_scale must be a finite number > 0 (the BA covariance's multiplier), got {scale!r}"
        if not math.isfinite(tau):
            return f'loop.camera.stereo_time_offset must be a finite number of seconds, got {tau!r}'
        if g('loop.camera.max_keypoints') <= 0:
            return f"loop.camera.max_keypoints must be > 0 (SuperPoint's keypoint budget), got {g('loop.camera.max_keypoints')!r}"
        if g('loop.camera.detector_resize') <= 0:
            return f"loop.camera.detector_resize must be > 0 px (SuperPoint's resize), got {g('loop.camera.detector_resize')!r}"
        if g('loop.camera.torch_threads') < 1:
            return f"loop.camera.torch_threads must be >= 1, got {g('loop.camera.torch_threads')!r}"
        if g('loop.camera.device') not in ('auto', 'cuda', 'cpu'):
            return f"loop.camera.device must be 'auto', 'cuda' or 'cpu', got {g('loop.camera.device')!r}"
        return None

    @staticmethod
    def _stereo_backend(g, log):
        """The stereo registration backend, or None (logged as an error): torch, LightGlue, a CUDA device and the two
        weight files are all optional dependencies of the package, and without any of them the camera source is off —
        the bird's-eye method does not stand in for it (that would blur which method an evaluation measured). The
        settings' values were checked before (``_stereo_value_error``)."""
        try:
            from stonefish_slam.core.learned_features import LearnedFrontEnd
            from stonefish_slam.core.stereo_camera_backend import StereoRegistration
            front = LearnedFrontEnd(device=g('loop.camera.device'), max_keypoints=g('loop.camera.max_keypoints'),
                                    resize=g('loop.camera.detector_resize'), weights_dir=g('loop.camera.weights_dir'),
                                    torch_threads=g('loop.camera.torch_threads'))
        except Exception as e:  # noqa: BLE001 — a missing optional dependency of any kind: log it, run on the sonar
            log.error(f"loop camera: off — the stereo method cannot start ({type(e).__name__}: {e}); sonar loops "
                      f"only (not replaced by loop.camera.method 'ground')")
            return None
        log.info(f"loop camera: stereo — torch_threads {g('loop.camera.torch_threads')} is torch.set_num_threads, which "
                 f"holds for the whole process, not for this input alone"
                 + (f"; weights_dir {g('loop.camera.weights_dir')!r} is torch.hub's directory for the whole process"
                    if g('loop.camera.weights_dir') else ''))
        return StereoRegistration(front, g('loop.camera.stereo_cov_scale'))

    def __init__(self, node, qos, pose3_at, recognition: CameraPlaceRecognition, vocabulary_path: str = '',
                 nav_density=None):
        g = lambda k: node.get_parameter(k).value  # noqa: E731
        self.log = node.get_logger()
        self.xyz = np.asarray(g('loop.camera.camera_xyz'), np.float64)
        self.rpy = np.asarray(g('loop.camera.camera_rpy'), np.float64)
        self.recognition = recognition
        self.stereo = getattr(getattr(recognition, 'backend', None), 'method', 'ground') == 'stereo'
        self.images = deque()
        self._lock = threading.Lock()   # the image buffer: image thread appends, keyframe thread reads
        self._t_done = None             # stamp of the last keyframe processed
        self._t_first = None            # first image stamp received (with `received`: images missing in the stream)
        self._rig_error_logged = False  # the unusable stereo rig is logged once, not with every CameraInfo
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
        if self.stereo:
            self._init_stereo(node, qos, group)
            self.log.info(f"loop camera: stereo, left {g('loop.camera.image_topic')} right {self.right_topic} imu "
                          f"{self.imu_topic or '(navigation attitude)'}, vocabulary {vocabulary_path}, stereo_cov_scale "
                          f"{r.backend.cov_scale}, stereo_time_offset {self.tau} s, tolerance {r.tolerance} m, alpha "
                          f"{r.alpha:.4f} (null minimum {r.null_min}), top_k {r.top_k}, front end "
                          f"{r.backend.front.conditions()}")
            return
        self.log.info(f"loop camera: {g('loop.camera.image_topic')}, vocabulary {vocabulary_path}, ground_sigma "
                      f"{r.ground_sigma} m (gate {r.gate:.3f} m), covariance_scale {r.cov_scale}, scale_sigma "
                      f"{r.scale_sigma}, tolerance {r.tolerance} m, alpha {r.alpha:.4f} (null minimum {r.null_min}, "
                      f"prior {len(r.null_prior)}), top_k {r.top_k}")

    def _init_stereo(self, node, qos, group) -> None:
        """What the stereo method adds: the right image and the IMU (camera_vo's topics and mounts), tau, their
        buffers, the stereo rig's mounts."""
        g = lambda k: node.get_parameter(k).value  # noqa: E731
        topics = list(g('camera_vo.image_topics'))
        self.right_topic, self.imu_topic = topics[1], g('camera_vo.imu_topic')
        self.tau = float(g('loop.camera.stereo_time_offset'))
        self.vo_xyz = np.asarray(g('camera_vo.camera_xyz'), np.float64).reshape(-1, 3)[:2]
        self.vo_rpy = np.asarray(g('camera_vo.camera_rpy'), np.float64).reshape(-1, 3)[:2]
        if topics[0] != g('loop.camera.image_topic') or not (np.allclose(self.vo_xyz[0], self.xyz) and
                                                             np.allclose(self.vo_rpy[0], self.rpy)):
            self.log.warn(f"loop camera: stereo — loop.camera.image_topic / camera_xyz / camera_rpy differ from "
                          f"camera_vo.image_topics[0] / camera_xyz[:3] / camera_rpy[:3]: the left image and footprint "
                          f"mount are loop.camera's, the stereo pair's are camera_vo's")
        self.right = deque()            # (stamp, message) of the right images, behind the same lock as the left ones
        self.gyro = GyroBuffer(self.HISTORY_S)
        self.count.update(no_stereo_image=0, no_right=0, right_too_far=0, no_motion=0, no_gyro=0)
        node.create_subscription(Image, self.right_topic, self._on_right, qos, callback_group=group)
        if self.imu_topic:
            node.create_subscription(Imu, self.imu_topic, self._on_imu, qos, callback_group=group)

    def _on_info(self, msg: CameraInfo) -> None:
        if self.recognition.ground is None:
            rig = CameraRig(msg.k, msg.width, msg.height, [self.xyz], [self.rpy])
            if self.stereo:
                try:
                    self.recognition.backend.set_rig(CameraRig(msg.k, msg.width, msg.height, self.vo_xyz, self.vo_rpy))
                except ValueError as e:     # a non-rectified pair: no stereo method, the callback must not raise
                    if not self._rig_error_logged:      # every CameraInfo (the image rate) would say it again
                        self._rig_error_logged = True
                        self.log.error(f"loop camera: stereo rig unusable ({e}); no camera entries (said once)")
                    return
            self.recognition.set_camera(rig.K, rig.T_bc[0])

    def _prune(self, t: float) -> None:
        """Drop the images stamped before t."""
        while self.images and self.images[0][0] < t:
            self.images.popleft()

    def _prune_right(self) -> None:
        """Drop the right images older than the right partner of the oldest left image kept (nearest to its stamp —
        a partner can precede its left image by up to half a frame): no stamp threshold."""
        if self.images and self.right:
            t0 = self.images[0][0]
            for _ in range(int(np.argmin([abs(t - t0) for t, _ in self.right]))):
                self.right.popleft()

    def _on_right(self, msg) -> None:
        t = _stamp_s(msg.header.stamp)
        with self._lock:
            if self.right and t < self.right[0][0]:
                self.right.clear()          # time went back past everything buffered (see _on_image)
            if self.right and t < self.right[-1][0]:
                bisect.insort(self.right, (t, msg), key=lambda e: e[0])
            else:
                self.right.append((t, msg))
            while self.right and self.right[0][0] < t - self.HISTORY_S:
                self.right.popleft()

    def _on_imu(self, msg) -> None:
        t, w = _stamp_s(msg.header.stamp), msg.angular_velocity
        with self._lock:
            if self.gyro.rows and t < self.gyro.rows[-1][0]:
                self.gyro.rows.clear()      # time went back (a bag played again)
            self.gyro.add(t, (w.x, w.y, w.z))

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
                if self.stereo:
                    self.right.clear()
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
            if self.stereo:     # why registrations failed so far, next to the input's own counts (the [INSTR] line)
                self.count.update({f'reg_{k}': v for k, v in self.recognition.backend.count.items()})

    def _motion(self, t0: float, t1: float):
        """Body at t1 in the body at t0 (4x4): the navigation's translation and, with IMU samples, the gyro's
        rotation (the navigation's attitude difference is white AHRS noise over tens of ms, camera_vo_input.motion);
        None where the navigation pairing has no pose."""
        T0, T1 = self._pose(t0), self._pose(t1)
        if T0 is None or T1 is None:
            return None
        M = np.linalg.inv(T0) @ T1
        with self._lock:
            R = self.gyro.rotation(t0, t1)
        if R is None:
            self.count['no_gyro'] += 1
        else:
            M[:3, :3] = R
        return M

    def _right_partner(self, t_l: float, images, right):
        """(stamp, message) of the right image that goes with the left image stamped t_l, or None (counted).

        The offline experiment paired the right image nearest the left stamp (cam-core/cam2/feat2.py:122), with no
        bound — fine on a recording whose right stream has no holes. Here a partner is accepted only if it is that
        nearest one AND lies within half the left image period: past that it is another frame's image (a hole in the
        right stream), and a T_rl built from it would be wrong. The period is the left stream's own — the median of the
        stamp differences of the buffered left images — so no hand constant; with fewer than two left images there is no
        period and no partner. Equal to the experiment's pairing wherever the right stream is whole."""
        if not right:
            self.count['no_right'] += 1
            return None
        t_r, msg_r = min(right, key=lambda e: abs(e[0] - t_l))
        gaps = np.diff([t for t, _ in images])
        period = float(np.median(gaps)) if len(gaps) and np.median(gaps) > 0 else None
        if period is None or abs(t_r - t_l) > 0.5 * period:
            self.count['right_too_far'] += 1
            return None
        return t_r, msg_r

    def _stereo_input(self, t_kf: float, dr_pose: gtsam.Pose2, images, right, msg_item, gray_item):
        """The stereo method's own image pair of this keyframe (the module doc), or None. The left image is the one
        nearest ``t_kf - time_offset`` that the navigation covers both at its content instant (stamp + time_offset: D)
        and at its stamp (level <- body); its right partner is the right image nearest the left's stamp.

        Times as the offline experiment's (cam-core/cam2/feat2.py): D = motion(t_kf, tl + tau) (line 152, the content
        instant), R_lb = R_level_body(tl) (line 134) and T_rl from motion(tl, tr) (line 123) at the stamps."""
        def covered(s):     # (navigation at the content instant, navigation at the stamp) or None
            T_c, T_s = self._pose(s + self.tau), self._pose(s)
            return None if T_c is None or T_s is None else (T_c, T_s)
        pick = nearest_covered(images, t_kf - self.tau, covered)
        if pick is None:
            self.count['no_stereo_image'] += 1
            return None
        t_l, msg_l, (T_c, T_s) = pick
        gray_l = gray_item if msg_l is msg_item else _gray(msg_l)
        gray_r = T_rl = None
        partner = self._right_partner(t_l, images, right)
        if partner is not None:
            t_r, msg_r = partner
            move = self._motion(t_l, t_r)
            if move is None:
                # no navigation pose at one of the two stamps: no stereo frame. The right camera's place needs the
                # motion between the stamps; a synchronous rectified pair is a world assumption (design §10.3) that
                # is not made here — the pair is not attempted (as with no right image)
                self.count['no_motion'] += 1
            else:
                gray_r = _gray(msg_r)
                T_rl = right_from_left(self.recognition.backend.rig.T_bc[0], self.recognition.backend.rig.T_bc[1], move)
        D =dr_pose.between(gtsam.Pose2(float(T_c[0, 3]), float(T_c[1, 3]), float(np.arctan2(T_c[1, 0], T_c[0, 0]))))
        return dict(left=gray_l, right=gray_r, T_rl=T_rl, R_lb=level_from_body(T_s[:3, :3]), D=D)

    def _keyframe(self, key: int, t_kf: float, altitude, dr_pose: gtsam.Pose2) -> bool:
        with self._lock:
            if self._t_done is not None and t_kf >= self._t_done:   # (earlier: time went back, a bag played again)
                self._prune(self._t_done)
                if self.stereo:
                    self._prune_right()
            images = list(self.images)
            right = list(self.right) if self.stereo else None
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
        gray = _gray(msg)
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
        kw = dict(stereo=self._stereo_input(t_kf, dr_pose, images, right, msg, gray)) if self.stereo else {}
        ok = self.recognition.add(key, gray, altitude, level_from_body(T_img[:3, :3]), D,
                                  random_walk_covariance(self.nav_density, abs(t_img - t_kf)), **kw)
        self.count['added' if ok else 'no_floor'] += 1
        return ok
