#!/usr/bin/env python3
"""ROS wiring of the camera class evidence for sonar points (PLAN 단계 E).

`SLAMNode` creates one `CameraClassInput` when `camera_class.enable` is true and
nothing at all otherwise. It subscribes to the class-probability maps that
`camera_semantic_node` publishes (sensor_msgs/Image, encoding 8UC<C>) and to the
matching CameraInfo, keeps a short buffer, and at each keyframe turns the
keyframe's sonar peaks into per-point class probabilities
(`core/camera_class.py`). Inputs are images, CameraInfo, sensor mounts and the
keyframe's own odometry twist — no ground-truth topic, no scene model.
"""

from collections import deque

import numpy as np
from sensor_msgs.msg import CameraInfo, Image

from stonefish_slam.core.camera_class import (
    CameraView, SonarCameraClassifier, decode_class_map, labels_from_probs,
    projection_sigma_px)
from stonefish_slam.core.semantic import pixel_to_bearing_range


def _stamp_s(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


class _Camera:
    """One camera's subscriptions and map buffer."""

    def __init__(self, xyz, rpy, buffer_seconds: float):
        self.xyz, self.rpy = xyz, rpy
        self.view = None                      # set by the first CameraInfo
        self.maps = deque()                   # (stamp_s, Image)
        self.buffer_seconds = buffer_seconds

    def on_info(self, msg: CameraInfo) -> None:
        if self.view is None:
            self.view = CameraView(msg.k, msg.width, msg.height, self.xyz, self.rpy)

    def on_map(self, msg: Image) -> None:
        t = _stamp_s(msg.header.stamp)
        self.maps.append((t, msg))
        # Memory bound only: older maps are never closer in time to a new keyframe.
        while self.maps and self.maps[0][0] < t - self.buffer_seconds:
            self.maps.popleft()

    def nearest(self, t: float):
        if not self.maps:
            return None, None
        k = int(np.argmin([abs(tm - t) for tm, _ in self.maps]))
        return self.maps[k][1], abs(self.maps[k][0] - t)


class CameraClassInput:
    """Subscriptions + per-keyframe class probabilities."""

    def __init__(self, node):
        """Class constructor — declares `camera_class.*` and subscribes.

        Args:
            node: the SLAMNode (its `sonar.*` parameters are already declared).
        """
        d = node.declare_parameter
        d('camera_class.class_map_topics', ['/bluerov2/stereo/left/class_map'])
        d('camera_class.camera_info_topics', ['/bluerov2/stereo/left/camera_info'])
        d('camera_class.camera_xyz', [0.30, -0.06, 0.0])    # m, body FRD, 3 per camera
        d('camera_class.camera_rpy', [1.0472, 0.0, 1.571])  # rad, Stonefish rpy, 3 per camera
        d('camera_class.class_prior', [0.8285, 0.1715])     # background first; slam.yaml says where from
        d('camera_class.elevation_samples', 21)
        d('camera_class.extrinsic_sigma_deg', 0.0)
        d('camera_class.buffer_seconds', 2.0)
        d('camera_class.icp', True)
        # Evaluation hook: '' = off. A path makes every keyframe's peaks and
        # probabilities land in <path> (npz, rewritten every 20 keyframes) so the
        # point classes can be scored offline against the scene (tracks/cam-a.md T6).
        d('camera_class.dump_path', '')
        g = lambda k: node.get_parameter(k).value  # noqa: E731
        self.dump_path = str(g('camera_class.dump_path'))
        self._dump = []
        if float(g('sonar.effective_range_max') or 0.0) > 0.0:
            raise ValueError("camera_class.enable cannot be combined with "
                             "sonar.effective_range_max: peaks are converted with the full geometry")

        self.use_in_icp = bool(g('camera_class.icp'))
        self.extrinsic_sigma = np.radians(float(g('camera_class.extrinsic_sigma_deg')))
        self.hfov = float(g('sonar.horizontal_fov'))
        self.num_beams = int(g('sonar.num_beams'))
        self.num_bins = int(g('sonar.num_bins'))
        self.range_min = float(g('sonar.range_min'))
        self.range_max = float(g('sonar.range_max'))
        self.classifier = SonarCameraClassifier(
            list(g('sonar.sonar_position')), float(g('sonar.sonar_tilt_deg')),
            float(g('sonar.vertical_fov')), list(g('camera_class.class_prior')),
            int(g('camera_class.elevation_samples')))

        maps = list(g('camera_class.class_map_topics'))
        infos = list(g('camera_class.camera_info_topics'))
        xyz = np.asarray(g('camera_class.camera_xyz'), np.float64).reshape(-1, 3)
        rpy = np.asarray(g('camera_class.camera_rpy'), np.float64).reshape(-1, 3)
        if not (len(maps) == len(infos) == len(xyz) == len(rpy)):
            raise ValueError("camera_class: class_map_topics, camera_info_topics, "
                             "camera_xyz and camera_rpy must describe the same cameras")
        buf = float(g('camera_class.buffer_seconds'))
        self.cameras = []
        self._subs = []
        for topic, info, p, r in zip(maps, infos, xyz, rpy):
            cam = _Camera(p, r, buf)
            self._subs.append(node.create_subscription(CameraInfo, info, cam.on_info, 10))
            self._subs.append(node.create_subscription(Image, topic, cam.on_map, 10))
            self.cameras.append(cam)
        self.instr = {'kf': 0, 'kf_with_view': 0, 'points': 0, 'points_labelled': 0,
                      'dt_sum': 0.0, 'dt_n': 0}
        self.logger = node.get_logger()
        self.logger.info(f"camera_class on: {len(self.cameras)} camera(s) {maps}, icp={self.use_in_icp}")

    def label_keyframe(self, frame, peak_locs, write_labels: bool) -> None:
        """Fill `frame.class_probs` (and `frame.labels` when asked).

        Args:
            frame: the new keyframe; `frame.points` is index-aligned with `peak_locs`.
            peak_locs: (N, 2) `[row, col]` sonar peaks of that keyframe.
            write_labels (bool): also write the most probable class into
                `frame.labels` (left alone when the sonar-detection path owns it).
        """
        self.instr['kf'] += 1
        peak_locs = np.asarray(peak_locs if peak_locs is not None else np.zeros((0, 2)))
        if len(peak_locs) != len(frame.points):
            return                                  # misaligned: no evidence rather than wrong evidence
        brg, rng = pixel_to_bearing_range(
            peak_locs[:, 0], peak_locs[:, 1], self.num_bins, self.num_beams,
            self.range_min, self.range_max, self.hfov)
        t = _stamp_s(frame.time)
        rate = 0.0
        if frame.twist is not None:
            a = frame.twist.angular
            rate = float(np.sqrt(a.x ** 2 + a.y ** 2 + a.z ** 2))
        views, dts = [], []
        for cam in self.cameras:
            if cam.view is None:
                continue
            msg, dt = cam.nearest(t)
            if msg is None:
                continue
            channels = msg.step // msg.width if msg.width else 0
            maps = decode_class_map(msg.data, msg.height, msg.width, channels)
            sigma = projection_sigma_px(
                cam.view.K[0, 0], np.radians(self.hfov) / self.num_beams, rate, dt,
                self.extrinsic_sigma)
            views.append((cam.view, maps, sigma))
            dts.append(dt)
            self.instr['dt_sum'] += dt
            self.instr['dt_n'] += 1
        probs = self.classifier.point_probs(rng, brg, views)
        frame.class_probs = probs.astype(np.float32)
        if write_labels:
            frame.labels = labels_from_probs(probs)
        if self.dump_path:
            self._dump.append((t, peak_locs.astype(np.int32), frame.class_probs, np.array(dts)))
            if len(self._dump) % 20 == 0:
                self.save_dump()
        self.instr['kf_with_view'] += bool(views)
        self.instr['points'] += len(probs)
        self.instr['points_labelled'] += int(np.count_nonzero(labels_from_probs(probs)))
        if self.instr['kf'] % 50 == 0:
            n = max(self.instr['dt_n'], 1)
            self.logger.info(
                f"[INSTR] camera_class kf={self.instr['kf']} with_view={self.instr['kf_with_view']} "
                f"points={self.instr['points']} labelled={self.instr['points_labelled']} "
                f"mean_dt={self.instr['dt_sum'] / n:.3f}s")

    def save_dump(self) -> None:
        """Write the evaluation dump (no-op unless camera_class.dump_path is set)."""
        if not self.dump_path or not self._dump:
            return
        t, peaks, probs, dts = zip(*self._dump)
        np.savez(self.dump_path, t=np.array(t), n=np.array([len(p) for p in peaks]),
                 peaks=np.concatenate(peaks), probs=np.concatenate(probs),
                 dt=np.array([d.min() if len(d) else np.nan for d in dts]))
