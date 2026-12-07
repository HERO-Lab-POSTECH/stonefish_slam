#!/usr/bin/env python3
"""ROS wiring of the camera relative-motion factor (tracks/cam-a.md Part B).

`SLAMNode` creates one `CameraVOInput` when `camera_vo.enable` is true and nothing
at all otherwise. It buffers the camera images and the dead-reckoning poses for a
few seconds and, at each new keyframe, returns a BetweenFactorPose2 from the
previous keyframe: the camera's body increment (`core/visual_odometry.py`) with its
estimated covariance (times `camera_vo.cov_scale`) under a Cauchy kernel. Runtime
inputs only — images, CameraInfo, mounts, dead-reckoning poses; no ground truth,
no scene model.

Times. The factor joins the keyframes' stamps; the nearest images are up to half a
frame away, so the increment is carried from the image instants to the keyframe
instants with dead reckoning (its error over <= 0.1 s is far below the camera's).
`camera_vo.time_offset` (s; image content = stamp + offset) is the camera latency
against dead reckoning. A stereo pair whose two stamps differ is placed with the
dead-reckoning motion between them (`right_from_left`, full 3D: the DR attitude is
world <- body since the IMU mounting became a sensor property, fa39049).
"""

from collections import deque

import cv2
import gtsam
import numpy as np
from gtsam.symbol_shorthand import X
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from stonefish_slam.core.visual_odometry import (CameraRig, VisualOdometry, right_from_left, se3)


def _stamp_s(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def _decode(msg):
    if isinstance(msg, CompressedImage):
        return cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
    img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
    if msg.encoding.lower() == 'rgb8':
        img = img[..., ::-1]
    return np.ascontiguousarray(img)


def _rot(q) -> np.ndarray:
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class PoseBuffer:
    """Dead-reckoning samples (t, position, quaternion xyzw); body motion between two instants."""

    def __init__(self, seconds: float):
        self.seconds = seconds
        self.rows = deque()

    def add(self, t, p, q) -> None:
        self.rows.append(np.r_[t, p, q])
        while self.rows and self.rows[0][0] < t - self.seconds:
            self.rows.popleft()

    def at(self, t):
        """4x4 world <- body at t (linear position, normalised-linear attitude); None outside."""
        if len(self.rows) < 2:
            return None
        a = np.array(self.rows)
        if t < a[0, 0] or t > a[-1, 0]:
            return None
        i = int(np.clip(np.searchsorted(a[:, 0], t), 1, len(a) - 1))
        t0, t1 = a[i - 1, 0], a[i, 0]
        w = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
        q0, q1 = a[i - 1, 4:8], a[i, 4:8]
        if q0 @ q1 < 0:
            q1 = -q1
        q = (1 - w) * q0 + w * q1
        return se3(_rot(q / np.linalg.norm(q)), (1 - w) * a[i - 1, 1:4] + w * a[i, 1:4])

    def motion(self, t0, t1):
        """Body at t1 in the body at t0 (4x4); None if either instant is outside the buffer."""
        T0, T1 = self.at(t0), self.at(t1)
        if T0 is None or T1 is None:
            return None
        return np.linalg.inv(T0) @ T1


def _pose2(T) -> gtsam.Pose2:
    return gtsam.Pose2(float(T[0, 3]), float(T[1, 3]), float(np.arctan2(T[1, 0], T[0, 0])))


class CameraVOInput:
    """Subscriptions + one camera factor per keyframe."""

    def __init__(self, node, odom_topic: str, qos):
        """Class constructor — declares `camera_vo.*` and subscribes.

        Args:
            node: the SLAMNode.
            odom_topic: the dead-reckoning nav_msgs/Odometry topic the SLAM node syncs with.
            qos: subscription QoS profile.
        """
        d = node.declare_parameter
        d('camera_vo.image_topics', ['/bluerov2/stereo/left/image_color',
                                     '/bluerov2/stereo/right/image_color'])   # 1 = mono, 2 = stereo
        d('camera_vo.camera_info_topic', '/bluerov2/stereo/left/camera_info')
        d('camera_vo.compressed', False)
        d('camera_vo.camera_xyz', [0.30, -0.06, 0.0, 0.30, 0.06, 0.0])    # m, body FRD, 3 per camera
        d('camera_vo.camera_rpy', [1.0472, 0.0, 1.571, 1.0472, 0.0, 1.571])  # Stonefish rpy, 3 per camera
        d('camera_vo.time_offset', 0.0)
        d('camera_vo.cov_scale', 1.0)
        d('camera_vo.robust_c', 2.3849)
        d('camera_vo.n_features', 2000)
        d('camera_vo.buffer_seconds', 3.0)
        g = lambda k: node.get_parameter(k).value  # noqa: E731
        self.log = node.get_logger()
        topics = list(g('camera_vo.image_topics'))
        self.xyz = np.asarray(g('camera_vo.camera_xyz'), np.float64).reshape(-1, 3)[:len(topics)]
        self.rpy = np.asarray(g('camera_vo.camera_rpy'), np.float64).reshape(-1, 3)[:len(topics)]
        self.time_offset = float(g('camera_vo.time_offset'))
        self.cov_scale = float(g('camera_vo.cov_scale'))
        self.robust_c = float(g('camera_vo.robust_c'))
        self.n_features = int(g('camera_vo.n_features'))
        seconds = float(g('camera_vo.buffer_seconds'))
        self.vo = None
        self.images = [deque() for _ in topics]
        self.seconds = seconds
        self.dr = PoseBuffer(seconds)
        self.prev = None
        self.count = dict(keyframes=0, factors=0, failed=0, no_images=0)
        msg_type = CompressedImage if g('camera_vo.compressed') else Image
        node.create_subscription(CameraInfo, g('camera_vo.camera_info_topic'), self._on_info, qos)
        for i, tp in enumerate(topics):
            node.create_subscription(msg_type, tp, lambda m, i=i: self._on_image(i, m), qos)
        node.create_subscription(Odometry, odom_topic, self._on_odom, qos)
        self.log.info(f"camera_vo: {len(topics)} camera(s) {topics}, DR {odom_topic}, "
                      f"time_offset {self.time_offset} s, cov_scale {self.cov_scale}, Cauchy c {self.robust_c}")

    # ------------------------------------------------------------------ callbacks
    def _on_info(self, msg: CameraInfo) -> None:
        if self.vo is None:
            rig = CameraRig(msg.k, msg.width, msg.height, self.xyz, self.rpy)
            self.vo = VisualOdometry(rig, self.n_features)

    def _on_image(self, i: int, msg) -> None:
        t = _stamp_s(msg.header.stamp)
        buf = self.images[i]
        buf.append((t, msg))
        while buf and buf[0][0] < t - self.seconds:
            buf.popleft()

    def _on_odom(self, msg: Odometry) -> None:
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.dr.add(_stamp_s(msg.header.stamp), (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))

    # ------------------------------------------------------------------ keyframes
    def _nearest(self, i: int, t: float):
        buf = self.images[i]
        if not buf:
            return None
        k = int(np.argmin([abs(tm - t) for tm, _ in buf]))
        return buf[k]

    def _snapshot(self, t_kf: float):
        left = self._nearest(0, t_kf - self.time_offset)
        if left is None:
            return None
        right = self._nearest(1, left[0]) if len(self.images) > 1 else None
        return dict(t_kf=t_kf, left=left, right=right)

    def factor(self, t_kf: float, prev_key, key: int):
        """Call at every keyframe (the first only stores its images).

        Returns:
            (gtsam.BetweenFactorPose2 X(prev_key) -> X(key), info dict) or (None, info dict).
        """
        self.count['keyframes'] += 1
        cur = self._snapshot(t_kf)
        prev, self.prev = self.prev, cur
        if prev is None or cur is None or self.vo is None or prev_key is None:
            self.count['no_images'] += int(cur is None)
            return None, dict(why='first' if prev is None else 'no_images')
        stereo = self.vo.rig.stereo and prev['right'] is not None
        if stereo:
            T_rl = None
            move = self.dr.motion(prev['left'][0], prev['right'][0])
            if move is not None:
                T_rl = right_from_left(self.vo.rig.T_bc[0], self.vo.rig.T_bc[1], move)
            res = self.vo.stereo_motion(_decode(prev['left'][1]), _decode(prev['right'][1]),
                                        _decode(cur['left'][1]), T_rl)
        else:
            res = self.vo.mono_motion(_decode(prev['left'][1]), _decode(cur['left'][1]))
        info = dict(why=res.get('why', ''), stereo=stereo, t_prev=f"{prev['t_kf']:.3f}", t_kf=f'{t_kf:.3f}',
                    dt_img=cur['left'][0] + self.time_offset - t_kf,
                    n_inliers=res.get('n_inliers', 0), var_factor=res.get('var_factor', float('nan')))
        if not res['ok']:
            self.count['failed'] += 1
            return None, info
        # image content instants -> keyframe instants, with dead reckoning
        t_img_p, t_img_c = prev['left'][0] + self.time_offset, cur['left'][0] + self.time_offset
        Dp = self.dr.motion(prev['t_kf'], t_img_p)
        Dc = self.dr.motion(cur['t_kf'], t_img_c)
        z = gtsam.Pose2(*[float(v) for v in res['xyyaw']])
        if Dp is not None and Dc is not None:
            z = _pose2(Dp).compose(z).compose(_pose2(Dc).inverse())
        cov = self.cov_scale * np.asarray(res['cov'], np.float64)
        noise = gtsam.noiseModel.Robust.Create(gtsam.noiseModel.mEstimator.Cauchy.Create(self.robust_c),
                                               gtsam.noiseModel.Gaussian.Covariance(cov))
        self.count['factors'] += 1
        info.update(z=(z.x(), z.y(), z.theta()), sd=tuple(np.sqrt(np.diag(cov))))
        return gtsam.BetweenFactorPose2(X(prev_key), X(key), z, noise), info
