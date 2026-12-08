#!/usr/bin/env python3
"""ROS wiring of the camera relative-motion factor (tracks/cam-a.md Part B).

`SLAMNode` creates one `CameraVOInput` when `camera_vo.enable` is true and nothing
at all otherwise. It buffers the camera images and the dead-reckoning poses for a
few seconds and, at each new keyframe, returns a BetweenFactorPose2 from the
previous keyframe: the camera's body increment (`core/visual_odometry.py`) with its
estimated covariance (times `camera_vo.cov_scale`) under a Cauchy kernel. Runtime
inputs only — images, CameraInfo, mounts, dead-reckoning poses, IMU angular rate;
no ground truth, no scene model.

Times. The factor joins the keyframes' stamps; the nearest images are up to half a
frame away, so the increment is carried from the image instants to the keyframe
instants (`motion`: gyro rotation + dead-reckoning translation; its error over
<= 0.1 s is far below the camera's). `camera_vo.time_offset` (s; image content =
stamp + offset) is the camera latency against dead reckoning. A stereo pair whose
two stamps differ is placed with the same short motion between them (`right_from_left`).
"""

from collections import OrderedDict, deque

import cv2
import gtsam
import numpy as np
from gtsam.symbol_shorthand import X
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, Imu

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
        """4x4 world <- body at t (linear position, normalised-linear attitude); None outside.

        Past the newest sample the last sample interval is continued (constant
        velocity) for at most one more interval: the keyframe's own image can be a
        DR sample newer than the sonar frame that triggered it.
        """
        if len(self.rows) < 2:
            return None
        a = np.array(self.rows)
        if t < a[0, 0] or t > a[-1, 0] + (a[-1, 0] - a[-2, 0]):
            return None
        i = int(np.clip(np.searchsorted(a[:, 0], t), 1, len(a) - 1))
        t0, t1 = a[i - 1, 0], a[i, 0]
        w = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
        if w > 1.0:
            return self._continue(a[i - 1], a[i], w)
        q0, q1 = a[i - 1, 4:8], a[i, 4:8]
        if q0 @ q1 < 0:
            q1 = -q1
        q = (1 - w) * q0 + w * q1
        return se3(_rot(q / np.linalg.norm(q)), (1 - w) * a[i - 1, 1:4] + w * a[i, 1:4])

    @staticmethod
    def _continue(r0, r1, w):
        """Pose at fraction w > 1 of the interval r0 -> r1, at the interval's body velocity."""
        T0, T1 = se3(_rot(r0[4:8]), r0[1:4]), se3(_rot(r1[4:8]), r1[1:4])
        M = np.linalg.inv(T0) @ T1
        rv, _ = cv2.Rodrigues(M[:3, :3])
        Rw, _ = cv2.Rodrigues(rv * w)
        return T0 @ se3(Rw, M[:3, 3] * w)

    def motion(self, t0, t1):
        """Body at t1 in the body at t0 (4x4); None if either instant is outside the buffer."""
        T0, T1 = self.at(t0), self.at(t1)
        if T0 is None or T1 is None:
            return None
        return np.linalg.inv(T0) @ T1


class GyroBuffer:
    """IMU angular rate samples (body frame); rotation between two instants by integration."""

    def __init__(self, seconds: float):
        self.seconds = seconds
        self.rows = deque()

    def add(self, t, w) -> None:
        self.rows.append(np.r_[t, w])
        while self.rows and self.rows[0][0] < t - self.seconds:
            self.rows.popleft()

    def rotation(self, t0, t1):
        """R(body at t1 in body at t0) from the integrated rate (trapezoid); None outside."""
        if len(self.rows) < 2:
            return None
        a = np.array(self.rows)
        if min(t0, t1) < a[0, 0] or max(t0, t1) > a[-1, 0]:
            return None
        cum = np.r_[np.zeros((1, 3)), np.cumsum(0.5 * (a[1:, 1:] + a[:-1, 1:]) * np.diff(a[:, 0])[:, None], 0)]
        rv = np.array([np.interp(t1, a[:, 0], cum[:, k]) - np.interp(t0, a[:, 0], cum[:, k]) for k in range(3)])
        R, _ = cv2.Rodrigues(rv.reshape(3, 1))
        return R


def _pose2(T) -> gtsam.Pose2:
    return gtsam.Pose2(float(T[0, 3]), float(T[1, 3]), float(np.arctan2(T[1, 0], T[0, 0])))


class CameraVOInput:
    """Subscriptions + one camera factor per keyframe."""

    def __init__(self, node, odom_topic: str, qos, callback_group=None):
        """Class constructor — declares `camera_vo.*` and subscribes.

        Args:
            node: the SLAMNode.
            odom_topic: the dead-reckoning nav_msgs/Odometry topic the SLAM node syncs with.
            qos: subscription QoS profile.
            callback_group: the group of the thread that calls `factor` (slam.py: keyframe
                processing), so the buffers are filled and read by one thread.
        """
        d = node.declare_parameter
        d('camera_vo.image_topics', ['/bluerov2/stereo/left/image_color',
                                     '/bluerov2/stereo/right/image_color'])   # 1 = mono, 2 = stereo
        d('camera_vo.camera_info_topic', '/bluerov2/stereo/left/camera_info')
        d('camera_vo.imu_topic', '/bluerov2/imu')     # angular rate, IMU frame = body ('' = DR attitude)
        d('camera_vo.compressed', False)
        d('camera_vo.camera_xyz', [0.30, -0.06, 0.0, 0.30, 0.06, 0.0])    # m, body FRD, 3 per camera
        d('camera_vo.camera_rpy', [1.0472, 0.0, 1.571, 1.0472, 0.0, 1.571])  # Stonefish rpy, 3 per camera
        d('camera_vo.time_offset', 0.0)
        d('camera_vo.cov_scale', 1.0)
        d('camera_vo.robust_c', 2.3849)
        d('camera_vo.n_features', 2000)
        d('camera_vo.buffer_seconds', 3.0)
        d('camera_vo.keep_keyframes', 1000)   # stereo features kept for loop measurements (~50 kB each)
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
        self.gyro = GyroBuffer(seconds)
        self.keep = int(g('camera_vo.keep_keyframes'))
        self.frames = OrderedDict()       # key -> keyframe entry (see _entry)
        self.count = dict(keyframes=0, factors=0, failed=0, no_images=0)
        msg_type = CompressedImage if g('camera_vo.compressed') else Image
        node.create_subscription(CameraInfo, g('camera_vo.camera_info_topic'), self._on_info, qos,
                                 callback_group=callback_group)
        for i, tp in enumerate(topics):
            node.create_subscription(msg_type, tp, lambda m, i=i: self._on_image(i, m), qos,
                                     callback_group=callback_group)
        node.create_subscription(Odometry, odom_topic, self._on_odom, qos, callback_group=callback_group)
        if g('camera_vo.imu_topic'):
            node.create_subscription(Imu, g('camera_vo.imu_topic'), self._on_imu, qos,
                                     callback_group=callback_group)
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

    def _on_imu(self, msg: Imu) -> None:
        w = msg.angular_velocity
        self.gyro.add(_stamp_s(msg.header.stamp), (w.x, w.y, w.z))

    def motion(self, t0, t1):
        """Body at t1 in the body at t0 over a short interval: rotation from the gyro, translation
        from dead reckoning. The DR attitude is an absolute AHRS heading with white noise (0.25 deg
        in the eval bag): differenced over tens of ms it is mostly noise, the gyro is not (0.01-0.2
        deg/s there). Without IMU samples, the DR attitude."""
        M = self.dr.motion(t0, t1)
        if M is None:
            return None
        R = self.gyro.rotation(t0, t1)
        if R is not None:
            M[:3, :3] = R
        return M

    # ------------------------------------------------------------------ keyframes
    def _nearest(self, i: int, t: float):
        buf = self.images[i]
        if not buf:
            return None
        k = int(np.argmin([abs(tm - t) for tm, _ in buf]))
        return buf[k]

    def _entry(self, t_kf: float):
        """Features of the keyframe's images: the stereo frame (stereo rig) and the left
        features, the image content instant and D = body at the image instant in the
        body at the keyframe instant (dead reckoning)."""
        left = self._nearest(0, t_kf - self.time_offset)
        if left is None or self.vo is None:
            return None
        img = _decode(left[1])
        e = dict(t_kf=t_kf, t_img=left[0] + self.time_offset, frame=None)
        e['D'] = self.motion(t_kf, e['t_img'])
        if self.vo.rig.stereo:
            right = self._nearest(1, left[0])
            if right is None:
                return None
            move = self.motion(left[0], right[0])
            T_rl = None if move is None else right_from_left(self.vo.rig.T_bc[0], self.vo.rig.T_bc[1], move)
            e['frame'] = self.vo.stereo_frame(img, _decode(right[1]), T_rl)
        e['left'] = e['frame']['left'] if e['frame'] is not None else self.vo.features(img)
        return e

    def _measure(self, ea, eb):
        """Camera increment keyframe A -> keyframe B with its covariance (x cov_scale)."""
        if self.vo.rig.stereo:
            if ea['frame'] is None:
                return None, {'ok': False, 'why': 'stereo_points'}
            res = self.vo.frame_motion(ea['frame'], eb['left'])
        else:
            res = self.vo.mono_frame_motion(ea['left'], eb['left'])
        if not res['ok']:
            return None, res
        z = gtsam.Pose2(*[float(v) for v in res['xyyaw']])
        cov = self.cov_scale * np.asarray(res['cov'], np.float64)
        if ea['D'] is not None and eb['D'] is not None:      # image instants -> keyframe instants
            Db = _pose2(eb['D'])
            z = _pose2(ea['D']).compose(z).compose(Db.inverse())
            # z Exp(d) Db^-1 = (z Db^-1) Exp(Ad(Db) d): the right-perturbation covariance follows
            Ad = Db.AdjointMap()
            cov = Ad @ cov @ Ad.T
        return (z, cov), res

    def factor(self, t_kf: float, prev_key, key: int):
        """Call at every keyframe (the first only stores its features).

        Returns:
            (gtsam.BetweenFactorPose2 X(prev_key) -> X(key), info dict) or (None, info dict).
        """
        self.count['keyframes'] += 1
        cur = self._entry(t_kf)
        prev = self.frames.get(prev_key) if prev_key is not None else None
        if prev is not None and prev['frame'] is not None:
            prev['left'] = (prev['frame']['pl'], prev['frame']['des'], prev['frame']['sl'])  # memory
        if prev is not None:
            D = self.motion(prev['t_kf'], prev['t_img'])   # interpolated now, not continued
            if D is not None:
                prev['D'] = D
        if cur is not None:
            self.frames[key] = cur
            while len(self.frames) > self.keep:
                self.frames.popitem(last=False)
        if prev is None or cur is None:
            self.count['no_images'] += int(cur is None)
            return None, dict(why='first' if prev_key is None else ('no_images' if cur is None else 'no_prev'))
        meas, res = self._measure(prev, cur)
        info = dict(why=res.get('why', ''), stereo=self.vo.rig.stereo, t_prev=f"{prev['t_kf']:.3f}",
                    t_kf=f'{t_kf:.3f}', dt_img=round(cur['t_img'] - t_kf, 4),
                    n_inliers=res.get('n_inliers', 0), var_factor=res.get('var_factor', float('nan')))
        if meas is None:
            self.count['failed'] += 1
            return None, info
        z, cov = meas
        noise = gtsam.noiseModel.Robust.Create(gtsam.noiseModel.mEstimator.Cauchy.Create(self.robust_c),
                                               gtsam.noiseModel.Gaussian.Covariance(cov))
        self.count['factors'] += 1
        # full covariance in the log: the GT-free scale calibration reads these lines
        info.update(z=(z.x(), z.y(), z.theta()), sd=tuple(np.sqrt(np.diag(cov))),
                    cov=tuple(float(cov[i, j]) for i, j in ((0, 0), (0, 1), (0, 2), (1, 1), (1, 2), (2, 2))))
        return gtsam.BetweenFactorPose2(X(prev_key), X(key), z, noise), info

    def loop_measurement(self, key_i: int, key_j: int):
        """Camera relative pose of keyframe j in keyframe i, for a loop candidate (i, j).

        For the loop closure's own chi-square check and PCM — this only measures.
        Returns:
            ((gtsam.Pose2 z, 3x3 cov), result dict) or (None, result dict).
        """
        ei, ej = self.frames.get(key_i), self.frames.get(key_j)
        if ei is None or ej is None or self.vo is None:
            return None, {'ok': False, 'why': 'no_frame'}
        return self._measure(ei, ej)
