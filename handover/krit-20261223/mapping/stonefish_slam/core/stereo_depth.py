# SPDX-FileCopyrightText: 2026 Seungmin Kim
#
# SPDX-License-Identifier: GPL-3.0-or-later
"""Stereo depth with a noise model measured from the images themselves.

Per image pair:

1. Motion-compensated rectification. The two cameras are not triggered
   together (in the archived sim bag the right image is about 34 ms older).
   The body motion between the two stamps, from the IMU rate and the DVL
   velocity (no ground truth), is composed with the mounting of the two
   cameras into the pair's actual relative pose; cv2.stereoRectify rectifies
   for that pose. The mounting comes from the caller (scene file or TF), never
   from CameraInfo: the simulator leaves the right camera's P[3] = Tx at 0.
2. Semi-global matching (Hirschmueller, IEEE TPAMI 2008,
   doi:10.1109/TPAMI.2007.1166) both ways, with OpenCV's documented smoothness
   penalties P1 = 8 * cn * b^2 and P2 = 32 * cn * b^2. The uniqueness, speckle
   and left-right filters of OpenCV are off: the noise model takes their place.
3. The left-right difference Delta = d_L(x) - d_R(x - d_L(x)) is a mixture of
   a Gaussian (correct matches, deviation sqrt(2) sigma_d) and a uniform
   (mismatches). EM on a calibration sample gives sigma_d and the mismatch
   share; every pixel gets its posterior mismatch probability, so no pixel is
   cut by a hand threshold. Range error: sigma_Z = Z^2 sigma_d / (f B).
"""
import cv2
import numpy as np


def rpy_matrix(roll, pitch, yaw):
    """Rotation Rz(yaw) Ry(pitch) Rx(roll) — the order Stonefish composes an <origin rpy>."""
    cr, sr, cp, sp, cy, sy = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def transform(xyz, rpy):
    """4x4 transform from a translation and Stonefish roll-pitch-yaw."""
    T = np.eye(4)
    T[:3, :3] = rpy_matrix(*rpy)
    T[:3, 3] = xyz
    return T


def body_motion(angular_velocity, velocity, dt):
    """Body pose at t + dt in the body frame at t, to first order (constant rates)."""
    T = np.eye(4)
    T[:3, :3] = cv2.Rodrigues(np.asarray(angular_velocity, dtype=float).reshape(3, 1) * dt)[0]
    T[:3, 3] = np.asarray(velocity, dtype=float) * dt
    return T


def fit_lr_noise(deltas, half_width, iterations=200, tol=1e-10):
    """EM for left-right differences: (1 - eps) N(0, s^2) + eps U(-half_width, half_width).

    Returns:
        (sigma_d, eps): disparity deviation of one view (s / sqrt(2)) and the mismatch share.
    """
    d = np.asarray(deltas, dtype=float)
    d = d[np.isfinite(d)]
    if len(d) < 10:
        raise ValueError("too few left-right differences to fit the noise model")
    s, eps, previous = 1.0, 0.2, -np.inf
    uniform = 1.0 / (2.0 * half_width)
    for _ in range(iterations):
        gauss = np.exp(-0.5 * (d / s) ** 2) / (np.sqrt(2.0 * np.pi) * s)
        total = (1.0 - eps) * gauss + eps * uniform
        loglik = float(np.log(total).sum())
        r_out = eps * uniform / total
        eps = float(r_out.mean())
        w = 1.0 - r_out
        s = float(np.sqrt(max((w * d * d).sum() / w.sum(), 1e-8)))
        if loglik - previous < tol * abs(loglik):
            break
        previous = loglik
    return s / np.sqrt(2.0), eps


def mismatch_probability(deltas, sigma_d, eps, half_width):
    """Posterior mismatch probability of each pixel; the prior eps where no check was possible."""
    d = np.asarray(deltas, dtype=float)
    s = np.sqrt(2.0) * sigma_d
    gauss = np.exp(-0.5 * (np.nan_to_num(d) / s) ** 2) / (np.sqrt(2.0 * np.pi) * s)
    uniform = 1.0 / (2.0 * half_width)
    post = eps * uniform / (eps * uniform + (1.0 - eps) * gauss)
    return np.where(np.isfinite(d), post, eps)


class StereoDepth:
    """Depth rays from a calibrated, possibly unsynchronised stereo pair.

    Args:
        K: 3x3 intrinsics shared by both cameras (distortion-free images).
        image_size: (width, height).
        T_base_left, T_base_right: 4x4 camera poses in the body frame, camera
            axes x right, y down, z along the optical axis.
        min_range: closest range to resolve (m); sets the disparity search
            f * B / min_range.
        block_size: SGBM block edge (px).
    """

    def __init__(self, K, image_size, T_base_left, T_base_right, min_range, block_size=5):
        self.K = np.asarray(K, dtype=float)
        self.size = tuple(int(v) for v in image_size)
        self.T_base_left = np.asarray(T_base_left, dtype=float)
        self.T_base_right = np.asarray(T_base_right, dtype=float)
        self.baseline = float(np.linalg.norm(self.T_base_right[:3, 3] - self.T_base_left[:3, 3]))
        f = self.K[0, 0]
        self.num_disparities = int(16 * np.ceil(f * self.baseline / min_range / 16.0))
        # Smoothness penalty off (P1 = 1, P2 = 2): the TSDF fusion treats pixels as independent measurements with a
        # per-pixel sigma calibrated from the data. SGM's smoothness term adds a spatially correlated bias that cut
        # object tops low (tracks/map-m1.md 15.5, 15.7).
        self.matcher = cv2.StereoSGBM_create(
            minDisparity=0, numDisparities=self.num_disparities, blockSize=block_size,
            P1=1, P2=2, disp12MaxDiff=-1,
            uniquenessRatio=0, speckleWindowSize=0, speckleRange=0,
            mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
        self.sigma_d = None      # disparity noise of the depth (left-right fit, or temporal if refit)
        self.sigma_lr = None     # width of the left-right difference model, for the mismatch posterior
        self.mismatch = None

    def relative_pose(self, motion=None):
        """X_right = T X_left for a pair whose right image was taken `motion` after the left one."""
        M = np.eye(4) if motion is None else np.asarray(motion, dtype=float)
        return np.linalg.inv(M @ self.T_base_right) @ self.T_base_left

    def rectify(self, left, right, motion=None):
        """Rectified grey images, the left rectifying rotation R1, projection P1 and baseline."""
        T = self.relative_pose(motion)
        zero = np.zeros(5)
        R1, R2, P1, P2, _, _, _ = cv2.stereoRectify(
            self.K, zero, self.K, zero, self.size, np.ascontiguousarray(T[:3, :3]),
            np.ascontiguousarray(T[:3, 3]).reshape(3, 1), flags=cv2.CALIB_ZERO_DISPARITY, alpha=0)
        baseline = -P2[0, 3] / P2[0, 0]
        if baseline <= 0:
            raise ValueError("right camera is not to the right of the left one after rectification")
        gray = [cv2.cvtColor(im, cv2.COLOR_BGR2GRAY) if im.ndim == 3 else im for im in (left, right)]
        out = []
        for im, Rr, Pr in ((gray[0], R1, P1), (gray[1], R2, P2)):
            mx, my = cv2.initUndistortRectifyMap(self.K, zero, Rr, Pr, self.size, cv2.CV_32FC1)
            out.append(cv2.remap(im, mx, my, cv2.INTER_LINEAR))
        return out[0], out[1], R1, P1, baseline

    def disparities(self, left_rect, right_rect):
        """Left- and right-referenced disparity (px), NaN where SGBM found none."""
        dl = self.matcher.compute(left_rect, right_rect).astype(np.float32) / 16.0
        dr = self.matcher.compute(np.ascontiguousarray(right_rect[:, ::-1]),
                                  np.ascontiguousarray(left_rect[:, ::-1]))[:, ::-1].astype(np.float32) / 16.0
        dl[dl <= 0] = np.nan
        dr[dr <= 0] = np.nan
        return dl, dr

    @staticmethod
    def lr_difference(dl, dr):
        """d_L(x) - d_R(x - d_L(x)); NaN where either side has no disparity."""
        h, w = dl.shape
        xr = np.rint(np.arange(w)[None, :] - np.nan_to_num(dl, nan=-1e9)).astype(np.int64)
        ok = np.isfinite(dl) & (xr >= 0) & (xr < w)
        delta = np.full(dl.shape, np.nan, np.float32)
        rows = np.broadcast_to(np.arange(h)[:, None], dl.shape)
        delta[ok] = dl[ok] - dr[rows[ok], xr[ok]]
        return delta

    def calibrate(self, pairs):
        """Fit sigma_d and the mismatch share on (left, right, motion) samples."""
        deltas = []
        for left, right, motion in pairs:
            L, R, _, _, _ = self.rectify(left, right, motion)
            dl, dr = self.disparities(L, R)
            d = self.lr_difference(dl, dr)
            deltas.append(d[np.isfinite(d)])
        self.sigma_lr, self.mismatch = fit_lr_noise(np.concatenate(deltas), self.num_disparities)
        self.sigma_d = self.sigma_lr
        return self.sigma_d, self.mismatch

    def calibrate_temporal(self, sequences):
        """Refit sigma_d from depth consistency between two nearby stereo frames.

        The left-right difference only sees the part of the matching error that
        the two directions do not share; a texture-driven error both directions
        make alike goes unseen, so sigma_d from `calibrate` is too small. Here a
        point measured in frame A is moved into frame B with the dead-reckoning
        motion between the two left images, and its predicted disparity is
        compared with the disparity frame B measures at that pixel. The
        difference has variance 2 sigma_d^2 (plus the small motion error over
        the short gap); the same Gaussian-plus-uniform EM separates it from
        mismatches. No ground truth: the motion comes from IMU + DVL.

        Args:
            sequences: (pair_a, pair_b, T_a_b) with pair = (left, right, motion)
                as for `measure`, and T_a_b the pose of left camera B in left
                camera A.

        Returns:
            (sigma_d, mismatch) of the temporal fit; sigma_d replaces the
            left-right value for the depth noise, the left-right mismatch
            share is kept for the per-pixel mismatch probabilities.
        """
        f = self.K[0, 0]
        residuals = []
        for pair_a, pair_b, T_a_b in sequences:
            ma, mb = self.measure(*pair_a), self.measure(*pair_b)
            depth_b = self._depth_image(mb)
            pts_a = ma['directions'] * ma['ranges'][:, None]
            T_b_a = np.linalg.inv(T_a_b)
            pts_b = pts_a @ T_b_a[:3, :3].T + T_b_a[:3, 3]
            front = pts_b[:, 2] > 0.1
            uv = pts_b[front] @ self.K.T
            u, v = np.rint(uv[:, 0] / uv[:, 2]).astype(int), np.rint(uv[:, 1] / uv[:, 2]).astype(int)
            ok = (u >= 0) & (u < self.size[0]) & (v >= 0) & (v < self.size[1])
            z_pred = pts_b[front][ok, 2]
            z_meas = depth_b[v[ok], u[ok]]
            good = np.isfinite(z_meas)
            residuals.append(f * self.baseline * (1.0 / z_meas[good] - 1.0 / z_pred[good]))
        sigma_d, mismatch = fit_lr_noise(np.concatenate(residuals), self.num_disparities)
        self.sigma_d = sigma_d        # fit_lr_noise returns s / sqrt(2): both frames carry sigma_d
        return self.sigma_d, mismatch

    def _depth_image(self, m):
        """Depth (camera z, m) of the measured rays in the original left image; NaN elsewhere."""
        pts = m['directions'] * m['ranges'][:, None]
        uv = pts @ self.K.T
        u, v = np.rint(uv[:, 0] / uv[:, 2]).astype(int), np.rint(uv[:, 1] / uv[:, 2]).astype(int)
        ok = (u >= 0) & (u < self.size[0]) & (v >= 0) & (v < self.size[1]) & (pts[:, 2] > 0)
        depth = np.full((self.size[1], self.size[0]), np.inf)
        np.minimum.at(depth, (v[ok], u[ok]), pts[ok, 2])
        depth[np.isinf(depth)] = np.nan
        return depth

    def max_range(self):
        """Range at which the disparity equals its own noise: the support of the outlier model."""
        return float(self.K[0, 0] * self.baseline / self.sigma_d)

    def measure(self, left, right, motion=None):
        """Depth rays of one pair, in the left camera frame (at the left image's stamp).

        Returns:
            dict with 'directions' (N, 3) unit vectors, 'ranges', 'sigmas' (m),
            'eps' (mismatch probability), 'pixels' (N, 2) rectified (u, v), and
            what projects a point of the left camera frame onto those pixels:
            'rect_rotation' R1 (rectified = R1 x), 'rect_projection' (f, cx, cy)
            and 'image_size' (width, height).
        """
        if self.sigma_d is None:
            raise RuntimeError("calibrate() first: the noise model comes from the data")
        L, R, R1, P1, baseline = self.rectify(left, right, motion)
        dl, dr = self.disparities(L, R)
        eps_map = mismatch_probability(self.lr_difference(dl, dr), self.sigma_lr, self.mismatch,
                                       self.num_disparities)
        v, u = np.nonzero(np.isfinite(dl))
        d = dl[v, u].astype(float)
        f, cx, cy = P1[0, 0], P1[0, 2], P1[1, 2]
        z = f * baseline / d
        rect = np.stack([(u - cx) * z / f, (v - cy) * z / f, z], axis=1)
        pts = rect @ R1            # R1 maps the original left frame to the rectified one; R1^T back
        rng = np.linalg.norm(pts, axis=1)
        sigma_z = z * z * self.sigma_d / (f * baseline)
        return {'directions': pts / rng[:, None], 'ranges': rng, 'sigmas': sigma_z * rng / z,
                'eps': eps_map[v, u].astype(float), 'pixels': np.stack([u, v], axis=1),
                'rect_rotation': R1, 'rect_projection': (f, cx, cy), 'image_size': self.size}
