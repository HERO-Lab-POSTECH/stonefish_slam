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


def fit_lr_noise(deltas, half_width, iterations=200, tol=1e-10, counts=None):
    """EM for left-right differences: (1 - eps) N(0, s^2) + eps U(-half_width, half_width).

    Args:
        counts: optional number of observations each delta stands for (a histogram: `deltas` its bin centres).

    Returns:
        (sigma_d, eps): disparity deviation of one view (s / sqrt(2)) and the mismatch share.
    """
    d = np.asarray(deltas, dtype=float)
    n = np.ones(len(d)) if counts is None else np.asarray(counts, dtype=float)
    keep = np.isfinite(d) & (n > 0)
    d, n = d[keep], n[keep]
    if n.sum() < 10:
        raise ValueError("too few left-right differences to fit the noise model")
    s, eps, previous = 1.0, 0.2, -np.inf
    uniform = 1.0 / (2.0 * half_width)
    for _ in range(iterations):
        gauss = np.exp(-0.5 * (d / s) ** 2) / (np.sqrt(2.0 * np.pi) * s)
        total = (1.0 - eps) * gauss + eps * uniform
        loglik = float((n * np.log(total)).sum())
        r_out = eps * uniform / total
        eps = float((n * r_out).sum() / n.sum())
        w = n * (1.0 - r_out)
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
        self.shared_mismatch = 0.0   # mismatches both matching directions make alike (`RunningNoise`); 0 = not fitted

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
        residuals = [self.temporal_residuals(self.measure(*pair_a), self.measure(*pair_b), T_a_b)
                     for pair_a, pair_b, T_a_b in sequences]
        sigma_d, mismatch = fit_lr_noise(np.concatenate(residuals), self.num_disparities)
        self.sigma_d = sigma_d        # fit_lr_noise returns s / sqrt(2): both frames carry sigma_d
        return self.sigma_d, mismatch

    def temporal_residuals(self, rays_a, rays_b, T_a_b):
        """Disparity differences (px) between frame A's points moved into frame B and what B measures there.

        Args:
            rays_a, rays_b: the 'directions' and 'ranges' of two frames (`measure` or `geometry` output).
            T_a_b: pose of left camera B in left camera A.
        """
        depth_b = self._depth_image(rays_b)
        pts_a = rays_a['directions'] * rays_a['ranges'][:, None]
        T_b_a = np.linalg.inv(T_a_b)
        pts_b = pts_a @ T_b_a[:3, :3].T + T_b_a[:3, 3]
        front = pts_b[:, 2] > 0.1
        uv = pts_b[front] @ self.K.T
        u, v = np.rint(uv[:, 0] / uv[:, 2]).astype(int), np.rint(uv[:, 1] / uv[:, 2]).astype(int)
        ok = (u >= 0) & (u < self.size[0]) & (v >= 0) & (v < self.size[1])
        z_pred = pts_b[front][ok, 2]
        z_meas = depth_b[v[ok], u[ok]]
        good = np.isfinite(z_meas)
        return self.K[0, 0] * self.baseline * (1.0 / z_meas[good] - 1.0 / z_pred[good])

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
        return self.rays(self.match(left, right, motion))

    def match(self, left, right, motion=None):
        """The matching of one pair, before any noise model: the costly step, done once per pair.

        Returns:
            dict with the left disparity image 'disparity' (px, NaN where none), the left-right difference
            'lr_delta' and the pair's rectification ('rect_rotation', 'rect_projection' (f, cx, cy), 'baseline').
        """
        L, R, R1, P1, baseline = self.rectify(left, right, motion)
        dl, dr = self.disparities(L, R)
        return {'disparity': dl, 'lr_delta': self.lr_difference(dl, dr), 'rect_rotation': R1,
                'rect_projection': (P1[0, 0], P1[0, 2], P1[1, 2]), 'baseline': baseline}

    def geometry(self, match):
        """The rays of a matching without their noise: 'directions', 'ranges', depth 'z', 'pixels' (see `measure`)."""
        dl, R1 = match['disparity'], match['rect_rotation']
        v, u = np.nonzero(np.isfinite(dl))
        d = dl[v, u].astype(float)
        f, cx, cy = match['rect_projection']
        z = f * match['baseline'] / d
        rect = np.stack([(u - cx) * z / f, (v - cy) * z / f, z], axis=1)
        pts = rect @ R1            # R1 maps the original left frame to the rectified one; R1^T back
        rng = np.linalg.norm(pts, axis=1)
        return {'directions': pts / rng[:, None], 'ranges': rng, 'z': z, 'pixels': np.stack([u, v], axis=1),
                'rect_rotation': R1, 'rect_projection': (f, cx, cy), 'image_size': self.size}

    def rays(self, match):
        """Depth rays of a matching under the present noise model (`measure`'s output)."""
        if self.sigma_d is None:
            raise RuntimeError("calibrate() first: the noise model comes from the data")
        m = self.geometry(match)
        eps_map = mismatch_probability(match['lr_delta'], self.sigma_lr, self.mismatch, self.num_disparities)
        u, v = m['pixels'][:, 0], m['pixels'][:, 1]
        z = m.pop('z')
        f = match['rect_projection'][0]
        sigma_z = z * z * self.sigma_d / (f * match['baseline'])
        eps = eps_map[v, u].astype(float)
        eps += (1.0 - eps) * self.shared_mismatch         # the share the left-right difference cannot see
        m.update(sigmas=sigma_z * m['ranges'] / z, eps=eps)
        return m


class RunningNoise:
    """The stereo noise model from the frames seen so far: what `calibrate` and `calibrate_temporal` fit on a
    sample of a whole recording, fitted causally for a map that is built while driving.

    Every frame adds its left-right differences, and its depth consistency with the frame before it (moved there by
    the navigation), to two histograms; the same Gaussian-plus-uniform EM is refit on them. The bins are the
    matcher's disparity quantum (1 / 16 px: left-right differences are exact multiples of it).
    """
    BINS_PER_PX = 16

    def __init__(self, stereo: StereoDepth):
        self.stereo = stereo
        n = 2 * stereo.num_disparities * self.BINS_PER_PX + 1
        self.centres = (np.arange(n) - (n - 1) // 2) / self.BINS_PER_PX
        self.lr, self.temporal = np.zeros(n), np.zeros(n)
        self.previous = None
        self.temporal_mismatch = None

    def _add(self, histogram, values):
        v = np.asarray(values, dtype=float)
        idx = np.rint(v[np.isfinite(v)] * self.BINS_PER_PX).astype(np.int64) + (len(histogram) - 1) // 2
        histogram += np.bincount(idx[(idx >= 0) & (idx < len(histogram))], minlength=len(histogram))

    def update(self, match, T_previous_current=None):
        """Take one frame's matching in; its depth rays, or None while the model is not there yet.

        Args:
            match: `StereoDepth.match` output of the frame.
            T_previous_current: pose of this frame's left camera in the previous frame's (navigation), or None
                when there is none (first frame, no pose): the frame then adds no depth consistency.
        """
        s = self.stereo
        self._add(self.lr, match['lr_delta'])
        s.sigma_lr, s.mismatch = fit_lr_noise(self.centres, s.num_disparities, counts=self.lr)
        geometry = s.geometry(match)
        if self.previous is not None and T_previous_current is not None:
            self._add(self.temporal, s.temporal_residuals(self.previous, geometry, T_previous_current))
        self.previous = geometry
        if self.temporal.sum() < 10:        # fit_lr_noise's own minimum: no depth noise model yet
            return None
        s.sigma_d, self.temporal_mismatch = fit_lr_noise(self.centres, s.num_disparities, counts=self.temporal)
        # Two views disagree when either depth is a mismatch: temporal_mismatch = 1 - (1 - m)^2. What of m the
        # left-right fit has not already counted is the share both matching directions get wrong alike.
        per_view = 1.0 - np.sqrt(1.0 - self.temporal_mismatch)
        s.shared_mismatch = max(0.0, (per_view - s.mismatch) / (1.0 - s.mismatch))
        return s.rays(match)
