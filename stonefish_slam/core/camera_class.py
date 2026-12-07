#!/usr/bin/env python3
"""Camera class evidence -> class probabilities of sonar points.

Runtime module: it sees camera class-probability maps (from the image-only
`camera_semantic_node`), sensor mounting parameters and the sonar points. It never
sees ground truth or the scene model.

Geometry. A forward-looking sonar return gives slant range r and bearing b but
not the elevation v inside the vertical aperture, so one sonar point is an arc
{(r, b, v) : |v| <= vfov/2}. The arc is projected into every camera and the class
probability is averaged along it:

    p_view(c) = f * mean_{v in view} P_blur(c | pixel(v)) + (1 - f) * prior(c)

where f is the fraction of the arc inside the image and P_blur is the camera's
class map blurred by the projection uncertainty (sigma in pixels, from the sonar
bearing quantisation, the camera/sonar time offset times the body rate, and the
extrinsic calibration). Several cameras (a stereo pair, or front + down) are
pooled linearly, weighted by f: their images are taken of the same scene at
about the same time, so treating them as independent evidence would double
count. No thresholds: every number is a probability or a sensor specification.

Frames. Sonar optical frame (x right, y down, z boresight) — a Stonefish FLS and
camera both look along +z with image x along +x (bluerov2.scn stereo comment).
Body = FRD. Mount rotations follow Stonefish's rpy composition Rz*Ry*Rx.

Class index convention: channel 0 is background ("no target"); channel k+1 is
detector class k. `labels_from_probs` returns the most probable channel, which is
exactly the existing `Keyframe.labels` convention (0 = unlabeled, class + 1).

ROS, gtsam and OpenCV are not imported, so the module loads in the CI runner
through `conftest.load_module` like `core/semantic.py`.
"""

import numpy as np


def rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Rz(yaw) @ Ry(pitch) @ Rx(roll) — the Stonefish <origin rpy> composition."""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def forward_sensor_rotation(tilt_deg: float) -> np.ndarray:
    """Optical frame of a forward-looking sensor depressed `tilt_deg` below level.

    Same matrix as the .scn mount rpy (90 - tilt, 0, 90 deg): roll is measured
    from nadir in that convention (bluerov2.scn fls comment).
    """
    return rpy_matrix(np.radians(90.0 - tilt_deg), 0.0, np.pi / 2.0)


def arc_points(rng, brg, elev) -> np.ndarray:
    """Sonar arcs in the sonar optical frame.

    Args:
        rng: (N,) slant range, m.
        brg: (N,) bearing, rad, positive to the right (image column grows).
        elev: (M,) elevation samples, rad, positive downward.

    Returns:
        np.ndarray: (N, M, 3).
    """
    r = np.asarray(rng, np.float64)[:, None]
    b = np.asarray(brg, np.float64)[:, None]
    v = np.asarray(elev, np.float64)[None, :]
    return np.stack([r * np.cos(v) * np.sin(b),
                     r * np.sin(v) * np.ones_like(b),
                     r * np.cos(v) * np.cos(b)], -1)


def gaussian_blur(maps: np.ndarray, sigma: float) -> np.ndarray:
    """Separable Gaussian blur of (C, H, W) maps, edges replicated. sigma in px."""
    if sigma < 0.3:
        return maps
    half = int(np.ceil(3.0 * sigma))
    x = np.arange(-half, half + 1, dtype=np.float64)
    k = np.exp(-0.5 * (x / sigma) ** 2)
    k /= k.sum()
    out = np.pad(maps, ((0, 0), (half, half), (half, half)), mode='edge')
    h, w = maps.shape[1:]
    out = sum(k[i] * out[:, :, i:i + w] for i in range(len(k)))
    out = sum(k[i] * out[:, i:i + h, :] for i in range(len(k)))
    return out


class CameraView:
    """One camera: pinhole intrinsics and its mount in the body frame."""

    def __init__(self, K, width: int, height: int, xyz, rpy):
        """Class constructor.

        Args:
            K: 3x3 (or 9) intrinsic matrix of the full-resolution image (CameraInfo.k).
            width (int): full-resolution image width, px.
            height (int): full-resolution image height, px.
            xyz: camera position in the body frame, m.
            rpy: camera optical-frame mount, Stonefish rpy (rad).
        """
        self.K = np.asarray(K, np.float64).reshape(3, 3)
        self.width, self.height = int(width), int(height)
        self.R_bc = rpy_matrix(*rpy)
        self.t_bc = np.asarray(xyz, np.float64)

    def project(self, p_body: np.ndarray):
        """Body points (..., 3) -> (u, v, in_front) full-resolution pixels."""
        p_c = (p_body - self.t_bc) @ self.R_bc     # = R_bc^T (p - t), row form
        z = p_c[..., 2]
        front = z > 1e-6
        zs = np.where(front, z, 1.0)
        u = self.K[0, 0] * p_c[..., 0] / zs + self.K[0, 2]
        v = self.K[1, 1] * p_c[..., 1] / zs + self.K[1, 2]
        return u, v, front


class SonarCameraClassifier:
    """Class probabilities for sonar points from one or more camera class maps."""

    def __init__(self, sonar_xyz, sonar_tilt_deg: float, vertical_fov_deg: float,
                 prior, n_elevation: int = 21):
        """Class constructor.

        Args:
            sonar_xyz: sonar position in the body frame, m (slam.yaml sonar_position).
            sonar_tilt_deg (float): depression below level (slam.yaml sonar_tilt_deg).
            vertical_fov_deg (float): sonar vertical aperture (sensor spec).
            prior: (C,) class prior incl. background at index 0 — the class
                frequency of sonar points in the training labels.
            n_elevation (int): samples along the elevation arc (numerical
                integration; odd so the boresight is a sample).
        """
        self.R_bs = forward_sensor_rotation(sonar_tilt_deg)
        self.t_bs = np.asarray(sonar_xyz, np.float64)
        half = np.radians(vertical_fov_deg) / 2.0
        self.elev = np.linspace(-half, half, int(n_elevation))
        prior = np.asarray(prior, np.float64)
        self.prior = prior / prior.sum()

    def point_probs(self, rng, brg, views) -> np.ndarray:
        """Class probabilities of sonar points.

        Args:
            rng: (N,) slant range, m.
            brg: (N,) bearing, rad (positive right).
            views: iterable of `(CameraView, maps, sigma_px)`; `maps` is a
                (C, h, w) class-probability map at any scale of the camera
                image (channel 0 = background), `sigma_px` the projection
                uncertainty in full-resolution pixels.

        Returns:
            np.ndarray: (N, C) rows summing to 1. Points no camera sees get the prior.
        """
        n = len(rng)
        C = len(self.prior)
        if n == 0:
            return np.zeros((0, C))
        p_body = arc_points(rng, brg, self.elev) @ self.R_bs.T + self.t_bs
        acc = np.zeros((n, C))
        wsum = np.zeros(n)
        for view, maps, sigma_px in views:
            maps = np.asarray(maps, np.float64)
            if maps.shape[0] != C:
                raise ValueError(f"class map has {maps.shape[0]} channels, prior has {C}")
            h, w = maps.shape[1:]
            sx, sy = w / view.width, h / view.height
            blurred = gaussian_blur(maps, float(sigma_px) * sx)
            u, v, front = view.project(p_body)
            # pixel-centre convention: full-res pixel u covers [u, u+1)
            um = np.floor(u * sx).astype(np.int64)
            vm = np.floor(v * sy).astype(np.int64)
            inside = front & (um >= 0) & (um < w) & (vm >= 0) & (vm < h)
            f = inside.mean(1)
            seen = f > 0
            if not seen.any():
                continue
            q = np.zeros((n, C))
            ii, mm = np.nonzero(inside)
            np.add.at(q, ii, blurred[:, vm[ii, mm], um[ii, mm]].T)
            cnt = inside.sum(1)
            q[seen] /= cnt[seen, None]
            p_view = f[:, None] * q + (1.0 - f)[:, None] * self.prior
            acc += f[:, None] * p_view
            wsum += f
        out = np.tile(self.prior, (n, 1))
        seen = wsum > 0
        out[seen] = acc[seen] / wsum[seen, None]
        return out / out.sum(1, keepdims=True)


def projection_sigma_px(fx: float, bearing_step_rad: float, angular_rate: float,
                        time_offset: float, extrinsic_sigma_rad: float = 0.0) -> float:
    """Projection uncertainty of a sonar point in camera pixels.

    Three independent angular errors, added in quadrature and scaled by fx:
    sonar bearing quantisation (uniform over one beam step: step / sqrt(12)),
    rotation during the camera/sonar time offset (|omega| * dt), and the
    extrinsic calibration error.
    """
    var = (bearing_step_rad ** 2) / 12.0 + (angular_rate * time_offset) ** 2 \
        + extrinsic_sigma_rad ** 2
    return float(fx * np.sqrt(var))


def labels_from_probs(probs: np.ndarray) -> np.ndarray:
    """Most probable channel as uint8 — 0 = background, k + 1 = detector class k."""
    if len(probs) == 0:
        return np.zeros(0, np.uint8)
    return np.argmax(probs, axis=1).astype(np.uint8)


def decode_class_map(data: bytes, height: int, width: int, channels: int) -> np.ndarray:
    """`8UC<C>` image bytes (p * 255 per channel) -> (C, h, w) float map summing to 1."""
    a = np.frombuffer(data, np.uint8).reshape(height, width, channels).astype(np.float64)
    a = np.transpose(a, (2, 0, 1)) + 0.5          # +0.5: no exact zero after quantisation
    return a / a.sum(0, keepdims=True)


def class_map_from_instances(height: int, width: int, n_classes: int, instances) -> np.ndarray:
    """Per-pixel class probabilities from scored instance masks.

    For each class the instances are combined with a noisy-OR,
    P(c) = 1 - prod_d (1 - s_d * M_d); background is what no instance claims,
    prod over all d of (1 - s_d * M_d). The result is normalised per pixel.

    Args:
        height (int), width (int): map size.
        n_classes (int): detector classes (channels = n_classes + 1).
        instances: iterable of `(class_id, score, mask)` with mask (height, width)
            in [0, 1].

    Returns:
        np.ndarray: (n_classes + 1, height, width) float.
    """
    miss = np.ones((n_classes + 1, height, width))
    for cls, score, mask in instances:
        miss[int(cls) + 1] *= 1.0 - float(score) * np.asarray(mask, np.float64)
    out = np.empty_like(miss)
    out[1:] = 1.0 - miss[1:]
    out[0] = np.prod(miss[1:], axis=0)
    return out / np.maximum(out.sum(0, keepdims=True), 1e-12)


def calibrate_class_map(maps: np.ndarray, a, b) -> np.ndarray:
    """Per-class Platt calibration of a class map: p'_c = sigmoid(a_c * logit(p_c) + b_c).

    Detector scores are not calibrated probabilities; (a_c, b_c) are fitted on a
    held-out split (tools/camera_class_offline/fit_calibration.py). Background is
    rebuilt the way the noisy-OR builds it, prod_c (1 - p'_c), then each pixel is
    normalised. Probabilities are clipped to [1e-4, 1 - 1e-4] before the logit.
    """
    a = np.atleast_1d(np.asarray(a, np.float64))
    b = np.atleast_1d(np.asarray(b, np.float64))
    if len(a) != maps.shape[0] - 1 or len(b) != maps.shape[0] - 1:
        raise ValueError("one (a, b) pair per detector class")
    p = np.clip(maps[1:], 1e-4, 1 - 1e-4)
    z = a[:, None, None] * np.log(p / (1 - p)) + b[:, None, None]
    out = np.empty_like(maps, dtype=np.float64)
    out[1:] = 1.0 / (1.0 + np.exp(-z))
    out[0] = np.prod(1.0 - out[1:], axis=0)
    return out / out.sum(0, keepdims=True)


def encode_class_map(maps: np.ndarray) -> bytes:
    """(C, h, w) probabilities -> `8UC<C>` bytes (round(p * 255))."""
    a = np.clip(np.rint(np.transpose(maps, (1, 2, 0)) * 255.0), 0, 255).astype(np.uint8)
    return a.tobytes()
