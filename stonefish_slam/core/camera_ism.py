# SPDX-FileCopyrightText: 2026 Seungmin Kim
#
# SPDX-License-Identifier: GPL-3.0-or-later
"""Inverse sensor model of a depth ray (stereo camera).

A ray reports the range r of the first surface along it. With probability
1 - eps the true range Z* is Gaussian around r with deviation sigma; with
probability eps the match was wrong and Z* is uniform on [0, R] (R: the
range at which the disparity equals its own noise). For a voxel that spans
[a, b] along the ray

    P(occ | ray) = P(a <= Z* <= b) + p0 * P(Z* < a)

because in front of the surface the ray passed through free water and behind
it nothing is known (the prior p0). The evidence written to the grid is
logit(P(occ | ray)) - logit(p0). sigma and eps come from the stereo noise
model (`stereo_depth`), p0 from `evidence_grid.prior_from_ranges`; there is
no hit/miss constant to tune.

`signed_distance_votes` gives the same ray model to a signed-distance map
(`evidence_grid.SignedDistanceGrid`): one vote per voxel and frame, read at
the voxel centre through the pixel it projects to, and the vote is the
posterior of the first surface under an empirical prior per image row
(`DisparityPrior`; tracks/map-m1.md 10, 11).
"""
import numpy as np
from scipy.special import logit, ndtr

# Rays are sampled up to r + TAIL_SIGMAS * sigma. Beyond that P(Z* < a) differs
# from 1 by less than ndtr(-3) = 0.13 %, i.e. |evidence| < 0.0014: numerically
# nothing, so the truncation changes no voxel's decision.
TAIL_SIGMAS = 3.0


class DisparityPrior:
    """Empirical prior of the first-surface disparity d*, one per rectified image row.

    Rows are elevation bands of a camera fixed to the body: a low row meets the
    near seabed, a top row the far seabed or open water. From calibration
    frames, every pixel of row v counts in N_v (also those without a
    disparity) and every matched pixel adds its (1 - eps) at its disparity; the
    counts are spread by the disparity noise sigma_d (the measurement's own
    noise, no bandwidth of choice):

        h_v(d) = (1 / N_v) sum_i (1 - eps_i) N(d; d_i, sigma_d^2)

    h_v integrates to the share of row-v rays that meet a surface, so a row that
    looks into open water has h_v near 0. H_v(d) = P(d* > d) is its upper tail.
    The same empirical-Bayes idea as the voxel prior p0 (from measured ranges).
    Disparities sit on SGBM's 1/16 px grid; the spreading stops at TAIL_SIGMAS.

    Attributes:
        density: (rows, bins) h_v at d = k * step (per px).
        tail: (rows, bins) H_v at d = k * step.
        step: grid spacing (px). num_disparities: SGBM search width D (px).
        sigma_d: disparity noise (px).
    """

    STEP = 1.0 / 16.0                       # SGBM disparity unit

    def __init__(self, density, tail, step, num_disparities, sigma_d):
        self.density, self.tail = np.asarray(density, dtype=float), np.asarray(tail, dtype=float)
        self.step, self.num_disparities, self.sigma_d = float(step), float(num_disparities), float(sigma_d)

    @classmethod
    def fit(cls, measurements, num_disparities, sigma_d):
        """Fit from `StereoDepth.measure` outputs of calibration frames (an iterable; same image size)."""
        bins = int(round(num_disparities / cls.STEP)) + 1
        mass, frames = None, 0
        for m in measurements:
            width, height = m['image_size']
            if mass is None:
                mass = np.zeros((height, bins))
            k = np.clip(np.rint(np.asarray(m['disparity']) / cls.STEP).astype(np.int64), 0, bins - 1)
            np.add.at(mass, (np.asarray(m['pixels'])[:, 1], k), 1.0 - np.asarray(m['eps'], dtype=float))
            frames += 1
        if mass is None:
            raise ValueError("no calibration frame to fit the disparity prior from")
        mass /= width * frames                                  # N_v: every pixel of the row
        half = int(np.ceil(TAIL_SIGMAS * sigma_d / cls.STEP))
        kernel = np.exp(-0.5 * (np.arange(-half, half + 1) * cls.STEP / sigma_d) ** 2)
        kernel /= kernel.sum()
        mass = np.stack([np.convolve(row, kernel, mode='same') for row in mass])
        upper = np.cumsum(mass[:, ::-1], axis=1)[:, ::-1]       # mass at or above each bin
        return cls(mass / cls.STEP, upper - 0.5 * mass, cls.STEP, num_disparities, sigma_d)

    def _lookup(self, table, rows, d):
        pos = np.clip(np.asarray(d, dtype=float) / self.step, 0.0, table.shape[1] - 1.0)
        k = np.minimum(np.floor(pos).astype(np.int64), table.shape[1] - 2)
        a = pos - k
        rows = np.clip(np.asarray(rows, dtype=np.int64), 0, table.shape[0] - 1)
        return (1.0 - a) * table[rows, k] + a * table[rows, k + 1]

    def density_at(self, rows, d):
        return self._lookup(self.density, rows, d)

    def tail_at(self, rows, d):
        return self._lookup(self.tail, rows, d)

    def save(self, path):
        np.savez_compressed(path, density=self.density, tail=self.tail, step=self.step,
                            num_disparities=self.num_disparities, sigma_d=self.sigma_d)

    @classmethod
    def load(cls, path):
        z = np.load(path)
        return cls(z['density'], z['tail'], float(z['step']), float(z['num_disparities']), float(z['sigma_d']))


def first_surface_cdf(x, r, sigma, eps, max_range):
    """P(Z* <= x) for the Gaussian-plus-uniform range model."""
    return (1.0 - eps) * ndtr((x - r) / sigma) + eps * np.clip(x / max_range, 0.0, 1.0)


def ray_samples(origins, directions, lengths, step):
    """Points every `step` metres along each ray, from step / 2 up to its length.

    Returns:
        (points (M, 3), ray index (M,), distance along the ray (M,)).
    """
    counts = np.maximum(np.ceil(np.asarray(lengths, dtype=float) / step).astype(np.int64), 0)
    ray = np.repeat(np.arange(len(counts)), counts)
    start = np.repeat(np.cumsum(counts) - counts, counts)
    s = (np.arange(len(ray)) - start + 0.5) * step
    origins = np.broadcast_to(np.asarray(origins, dtype=float), (len(counts), 3))
    points = origins[ray] + np.asarray(directions, dtype=float)[ray] * s[:, None]
    return points, ray, s


def one_ray_per_voxel(endpoints, eps, resolution):
    """Indices of one ray per endpoint voxel: the one least likely to be a mismatch.

    Neighbouring pixels of one image share their matching errors; letting each
    of them vote would count one observation many times over.
    """
    keys = np.floor(np.asarray(endpoints, dtype=float) / resolution).astype(np.int64)
    order = np.argsort(np.asarray(eps, dtype=float), kind='stable')
    _, first = np.unique(keys[order], axis=0, return_index=True)
    return np.sort(order[first])


def ray_evidence(origins, directions, ranges, sigmas, eps, max_range, prior, resolution, limits=None):
    """Evidence samples of a bundle of depth rays.

    Args:
        origins: (3,) or (N, 3) ray origins (m, world frame).
        directions: (N, 3) unit directions.
        ranges: (N,) measured range of the first surface along each ray (m).
        sigmas: (N,) standard deviation of that range (m).
        eps: (N,) probability that the measurement is an outlier.
        max_range: R of the outlier model (m).
        prior: voxel prior p0.
        resolution: voxel edge (m); samples are half a voxel apart and each
            stands for a voxel-long interval centred on it.
        limits: optional (N,) distance at which each ray leaves the map; no
            samples are made beyond it (they would fall outside the grid).

    Returns:
        (points (M, 3), evidence (M,)) for `EvidenceGrid.add_frame`.
    """
    ranges, sigmas, eps = (np.asarray(v, dtype=float) for v in (ranges, sigmas, eps))
    lengths = np.minimum(ranges + TAIL_SIGMAS * sigmas, max_range)
    if limits is not None:
        lengths = np.minimum(lengths, np.asarray(limits, dtype=float))
    points, ray, s = ray_samples(origins, directions, lengths, 0.5 * resolution)
    a = np.maximum(s - 0.5 * resolution, 0.0)
    b = s + 0.5 * resolution
    r, sg, e = ranges[ray], sigmas[ray], eps[ray]
    before = first_surface_cdf(a, r, sg, e, max_range)
    inside = first_surface_cdf(b, r, sg, e, max_range) - before
    p = np.clip(inside + prior * before, 1e-12, 1.0 - 1e-12)
    return points, logit(p) - logit(prior)


def signed_distance_votes(grid, measurement, T_world_cam, max_range, prior, keep=None, limits=None):
    """One signed vote per voxel from one stereo frame: the projective TSDF of KinectFusion, voted as a posterior.

    Voxels visited: those the rays in `keep` pass on the way to r + TAIL_SIGMAS * sigma.
    Each voxel centre c is projected into the rectified left image; the pixel j
    it lands on (row v, nearest, not interpolated, as in KinectFusion) gives the
    measured disparity d_j and mismatch probability eps_j. The centre's own
    disparity is d_c = f B / z_c. Generative model of the pixel: the first
    surface has disparity d* ~ prior h_v (`DisparityPrior`); a right match
    measures d_j ~ N(d*, sigma_d^2), a mismatch d_j ~ U(0, D). Then

        eps'  = eps (1/D) / [(1 - eps) h_v(d_j) + eps (1/D)]      mismatch, given d_j's plausibility
        P     = (1 - eps') Phi((d_j - d_c) / sigma_d) + eps' H_v(d_c)
        F     = 1 - 2 P,  w = 1

    P is the posterior that c lies behind the first surface: a right match
    places the surface around d_j (the likelihood; the row prior is not applied
    there, so rare structures keep the disparity they were measured at); a
    mismatch carries no information, so its share falls back to the prior. A
    near match in a row that looks into open water is implausible (h_v ~ 0),
    eps' -> 1, and the vote becomes the row's prior: free water. With a flat
    prior on [0, R] this is the old Gaussian-plus-U(0, R) ray model.

    d_c < d_j - TAIL_SIGMAS sigma_d: no vote — so far behind the measured surface
    the ray says nothing (KinectFusion's null region; 99.73 % of the Gaussian).

    Args:
        grid: SignedDistanceGrid (geometry only is read).
        measurement: `StereoDepth.measure` output of the frame (rays, rectified
            pixels and disparities, baseline, rectifying rotation and projection).
        T_world_cam: 4x4 pose of the left camera.
        max_range: R of the outlier model (m); rays are not followed beyond it.
        prior: DisparityPrior of the run (its sigma_d and D are the stereo model's).
        keep: indices of the rays that enumerate voxels (default all).
        limits: optional distance at which each kept ray leaves the grid.

    Returns:
        (flat voxel indices, F, w) for `SignedDistanceGrid.add_votes`.
    """
    m = measurement
    ranges, sigmas, eps, disparity = (np.asarray(m[k], dtype=float) for k in ('ranges', 'sigmas', 'eps', 'disparity'))
    R, o = np.asarray(T_world_cam, dtype=float)[:3, :3], np.asarray(T_world_cam, dtype=float)[:3, 3]
    idx = np.arange(len(ranges)) if keep is None else np.asarray(keep, dtype=np.int64)
    lengths = np.minimum(ranges[idx] + TAIL_SIGMAS * sigmas[idx], max_range)
    if limits is not None:
        lengths = np.minimum(lengths, np.asarray(limits, dtype=float))
    samples, _, _ = ray_samples(o, np.asarray(m['directions'], dtype=float)[idx] @ R.T, lengths,
                                0.5 * grid.resolution)
    flat = np.unique(grid.index(samples)[0])
    centre = (grid.flat_centers(flat) - o) @ R                   # camera frame
    rect = centre @ np.asarray(m['rect_rotation'], dtype=float).T
    f, cx, cy = m['rect_projection']
    width, height = m['image_size']
    table = np.full((height, width), -1, np.int64)               # rectified pixel -> its ray
    pix = np.asarray(m['pixels'], dtype=np.int64)
    table[pix[:, 1], pix[:, 0]] = np.arange(len(pix))
    z = np.where(rect[:, 2] > 0, rect[:, 2], np.nan)
    with np.errstate(invalid='ignore'):
        u, v = np.rint(f * rect[:, 0] / z + cx), np.rint(f * rect[:, 1] / z + cy)
    seen = (np.isfinite(u) & np.isfinite(v) & (u >= 0) & (u < width) & (v >= 0) & (v < height))
    ray = np.full(len(flat), -1, np.int64)
    ray[seen] = table[v[seen].astype(np.int64), u[seen].astype(np.int64)]
    has = ray >= 0
    j = ray[has]
    d_c = f * float(m['baseline']) / z[has]
    sigma_d = prior.sigma_d
    vote = d_c >= disparity[j] - TAIL_SIGMAS * sigma_d
    j, d_c = j[vote], d_c[vote]
    row = pix[j, 1]
    uniform = eps[j] / prior.num_disparities
    eps_post = uniform / ((1.0 - eps[j]) * prior.density_at(row, disparity[j]) + uniform)
    p = (1.0 - eps_post) * ndtr((disparity[j] - d_c) / sigma_d) + eps_post * prior.tail_at(row, d_c)
    return flat[has][vote], 1.0 - 2.0 * p, np.ones(len(j))
