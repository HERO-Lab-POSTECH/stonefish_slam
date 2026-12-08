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
it nothing is known (the prior p0). sigma and eps come from the stereo noise
model (`stereo_depth`), p0 from `evidence_grid.prior_from_ranges`; there is
no hit/miss constant to tune.

Two parts of a ray are written differently (`ray_evidence`):
    free  more than TAIL_SIGMAS * sigma in front of r: the evidence
          logit(P(occ | ray)) - logit(p0), summed over rays (free water).
    band  within TAIL_SIGMAS * sigma of r: an observation d = r - s of where the
          surface lies, weight (1 - eps) / sigma^2. `EvidenceGrid.add_surface`
          averages the observations of a voxel and takes its evidence once.
          Summing each ray's band evidence instead would make every voxel within
          about 1.7 sigma of the surface occupied when sigma >> voxel (the
          stereo slab of 12-08: the map's seabed sat 1-2 voxels high at 15 m).
"""
import numpy as np
from scipy.special import logit, ndtr

# Rays are sampled up to r + TAIL_SIGMAS * sigma. Beyond that P(Z* < a) differs
# from 1 by less than ndtr(-3) = 0.13 %, i.e. |evidence| < 0.0014: numerically
# nothing, so the truncation changes no voxel's decision.
TAIL_SIGMAS = 3.0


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
    """Free-water evidence and surface observations of a bundle of depth rays.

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
        (points (M, 3), evidence (M,)) of the free part for `EvidenceGrid.add_frame`, then
        (points (K, 3), distance (K,), weight (K,), eps (K,)) of the band for `EvidenceGrid.add_surface`.
        A sample stands for half a voxel of the ray, so its weight is half the ray's: one ray
        counts about once per voxel it crosses.
    """
    ranges, sigmas, eps = (np.asarray(v, dtype=float) for v in (ranges, sigmas, eps))
    lengths = np.minimum(ranges + TAIL_SIGMAS * sigmas, max_range)
    if limits is not None:
        lengths = np.minimum(lengths, np.asarray(limits, dtype=float))
    step = 0.5 * resolution
    points, ray, s = ray_samples(origins, directions, lengths, step)
    r, sg, e = ranges[ray], sigmas[ray], eps[ray]
    d = r - s
    band = d <= TAIL_SIGMAS * sg
    free = ~band
    a = np.maximum(s[free] - 0.5 * resolution, 0.0)
    b = s[free] + 0.5 * resolution
    before = first_surface_cdf(a, r[free], sg[free], e[free], max_range)
    inside = first_surface_cdf(b, r[free], sg[free], e[free], max_range) - before
    p = np.clip(inside + prior * before, 1e-12, 1.0 - 1e-12)
    weight = (1.0 - e[band]) / sg[band] ** 2 * (step / resolution)
    return points[free], logit(p) - logit(prior), points[band], d[band], weight, e[band]
