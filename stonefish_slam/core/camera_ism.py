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
the voxel centre through the pixel it projects to (tracks/map-m1.md 10).
"""
import numpy as np
from scipy.special import erf, logit, ndtr

# Rays are sampled up to r + TAIL_SIGMAS * sigma. Beyond that P(Z* < a) differs
# from 1 by less than ndtr(-3) = 0.13 %, i.e. |evidence| < 0.0014: numerically
# nothing, so the truncation changes no voxel's decision.
TAIL_SIGMAS = 3.0

# Signed-distance votes lighter than this are not cast: 1e-3 of a sure vote, the
# same numerical pruning as the sonar's `negligible` pixels. A vote that light is
# an observation that is almost surely invalid, and alone it would still mark
# its voxel as observed.
NEGLIGIBLE_WEIGHT = 1e-3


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


def signed_distance_votes(grid, measurement, T_world_cam, max_range, keep=None, limits=None):
    """One signed vote per voxel from one stereo frame: the projective TSDF of KinectFusion.

    Voxels visited: those the rays in `keep` pass on the way to r + max(TAIL_SIGMAS * sigma, resolution).
    Each voxel centre c is projected into the rectified left image, and the
    pixel it lands on (nearest, not interpolated, as in KinectFusion) gives the
    measured range r, its deviation sigma and mismatch probability eps. With
    eta = r - |c - o|, the centre's distance in front of the measured surface:

        eta < -max(TAIL_SIGMAS * sigma, res)
                                     no vote: so far behind the measured surface the
                                     ray says nothing (KinectFusion's null region;
                                     TAIL_SIGMAS sigma bounds the range error to 99.73 %)
        otherwise                    F = erf(eta / (sqrt(2) sigma)) = 1 - 2 P(Z* < |c - o|),
                                     w = 1 - eps

    The null region is never narrower than one voxel (`grid.resolution`). That is not a tuned value but the
    sampling condition of the zero crossing: when 3 sigma < res, the first voxel centre behind the surface can
    lie farther than 3 sigma behind the measured range, gets no vote, and the column has no inside voxel and so
    no surface. One voxel of reach guarantees that centre is observed.

    F is KinectFusion's truncated distance Psi with the straight ramp replaced by
    the range likelihood itself, so the ramp width is sigma, not a set value. A
    mismatch says nothing about this voxel, so it does not vote: its share eps
    leaves the weight. Votes lighter than NEGLIGIBLE_WEIGHT are not cast.

    Args:
        grid: SignedDistanceGrid (geometry only is read).
        measurement: `StereoDepth.measure` output of the frame (camera frame rays,
            rectified pixels, rectifying rotation and projection, image size).
        T_world_cam: 4x4 pose of the left camera.
        max_range: R of the outlier model (m); rays are not followed beyond it.
        keep: indices of the rays that enumerate voxels (default all).
        limits: optional distance at which each kept ray leaves the grid.

    Returns:
        (flat voxel indices, F, w) for `SignedDistanceGrid.add_votes`.
    """
    m = measurement
    ranges, sigmas, eps = (np.asarray(m[k], dtype=float) for k in ('ranges', 'sigmas', 'eps'))
    R, o = np.asarray(T_world_cam, dtype=float)[:3, :3], np.asarray(T_world_cam, dtype=float)[:3, 3]
    idx = np.arange(len(ranges)) if keep is None else np.asarray(keep, dtype=np.int64)
    reach = np.maximum(TAIL_SIGMAS * sigmas[idx], grid.resolution)
    lengths = np.minimum(ranges[idx] + reach, max_range)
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
    eta = ranges[j] - np.linalg.norm(centre[has], axis=1)
    vote = eta >= -np.maximum(TAIL_SIGMAS * sigmas[j], grid.resolution)
    j, eta = j[vote], eta[vote]
    weight = 1.0 - eps[j]
    cast = weight >= NEGLIGIBLE_WEIGHT
    return (flat[has][vote][cast], erf(eta[cast] / (np.sqrt(2.0) * sigmas[j][cast])), weight[cast])
