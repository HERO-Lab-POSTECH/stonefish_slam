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


def ray_evidence_given_map(origins, directions, ranges, sigmas, eps, max_range, prior, resolution, occupancy_of,
                           limits=None):
    """Evidence of a bundle of depth rays, each voxel judged with the others as the map holds them now.

    A ray reports where the first surface along it lies, so its voxels are not independent: the one that holds the
    surface hides those behind it and needs those in front of it empty. `ray_evidence` drops that and scores every
    voxel alone, which adds a positive vote to every voxel within the range noise on every frame (a slab that grows
    thicker with each look). Here, for the voxels 1..K a ray crosses in order of distance, with q_j the map's
    present occupancy of voxel j and g_k the density of the measured range if the first surface lay in voxel k
    (`first_surface_cdf` over the stretch the ray spends in k, divided by its length):

        T_i = prod_{j<i} (1 - q_j)                        the ray reaches voxel i
        A_i = sum_{k<i} T_k q_k g_k                       a voxel in front explains the range
        B_i = q_{i+1} g_{i+1} + (1 - q_{i+1}) B_{i+1}     with i empty, what lies behind explains it
        evidence_i = ln (A_i + T_i g_i) / (A_i + T_i B_i)

    the likelihood ratio of the range for voxel i occupied against empty. Numerator and denominator are the ray's
    messages to an occupancy node in MRFMap (Shankar & Michael, arXiv:2006.03512, eqs. 13-14) evaluated once with
    the present map as the incoming belief, and the binary-map case of the confidence-rich grid update
    (Agha-mohammadi et al., arXiv:2006.15754, eqs. 18-22). Beyond the last voxel the ray is followed to, the map is
    taken at its prior: B_K = prior / resolution * (F(max_range) - F(length)) + eps / max_range.

    Voxels crossed by several rays of the frame get the mean of their evidences, one update per frame
    (`EvidenceGrid.add_frame`'s rule: the samples of one frame share their errors).

    Args:
        origins, directions, ranges, sigmas, eps, max_range, limits: as `ray_evidence`.
        prior: occupancy of a voxel nothing is known about (the map's prior).
        resolution: voxel edge (m).
        occupancy_of: callable, (M, 3) voxel centres -> (M,) present occupancy q in [0, 1].

    Returns:
        (voxel centres (V, 3), evidence (V,), rays through each voxel (V,)).
    """
    ranges, sigmas, eps = (np.asarray(v, dtype=float) for v in (ranges, sigmas, eps))
    lengths = np.minimum(ranges + TAIL_SIGMAS * sigmas, max_range)
    if limits is not None:
        lengths = np.minimum(lengths, np.asarray(limits, dtype=float))
    step = 0.5 * resolution
    points, ray, s = ray_samples(origins, directions, lengths, step)
    if len(ray) == 0:
        return np.empty((0, 3)), np.empty(0), np.empty(0, np.int64)
    # voxel index packed into one integer (21 bits an axis, as cell_model::pack_key): one sort instead of three
    keys = np.floor(points / resolution).astype(np.int64) + (1 << 20)
    keys = (keys[:, 0] << 42) | (keys[:, 1] << 21) | keys[:, 2]
    # a cell: the run of consecutive samples a ray spends in one voxel
    first = np.flatnonzero(np.r_[True, (ray[1:] != ray[:-1]) | (keys[1:] != keys[:-1])])
    last = np.r_[first[1:], len(ray)] - 1
    cell_ray = ray[first]
    a, b = s[first] - 0.5 * step, s[last] + 0.5 * step
    r, sg, e = ranges[cell_ray], sigmas[cell_ray], eps[cell_ray]
    g = (first_surface_cdf(b, r, sg, e, max_range) - first_surface_cdf(a, r, sg, e, max_range)) / (b - a)
    packed, slot = np.unique(keys[first], return_inverse=True)
    voxels = np.stack([packed >> 42, (packed >> 21) & 0x1FFFFF, packed & 0x1FFFFF], axis=1) - (1 << 20)
    q = np.clip(np.asarray(occupancy_of((voxels + 0.5) * resolution), dtype=float), 0.0, 1.0)[slot]

    # rays x cells, padded with cells that hold nothing (q = 0, g = 0): they change neither product nor sum
    rays, count = np.unique(cell_ray, return_counts=True)
    row = np.searchsorted(rays, cell_ray)
    col = np.arange(len(cell_ray)) - np.repeat(np.cumsum(count) - count, count)
    G, Q = np.zeros((len(rays), count.max())), np.zeros((len(rays), count.max()))
    G[row, col], Q[row, col] = g, q
    reach = np.ones_like(Q)
    reach[:, 1:] = np.cumprod(1.0 - Q, axis=1)[:, :-1]                       # T
    share = reach * Q * G
    front = np.cumsum(share, axis=1) - share                                 # A
    rr, ss, ee = ranges[rays], sigmas[rays], eps[rays]
    behind = np.empty_like(Q)                                                # B
    nxt = (prior / resolution * (first_surface_cdf(max_range, rr, ss, ee, max_range)
                                 - first_surface_cdf(lengths[rays], rr, ss, ee, max_range)) + ee / max_range)
    for k in range(Q.shape[1] - 1, -1, -1):
        behind[:, k] = nxt
        nxt = Q[:, k] * G[:, k] + (1.0 - Q[:, k]) * nxt
    tiny = np.finfo(float).tiny
    ratio = (front + reach * G + tiny) / (front + reach * behind + tiny)
    evidence = np.log(ratio[row, col])
    hits = np.bincount(slot, minlength=len(voxels))
    return (voxels + 0.5) * resolution, np.bincount(slot, weights=evidence, minlength=len(voxels)) / hits, hits


def frame_evidence(measurement, T_world_sensor, max_range, resolution, map_range, stored_of):
    """Evidence of one frame of depth rays for a map that stores evidence on a prior: everything of
    `SonarMapping3D.process_depth_rays` that needs no map but one read of it.

    It can run in another process than the map's: `stored_of` is the only call that reaches the map.

    Args:
        measurement: 'directions' (N, 3) in the sensor frame, 'ranges', 'sigmas' (m), 'eps' (mismatch probability).
        T_world_sensor: 4x4 pose of the sensor the rays leave from.
        max_range: R of the rays' mismatch model (m).
        resolution: voxel edge (m).
        map_range: the map's reach (m): rays are followed no further, and the prior occupancy of a voxel is
            resolution / map_range (`cell_model::prior_occupancy`).
        stored_of: callable, (M, 3) voxel centres -> (M,) stored probabilities (0.5 = never observed).

    Returns:
        (voxel centres (V, 3), evidence (V,), rays used, origin (3,)).
    """
    T = np.asarray(T_world_sensor, dtype=float)
    origin = T[:3, 3]
    ranges, sigmas, eps = (np.asarray(measurement[k], dtype=float) for k in ('ranges', 'sigmas', 'eps'))
    directions = np.asarray(measurement['directions'], dtype=float) @ T[:3, :3].T
    keep = one_ray_per_voxel(origin + directions * ranges[:, None], eps, resolution)
    prior = resolution / map_range

    def occupancy_of(centres):                         # cell_model::occupancy: the stored evidence on the prior
        stored = np.asarray(stored_of(centres), dtype=float)
        odds = stored / (1.0 - stored) * prior / (1.0 - prior)
        return odds / (1.0 + odds)

    centres, evidence, _ = ray_evidence_given_map(
        origin, directions[keep], ranges[keep], sigmas[keep], eps[keep], max_range, prior, resolution, occupancy_of,
        limits=np.full(len(keep), map_range))
    return centres, evidence, len(keep), origin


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
