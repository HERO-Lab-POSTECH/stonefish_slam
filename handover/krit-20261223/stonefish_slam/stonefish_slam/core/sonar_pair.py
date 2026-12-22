"""Reciprocal Welsch-weighted rigid fit for consecutive sonar scans."""

import numpy as np
from scipy.spatial import cKDTree


def register_pair(source, target, seed, range_bin, min_points, max_translation, max_rotation):
    """Fit target <- source without a pose prior in the rigid least squares.

    Args:
        source: Current sonar returns, (N, 2) in metres.
        target: Previous sonar returns, (M, 2) in metres.
        seed: Navigation (x, y, yaw) for correspondence search and weighting.
        range_bin: Welsch scale in metres, one radial sample.
        min_points: Existing minimum overlap, counted as unique matches.
        max_translation: Existing translation limit relative to seed, metres.
        max_rotation: Existing rotation limit relative to seed, radians.

    Returns:
        (x, y, yaw) in metres and radians, or None for an unusable match.
    """
    p, q = np.asarray(source, dtype=float), np.asarray(target, dtype=float)
    if min(len(p), len(q)) < max(2, min_points):
        return None
    if not (np.isfinite(p).all() and np.isfinite(q).all() and np.isfinite(seed).all()):
        return None
    if not np.isfinite(range_bin) or range_bin <= 0:
        raise ValueError("range_bin must be finite and positive")

    c, s = np.cos(seed[2]), np.sin(seed[2])
    guess = p @ np.array([[c, s], [-s, c]]) + seed[:2]
    distance, forward = cKDTree(q).query(guess)
    reverse = cKDTree(guess).query(q)[1]
    mutual = reverse[forward] == np.arange(len(p))
    if np.count_nonzero(mutual) < max(2, min_points):
        return None

    # One MM surrogate of the Welsch objective (Zhang et al., TPAMI 2021).
    # Freeze associations so a bad update cannot recruit new neighbours.
    a, b = p[mutual], q[forward[mutual]]
    weight = np.exp(-0.5 * (distance[mutual] / range_bin) ** 2)
    total = weight.sum()
    if total == 0:
        return None
    weight /= total
    ma, mb = weight @ a, weight @ b
    h = (a - ma).T @ (weight[:, None] * (b - mb))
    dot, cross = np.trace(h), h[0, 1] - h[1, 0]
    if dot == cross == 0:
        return None
    yaw = np.arctan2(cross, dot)
    c, s = np.cos(yaw), np.sin(yaw)
    xy = mb - ma @ np.array([[c, s], [-s, c]])
    delta = yaw - seed[2]
    if (np.linalg.norm(xy - seed[:2]) > max_translation
            or abs(np.arctan2(np.sin(delta), np.cos(delta))) > max_rotation):
        return None
    return xy[0], xy[1], yaw
