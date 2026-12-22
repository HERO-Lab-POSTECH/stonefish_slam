"""Descriptor association, point uncertainty and the stationary-return mixture."""

import cv2
import numpy as np
from scipy.optimize import brentq
from stonefish_slam.core.sonar_gnc import rigid_fit


def rotation(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s], [s, c]])


def point_cov(x, step, beam):
    """Radial uncertainty in metres, beam uncertainty in radians."""
    u = x / np.maximum(np.linalg.norm(x, axis=1, keepdims=True), np.finfo(float).tiny)
    v = x @ rotation(np.pi / 2)
    return (
        step**2 * u[:, :, None] * u[:, None, :]
        + beam**2 * v[:, :, None] * v[:, None, :]
    )


def associate(current, history, step, beam):
    """Generate descriptor-only matches projected to the preceding body frame."""
    a, da = current
    rows = []
    if da is None:
        return None
    for gap, ((b, db), relative) in enumerate(history, 1):
        if db is None:
            continue
        matches = cv2.BFMatcher(cv2.NORM_L2, crossCheck=True).match(da, db)
        seen_a, seen_b, idx = set(), set(), []
        for m in sorted(matches, key=lambda m: m.distance):
            x, y = tuple(a[m.queryIdx]), tuple(b[m.trainIdx])
            if x not in seen_a and y not in seen_b:
                seen_a.add(x)
                seen_b.add(y)
                idx.append((m.queryIdx, m.trainIdx))
        if not idx:
            continue
        i, j = np.asarray(idx).T
        r = rotation(relative[2])
        target = b[j] @ r.T + relative[:2]
        cov = r @ point_cov(b[j], step, beam) @ r.T
        rows.append(
            (a[i], target, point_cov(a[i], step, beam), cov, np.full(len(i), gap))
        )
    if not rows:
        return None
    return tuple(np.concatenate(z) for z in zip(*rows))


def density(delta, cov):
    """Normalized likelihood in inverse square metres."""
    r2 = np.einsum("ni,nij,nj->n", delta, np.linalg.inv(cov), delta)
    return np.exp(-r2 / 2) / (2 * np.pi * np.sqrt(np.linalg.det(cov)))


def infer(world, null):
    """Concave log likelihood, including the two boundary solutions."""
    lr = world / null
    diff = lr - 1
    if diff.sum() <= 0:
        return 0.0, np.zeros(len(lr)), -4 * np.log(len(lr))

    def derivative(f):
        return np.sum(diff / ((1 - f) + f * lr))

    with np.errstate(divide="ignore", over="ignore"):
        f = 1.0 if derivative(1.0) >= 0 else brentq(derivative, 0.0, 1.0)
    mix = (1 - f) + f * lr
    return f, f * lr / mix, 2 * np.log(mix).sum() - 4 * np.log(len(lr))


def solve(obs, seed, area, original, translation, nav_sigma, yaw_sigma):
    """Estimate a rigid motion from one-to-one observed correspondences."""
    if obs is None or len(obs[0]) < 2:
        return None, 0.0, 0.0, 0, 0.0, 0.0
    a, b, ca, cb, _ = obs
    r = rotation(seed[2])
    p = a @ r.T
    j = p @ rotation(np.pi / 2)
    cov = (
        r @ ca @ r.T
        + cb
        + 2 * yaw_sigma**2 * j[:, :, None] * j[:, None, :]
        + nav_sigma**2 * np.eye(2)
    )
    world = density(p + seed[:2] - b, cov)
    oa, ob, oca, ocb, _ = original
    body = density(oa - ob, oca + ocb)
    f, w, gain = infer(world, 0.5 * (body + 1 / area))
    if gain <= 0:
        return None, 0.0, 0.0, len(a), f, gain
    est = rigid_fit(a, b, w)
    if est is None:
        return None, 0.0, 0.0, len(a), f, gain
    centre = (w @ a) / w.sum()
    ratio = (w @ np.sum((a - centre) ** 2, axis=1)) / (w @ np.sum(a * a, axis=1))
    x = translation(p, b, w)
    if x is None:
        return None, ratio, 0.0, len(a), f, gain
    return (x[0], x[1], est[0][2]), ratio, w.sum() ** 2 / (w @ w), len(a), f, gain
