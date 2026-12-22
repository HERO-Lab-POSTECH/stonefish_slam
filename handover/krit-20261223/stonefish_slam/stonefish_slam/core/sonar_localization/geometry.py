"""Forward-sonar aperture geometry and first-return depth distribution."""

import numpy as np
from stonefish_slam.core.sonar_floor import FirstReturnDrop

from .matching import point_cov


def axes(points, pose, cfg):
    """Level-frame centre ray and up vector, scaled to measured slant range."""
    h, roll, pitch, _ = pose
    c, s = np.cos(cfg.tilt), np.sin(cfg.tilt)
    beta = np.arctan2(points[:, 1], points[:, 0] * c + h * s)
    distance = np.sqrt(np.sum(points**2, axis=1) + h * h)
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    rot = np.array([[cp, sp * sr, sp * cr], [0, cr, -sr], [-sp, cp * sr, cp * cr]])
    bore = np.c_[c * np.cos(beta), np.sin(beta), s * np.cos(beta)]
    up = np.array([s, 0.0, -c])
    return (bore @ rot.T) * distance[:, None], distance[:, None] * (rot @ up)


def interval(ray, z, cfg):
    a, b = ray
    centre = z + a[:, 2] * np.cos(cfg.vertical / 2)
    width = np.abs(b[:, 2]) * np.sin(cfg.vertical / 2)
    return centre - width, centre + width


def at_depth(ray, dz):
    a, b = ray
    # z=A*cos(e)+B*sin(e) with B negative for this sonar mounting.
    theta = np.arctan2(a[:, 2], -b[:, 2])
    elev = theta - np.arcsin(np.clip(dz / np.hypot(a[:, 2], b[:, 2]), -1, 1))
    return a[:, :2] * np.cos(elev[:, None]) + b[:, :2] * np.sin(elev[:, None])


def lift(obs, now, prev, cfg):
    if obs is None:
        return None, None
    a, b, _, _, _ = obs
    ra, rb = axes(a, now, cfg), axes(b, prev, cfg)
    lo, hi = interval(ra, now[3], cfg)
    lo2, hi2 = interval(rb, prev[3], cfg)
    lower, upper = np.maximum(lo, lo2), np.minimum(hi, hi2)
    ok = lower <= upper
    common = np.clip((now[0] + now[3] + prev[0] + prev[3]) / 2, lower, upper)
    p, q = at_depth(ra, common - now[3])[ok], at_depth(rb, common - prev[3])[ok]
    ca = point_cov(p, *cfg.resolution)
    cb = point_cov(q, *cfg.resolution)
    return (p, q, ca, cb, np.ones(len(p))), tuple(col[ok] for col in obs)


def first_return(cfg):
    return FirstReturnDrop(
        cfg.bins,
        cfg.beams,
        cfg.near,
        cfg.far,
        cfg.horizontal,
        cfg.vertical,
        cfg.tilt,
        cfg.training,
    )


def heights(image, pose, sensor):
    rows = sensor.edge_rows(image)
    down = sensor.edge_ray_down(*pose[1:3])
    ok = (rows >= 0) & (down > 0)
    return np.sort(sensor.ranges[rows[ok]] * down[ok])


def conditional(h, low, high, reference):
    left = np.searchsorted(h, low, side="left")
    right = np.searchsorted(h, high, side="right")
    valid = left < right
    total = left[valid] + right[valid]
    d = np.clip(reference, low, high)
    d[valid] = (h[(total - 1) // 2] + h[total // 2]) / 2.0
    return d, valid


def project(points, pose, h, cfg):
    points = np.asarray(points, dtype=float).reshape((-1, 2))
    ray = axes(points, pose, cfg)
    lo, hi = interval(ray, 0.0, cfg)
    d, valid = conditional(h, lo, hi, pose[0])
    xy = at_depth(ray, d)
    np.testing.assert_allclose(
        (xy**2).sum(axis=1) + d**2,
        (points**2).sum(axis=1) + pose[0] ** 2,
        atol=1.0e-9,
        rtol=1.0e-11,
    )
    old = at_depth(ray, np.clip(pose[0], lo, hi))
    shift = np.linalg.norm(xy - old, axis=1)
    return xy, np.array([len(points), valid.sum(), shift.sum(), shift @ shift])
