"""Standalone checks for stonefish_slam.core.sonar_localization. Only synthetic data."""

import numpy as np
from replay_settings import parameters, profile
from scipy.spatial import cKDTree
from stonefish_slam.core.sonar_localization import Settings
from stonefish_slam.core.sonar_localization.frontend import SonarFrontend
from stonefish_slam.core.sonar_localization.geometry import conditional, project
from stonefish_slam.core.sonar_localization.loops import log_ratio
from stonefish_slam.core.sonar_localization.motion import optimize
from stonefish_slam.core.sonar_localization.prediction import condition, greedy
from stonefish_slam.core.sonar_localization.registration import (
    information,
    objective,
    p_value,
    register,
    rotation,
)


def test_settings():
    cfg, options = profile()
    assert (cfg.bins, cfg.beams, cfg.near, cfg.far, cfg.training) == (
        500,
        512,
        0.5,
        40.0,
        20,
    )
    assert cfg.resolution == (0.079, np.deg2rad(130) / 511)
    assert cfg.loop_geometry == dict(
        horizontal_fov=np.deg2rad(130),
        vertical_fov=np.deg2rad(20),
        tilt=np.deg2rad(30),
        range_min=0.5,
        range_max=40.0,
    )
    assert options == dict(
        confidence=0.99,
        pcm_window=20,
        source_frames=5,
        null_per_attempt=5,
        cov_scale=0.041,
        min_pcm=None,
    )
    assert cfg.prior == cfg.sonar == (0.1, 0.1, 0.01) and cfg.navigation == (
        0.2,
        0.2,
        0.02,
    )
    assert (cfg.heading, cfg.max_translation, cfg.max_rotation) == (
        0.00436,
        3.0,
        0.5236,
    )
    np.testing.assert_array_equal(cfg.nav_precision, [25.0, 25.0, 0.0])
    p = parameters()
    del p["ssm.max_rotation"]
    with np.testing.assert_raises(KeyError):
        Settings.from_parameters(p)
    with np.testing.assert_raises(ValueError):
        SonarFrontend(cfg).step(
            np.zeros((cfg.beams, cfg.bins)), [], (0, 0, 0), 0, 0, 0, 0
        )
    print(
        "frozen values, derived resolution and precision, missing field and invalid shape passed"
    )


def test_geometry():

    rng = np.random.default_rng(1221)
    h = np.sort(rng.uniform(4, 8, 512))
    lo = np.r_[rng.uniform(2, 9, 2000), h[80], h[90]]
    hi = lo + np.r_[rng.uniform(0, 3, 2000), h[81] - h[80], 0.0]
    d, ok = conditional(h, lo, hi, 6.0)
    for lower, u, z, v in zip(lo, hi, d, ok):
        x = h[(h >= lower) & (h <= u)]
        assert bool(v) == bool(x.size)
        assert z == (np.median(x) if x.size else np.clip(6.0, lower, u))
    np.testing.assert_array_equal(
        d, conditional(np.sort(rng.permutation(np.tile(h, 2))), lo, hi, 6.0)[0]
    )
    for x in [np.array([]), np.full(512, 6.0)]:
        np.testing.assert_allclose(conditional(x, lo, hi, 6.0)[0], np.clip(6.0, lo, hi))
    pts = rng.normal(size=(1000, 2)) + [9.0, 0.0]
    xy, stats = project(pts, (6.0, 0.04, -0.02, 0.0), h, profile()[0])
    assert stats[1] > 0
    print(
        "inclusive endpoints, direct median, permutation, duplication, empty, constant and slant range passed"
    )


def test_depth():

    rng = np.random.default_rng(1221)
    p = rng.normal(size=(8, 40, 2))
    d = rng.normal(size=p.shape) * 0.05 + [0.3, 0.1]
    C = np.broadcast_to(np.eye(2) * 0.01, p.shape + (2,))
    q = np.full(8, 1 / 8)
    w = rng.random(40)
    a = optimize(p, d, C, q, w, 0.00436)
    b = optimize(*[np.repeat(z, 2, axis=0) for z in (p, d, C, q / 2)], w, 0.00436)
    np.testing.assert_allclose(a, b, atol=1.0e-10)
    print("duplicate depths, conditional normalization and objective checks passed")


def test_registration():

    from scipy.spatial.distance import cdist

    rng = np.random.default_rng(1221)
    a = rng.uniform(-8, 8, (220, 2))
    true = np.array([0.11, -0.04, 0.009])
    b = a @ rotation(true[2]).T + true[:2]
    tree = cKDTree(b)
    rho = 0.25
    x = np.array([0.03, 0.02, 0.01])
    cost, grad = objective(x, a, b, tree, rho)

    def dense(y):
        return -np.exp(
            -0.5 * (cdist(a @ rotation(y[2]).T + y[:2], b) / rho) ** 2
        ).sum() / len(a)

    np.testing.assert_allclose(cost, dense(x), atol=1e-12, rtol=0)
    h = 1e-6
    fd = [(dense(x + d) - dense(x - d)) / (2 * h) for d in h * np.eye(3)]
    np.testing.assert_allclose(grad, fd, rtol=1e-7, atol=1e-8)
    inverse = np.r_[-rotation(-x[2]) @ x[:2], -x[2]]
    np.testing.assert_allclose(
        cost, objective(inverse, b, a, cKDTree(a), rho)[0], rtol=1e-12
    )
    fit, status = register(a, b, tree, rho, np.zeros(3))
    np.testing.assert_allclose(fit, true, atol=2.0e-5)
    assert status == 0
    print("dense value, finite difference, inverse and rigid recovery passed", fit)


def test_information():

    rng = np.random.default_rng(1221)
    p = rng.normal(size=(70, 2))
    w = rng.random((129, len(p)))
    H = np.zeros((len(p), 2, 3))
    H[:, :, :2] = np.eye(2)
    H[:, :, 2] = np.c_[-p[:, 1], p[:, 0]]
    D = np.linalg.det(np.einsum("bi,ijk,ijl->bkl", w, H, H))
    np.testing.assert_allclose(D, information(p, w), rtol=1.0e-12)
    np.testing.assert_allclose(
        D, information(np.c_[p[:, 1], -p[:, 0]] + [4.0, 7.0], w), rtol=1.0e-12
    )
    w[:, 1:] = 0
    assert not information(p, w).any()
    assert p_value(p, p, [0.0, 0.0, 0.0], 0.25, 990, 1221) == 1 / 991.0
    print(
        "D determinant, planar rigid invariance, rank deficiency and diagonal permutation passed"
    )


def test_condition():

    rng = np.random.default_rng(1221)
    for _ in range(100):
        A = rng.normal(size=(12, 12))
        P = A @ A.T + np.eye(12)
        C = rng.normal(size=(3, 12))
        H = rng.normal(size=(9, 12))
        R = np.diag(rng.uniform(0.01, 1.0, 9))
        z = rng.normal(size=9)
        e = rng.normal(size=3)
        post = np.linalg.inv(np.linalg.inv(P) + H.T @ np.linalg.solve(R, H))
        correct = C @ post @ H.T @ np.linalg.solve(R, z)
        for order in [np.arange(9), rng.permutation(9)]:
            S = (H @ P @ H.T + R)[np.ix_(order, order)]
            cross = (C @ P @ H.T)[:, order]
            Q = C @ P @ C.T
            y, B = condition(e, Q, cross, S, z[order])
            np.testing.assert_allclose(y, e - correct, atol=1.0e-9)
            np.testing.assert_allclose(B, C @ post @ C.T, atol=1.0e-9)
            y0, B0 = condition(e, Q, cross * 0, S, z[order])
            np.testing.assert_array_equal(y0, e)
            np.testing.assert_allclose(B0, Q, atol=1.0e-10)
    print("100 batch precision solutions, order, zero cross-covariance passed")

    def independent(k, used):
        return [1.0, 2.0, 1.0, -0.2][k]

    for keys in [[0, 1, 2, 3], [2, 3, 1, 0]]:
        assert greedy(keys, (), independent, int) == (4.0, [1, 0, 2])

    def repeated(k, used):
        m = len(used)
        P = np.eye(3) / (1.0 + 100.0 * m)
        return log_ratio(np.zeros(3), P, 0.01 * np.eye(3), 11.34486673)

    a = greedy([3, 1, 2, 0], (), repeated, int)
    b = greedy([1, 3, 0, 2], (), repeated, int)
    assert a == b and len(a[1]) >= 1
    assert repeated(1, (0,)) < repeated(0, ())
    print("key order, independent evidence and repeated measurements passed")


if __name__ == "__main__":
    test_settings()
    test_geometry()
    test_depth()
    test_registration()
    test_information()
    test_condition()
