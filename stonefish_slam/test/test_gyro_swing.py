"""Gyro compass swing (core/gyro_swing.py; krit tracks/cov-consistency-v2.md §22.3 T-G1, T-G2, and the node's
IMU feed). The filter and the graph factor are checked against each other; the feed (GyroKeyframeFeed) against
the table the offline replay reads (keyframe_table) and against a closed-form integral."""
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

CHI2_2_99 = 9.210340371976184
SD, SDR, SB, SH = 5.24e-3, 2.42e-6, 2.42e-6, 4.36e-3


@pytest.fixture
def gs(load_module):
    return load_module('stonefish_slam/core/gyro_swing.py', 'gyro_swing_under_test')


def _heading(t):
    """Lawnmower-like: 50 s legs alternating 0 and pi, 12 s turns, 8 s cross legs at pi/2."""
    period = 140.0
    u = t % period
    base = np.where(u < 50, 0.0, np.where(u < 56, np.pi / 2 * (u - 50) / 6, np.where(
        u < 64, np.pi / 2, np.where(u < 70, np.pi / 2 + np.pi / 2 * (u - 64) / 6, np.pi))))
    return np.where(u < 120, base, np.pi - np.pi * (u - 120) / 20)


def _synthetic(seed, B, C, n=420, dt=1.65, step_sd=1e-3):
    rng = np.random.default_rng(seed)
    t = np.arange(n) * dt
    h = _heading(t) + rng.normal(0, 0.01, n)
    V = np.full(n, step_sd ** 2)
    V[0] = 0.0
    lvl = np.cumsum(rng.normal(0, np.sqrt(V)))
    beta = rng.normal(0, np.sqrt(SDR ** 2 + SB ** 2))
    y = 0.3 + lvl + beta * t + B * np.sin(h) + C * np.cos(h) + rng.normal(0, SH, n)
    return t, h, h - y, V


def test_filter_covers_truth_and_increments_telescope(gs):
    """T-G1: the 99 % region holds the true (B, C) in >= 90 % of 50 seeds; the increments plus the prior are the
    filter's last information (rtol 1e-9)."""
    B, C = 4.0e-3, -2.0e-3
    inside = 0
    for seed in range(50):
        t, h, G, V = _synthetic(seed, B, C)
        f = gs.GyroSwing(SD, SDR, SB, SH)
        L, e = f.Lambda0.copy(), np.zeros(2)
        for k in range(len(t)):
            dL, de = f.update(t[k], h[k], G[k], V[k])
            L, e = L + dL, e + de
        mu, P = f.marginal()
        d = mu - np.array([B, C])
        inside += d @ np.linalg.solve(P, d) <= CHI2_2_99
        np.testing.assert_allclose(L, np.linalg.inv(P), rtol=1e-9)
        np.testing.assert_allclose(np.linalg.solve(L, e), mu, rtol=1e-9, atol=1e-12)
    assert inside / 50 >= 0.9


def test_graph_increment_factors_equal_filter_marginal(gs):
    """T-G2: Theta's (B, C) marginal in a gtsam graph (spec prior + the increment factors) is the filter's."""
    gtsam = pytest.importorskip('gtsam')
    t, h, G, V = _synthetic(7, 3.0e-3, 1.0e-3)
    f = gs.GyroSwing(SD, SDR, SB, SH)
    key = gtsam.symbol('t', 0)
    lin = gtsam.Values()
    lin.insert(key, np.zeros(3))
    graph = gtsam.NonlinearFactorGraph()
    graph.add(gtsam.PriorFactorVector(key, np.zeros(3), gtsam.noiseModel.Gaussian.Covariance(
        np.diag([SD ** 2, SD ** 2, SDR ** 2]))))
    for k in range(len(t)):
        dL, de = f.update(t[k], h[k], G[k], V[k])
        graph.add(gs.theta_increment_factor(key, dL, de))
    est = gtsam.GaussNewtonOptimizer(graph, lin).optimize()
    mu, P = f.marginal()
    np.testing.assert_allclose(est.atVector(key)[:2], mu, rtol=1e-6, atol=1e-12)
    np.testing.assert_allclose(gtsam.Marginals(graph, est).marginalCovariance(key)[:2, :2], P, rtol=1e-6)


def test_increment_factor_error_is_zero_at_its_minimum_and_positive_elsewhere(gs):
    """The HessianFactor constant term: error >= 0, 0 at the minimum (a constant 0 made GaussNewton stop at once)."""
    gtsam = pytest.importorskip('gtsam')
    key = gtsam.symbol('t', 0)
    dL, de = np.array([[4.0, 1.0], [1.0, 3.0]]), np.array([0.5, -0.2])
    factor = gs.theta_increment_factor(key, dL, de)
    best = np.zeros(3)
    best[:2] = np.linalg.solve(dL, de)
    at = lambda x: factor.error(_values(gtsam, key, x))  # noqa: E731
    assert at(best) == pytest.approx(0.0, abs=1e-12)
    assert at(best + [0.01, 0.0, 0.0]) > 0 and at(np.zeros(3)) > 0


def _key():
    return pytest.importorskip('gtsam').symbol('t', 0)


def _values(gtsam, key, x):
    v = gtsam.Values()
    v.insert(key, np.asarray(x, float))
    return v


def test_keyframe_table_gap_variance_grows_with_gap_and_rate_change(gs):
    t = np.concatenate([np.arange(0, 10, 0.05), np.arange(10.5, 20, 0.05)])     # one 0.55 s gap at 10 s
    rate = np.radians(10.0) * np.sin(t / 3.0)
    q = np.zeros((len(t), 4))
    yaw = np.radians(10.0) * 3.0 * (1.0 - np.cos(t / 3.0))     # the integral of rate
    q[:, 2], q[:, 3] = np.sin(yaw / 2), np.cos(yaw / 2)
    w = np.zeros((len(t), 3))
    w[:, 2] = rate
    i, h, G, V = gs.keyframe_table(t, q, w, np.array([1.0, 5.0, 9.0, 13.0]), 0.0, 1.745e-5)
    assert V[0] == 0.0 and V[3] > 10 * V[2] > 0      # the interval holding the gap
    np.testing.assert_allclose(h - h[0], G, atol=np.radians(0.2))


# ----------------------------------------------------------------------------- the node's IMU feed
def _imu(t, yaw, rate):
    """A sensor_msgs/Imu stand-in: yaw about z, angular velocity rate about z."""
    sec = int(np.floor(t))
    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=int(round((t - sec) * 1e9)))),
        orientation=SimpleNamespace(x=0.0, y=0.0, z=float(np.sin(yaw / 2)), w=float(np.cos(yaw / 2))),
        angular_velocity=SimpleNamespace(x=0.0, y=0.0, z=float(rate)))


class _Graph:
    def __init__(self):
        self.factors = []

    def add(self, f):
        self.factors.append(f)


def _recording(feed):
    rows = []
    update = feed.filter.update

    def spy(t, h, G, V):
        rows.append((t, h, G, V))
        return update(t, h, G, V)
    feed.filter.update = spy
    return rows


def test_feed_integrates_a_synthetic_imu_stream_between_two_keyframes(gs):
    """A constant yaw rate r over a 20 Hz stream: between keyframes at 4 s and 9 s the gyro yaw G grows by r * 5 s
    (the trapezoid rule is exact), the heading h by the same, and the variance V is the white-rate term
    sigma_w^2 dt^2 / 2 per 50 ms interval (a constant rate has no Brownian-bridge part)."""
    pytest.importorskip('gtsam')
    r, dt, t0 = 0.03, 0.05, 1000.0
    feed = gs.GyroKeyframeFeed(_key(), SD, SDR, SH, wait_s=0.2)
    rows, graph = _recording(feed), _Graph()
    for n in range(0, 241):                       # 12 s
        feed.add_imu(_imu(t0 + n * dt, 0.1 + r * n * dt, r))
    l1 = feed.add_keyframe(graph, 0, t0 + 4.0, t0)
    l2 = feed.add_keyframe(graph, 1, t0 + 9.0, t0)
    assert l1.startswith('[GYRO] key=0') and l2.startswith('[GYRO] key=1')
    assert len(graph.factors) == 2
    (ta, ha, Ga, Va), (tb, hb, Gb, Vb) = rows
    assert tb - ta == pytest.approx(5.0)
    assert Ga == 0.0 and Gb - Ga == pytest.approx(r * 5.0, abs=1e-9)      # stamps are whole nanoseconds
    assert hb - ha == pytest.approx(r * 5.0, abs=1e-12)
    assert ha == pytest.approx(r * 4.0, abs=1e-12)                    # heading is zeroed at t_ref (yaw 0.1 there)
    assert Va == 0.0 and Vb == pytest.approx(100 * feed.rate_sigma ** 2 * dt ** 2 / 2, rel=1e-9)


def test_feed_equals_the_offline_table_exactly(gs):
    """What the node feeds the filter is the row the offline replay reads from keyframe_table over the whole
    recording: same h, G, V to the bit, with a 0.55 s gap and a varying rate in the stream."""
    pytest.importorskip('gtsam')
    t = np.concatenate([np.arange(0, 10, 0.05), np.arange(10.55, 30, 0.05)]) + 500.0
    rate = np.radians(10.0) * np.sin((t - 500.0) / 3.0)
    yaw = np.radians(10.0) * 3.0 * (1.0 - np.cos((t - 500.0) / 3.0)) + 0.7
    kfs = np.array([501.3, 505.0, 509.9, 513.0, 520.2, 528.0])
    q = np.zeros((len(t), 4))
    q[:, 2], q[:, 3] = np.sin(yaw / 2), np.cos(yaw / 2)
    w = np.zeros((len(t), 3))
    w[:, 2] = rate
    msgs = [_imu(t[n], yaw[n], rate[n]) for n in range(len(t))]
    t = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in msgs])     # as the feed reads them
    _, h, G, V = gs.keyframe_table(t, q, w, kfs, 500.0, gs.IMU_RATE_SIGMA)
    feed = gs.GyroKeyframeFeed(_key(), SD, SDR, SH, wait_s=0.2)
    rows, graph = _recording(feed), _Graph()
    k = 0
    for n in range(len(t)):                       # the stream arrives sample by sample; a keyframe is fed as soon as
        feed.add_imu(msgs[n])                     # two samples at or after its stamp are there
        while k < len(kfs) and t[n] >= kfs[k] and n >= 1 and t[n - 1] >= kfs[k]:
            assert feed.add_keyframe(graph, k, kfs[k], 500.0) is not None
            k += 1
    assert k == len(kfs)
    got = np.array([r[1:] for r in rows])
    np.testing.assert_array_equal(got, np.c_[h, G, V])


def test_feed_waits_for_the_imu_then_skips_without_it(gs):
    pytest.importorskip('gtsam')
    feed = gs.GyroKeyframeFeed(_key(), SD, SDR, SH, wait_s=0.3)
    graph = _Graph()
    for n in range(40):
        feed.add_imu(_imu(10.0 + n * 0.05, 0.0, 0.0))     # up to 11.95 s
    assert feed.add_keyframe(graph, 0, 11.5, 10.0) is not None
    started = time.monotonic()
    assert feed.add_keyframe(graph, 1, 15.0, 10.0) is None            # nothing at or after 15 s: waits, then skips
    assert 0.25 < time.monotonic() - started < 2.0 and len(graph.factors) == 1
    assert feed.add_keyframe(graph, 2, 5.0, 10.0) is None             # before the IMU's span: no increment
    threading.Timer(0.1, lambda: [feed.add_imu(_imu(12.0 + n * 0.05, 0.0, 0.0)) for n in range(120)]).start()
    feed.wait_s = 3.0
    assert feed.add_keyframe(graph, 3, 13.0, 10.0) is not None            # the IMU arrives while it waits
    assert len(graph.factors) == 2


def test_feed_drops_a_sample_that_is_not_newer(gs):
    feed = gs.GyroKeyframeFeed(_key(), SD, SDR, SH, wait_s=0.1)
    feed.add_imu(_imu(1.0, 0.0, 0.0))
    feed.add_imu(_imu(1.0, 0.5, 0.0))
    feed.add_imu(_imu(0.9, 0.5, 0.0))
    feed.add_imu(_imu(1.05, 0.0, 0.0))
    assert len(feed._t) == 2
