"""core/heading_bias.py — the heading-bias state and the loop gate's prior (krit
tracks/cov-consistency-design.md §4.2, §5; test names are the design's T numbers).

Expected values are first-order algebra checked three ways: a numerical derivative of the
navigation's relative pose (T3), gtsam.Marginals of the graph the node builds (T18), and
Monte-Carlo spreads of a generative navigation model (T5, T17). T5 and T17 generate and evaluate
with the same model, so they pass by construction once the algebra is right — whether the model
fits a run is the log check T20, not a unit test.
"""
import ast
import importlib.util
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.stats import binom, chi2

gtsam = pytest.importorskip('gtsam')

ROOT = Path(__file__).resolve().parents[1]
D2R = np.pi / 180.0
SPEC = dict(deviation_sigma=0.3 * D2R, drift_sigma=0.5 * D2R / 3600.0, scale_sigma=0.002,
            heading_sigma=4.36e-3, start_heading_sigma=0.01)
J = np.array([[0.0, -1.0], [1.0, 0.0]])


@pytest.fixture
def hb(load_factor_graph):
    """heading_bias.py next to the factor_graph / conversions load_factor_graph put in place."""
    spec = importlib.util.spec_from_file_location('stonefish_slam.core.heading_bias',
                                                  str(ROOT / 'core' / 'heading_bias.py'))
    mod = importlib.util.module_from_spec(spec)
    sys.modules['stonefish_slam.core.heading_bias'] = mod
    spec.loader.exec_module(mod)
    mod.fg_mod = load_factor_graph
    yield mod
    sys.modules.pop('stonefish_slam.core.heading_bias', None)


def X(k):
    return gtsam.symbol('x', k)


def rot(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s], [s, c]])


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


# ----------------------------------------------------------------------------- synthetic runs
def lawnmower(legs=4, steps=18, step=0.66, turn_r=2.0, turn_n=10, v=0.387, seed=1):
    """Legs along +-x joined by semicircles; one keyframe per step. Returns p (N, 2), psi (N,),
    t (N,), C (N, 2) — the diagonal position covariance of each increment (as the node puts it)."""
    pts, psi = [np.zeros(2)], [0.0]
    for n in range(legs):
        sign = 1.0 if n % 2 == 0 else -1.0
        for _ in range(steps):
            pts.append(pts[-1] + step * np.array([sign, 0.0]))
            psi.append(psi[-1])
        if n < legs - 1:
            d = 1.0 if n % 2 == 0 else -1.0
            dth = d * np.pi / turn_n
            for _ in range(turn_n):
                mid = psi[-1] + 0.5 * dth
                pts.append(pts[-1] + 2.0 * turn_r * np.sin(abs(dth) / 2) * np.array([np.cos(mid), np.sin(mid)]))
                psi.append(psi[-1] + dth)
    p, psi = np.array(pts), wrap(np.array(psi))
    t = np.r_[0.0, np.cumsum(np.hypot(*np.diff(p, axis=0).T) / v)]
    rng = np.random.default_rng(seed)
    C = np.zeros((len(p), 2))
    for l in range(1, len(p)):
        C[l] = np.array([4e-6, 1.5e-6]) * (1 + 0.5 * rng.random(2))
    return p, psi, t, C


def model_of(hb, p, psi, t, C, **kw):
    m = hb.HeadingBiasModel(**{**SPEC, **kw})
    for k in range(len(p)):
        m.observe_keyframe(k, gtsam.Pose2(p[k][0], p[k][1], psi[k]), t[k], None if k == 0 else np.diag(C[k]))
    return m


def g_of(psi, t, psi0, t0):
    return np.array([np.sin(psi) - np.sin(psi0), np.cos(psi) - np.cos(psi0), t - t0])


def navigation(p, psi, t, theta, s=0.0, w=None, n=None):
    """The navigation as the graph composes it: increment l turned by the bias at the interval's
    middle (heading and time) and by keyframe l-1's white heading error, scaled by 1 + s, plus the
    increment noise n_l in keyframe l's frame; keyframe heading psi + e + w."""
    N = len(p)
    w = np.zeros(N) if w is None else w
    pm = np.zeros_like(p)
    pm[0] = p[0]
    for l in range(1, N):
        mid = psi[l - 1] + 0.5 * wrap(psi[l] - psi[l - 1])
        e = g_of(mid, 0.5 * (t[l] + t[l - 1]), psi[0], t[0]) @ theta
        step = rot(e + w[l - 1]) @ ((1.0 + s) * (p[l] - p[l - 1]))
        if n is not None:
            step = step + rot(psi[l]) @ n[l]
        pm[l] = pm[l - 1] + step
    psim = np.array([psi[k] + g_of(psi[k], t[k], psi[0], t[0]) @ theta + w[k] for k in range(N)])
    return pm, psim


def rel_pose(p, psi, j, i):
    return gtsam.Pose2(p[j][0], p[j][1], psi[j]).between(gtsam.Pose2(p[i][0], p[i][1], psi[i]))


def frob(A, B):
    return float(np.linalg.norm(A - B) / np.linalg.norm(A))


# ----------------------------------------------------------------------------- T3, T4
def test_bias_jacobian_in_gate_frame(hb):
    """T3: T G_ji (the middle form) is the derivative of the prediction error Logmap(pred^-1 truth)
    — with the sign of an error, -T G — on a navigation turned step by step at each step's middle
    heading. Same-direction, crossing (+-90 deg) and opposite pairs."""
    p, psi, t, C = lawnmower()
    m = model_of(hb, p, psi, t, C)
    h = 1e-6
    pairs = [(5, 15), (10, 23), (10, 45), (3, 70), (20, 100)]
    dpsi = [abs(wrap(psi[i] - psi[j])) for j, i in pairs]
    assert min(dpsi) < 1e-9 and any(abs(d - np.pi / 2) < 0.2 for d in dpsi) and any(abs(d - np.pi) < 1e-9 for d in dpsi)
    for j, i in pairs:
        truth = rel_pose(p, psi, j, i)
        num = np.zeros((3, 3))
        for c in range(3):
            th = np.zeros(3)
            th[c] = h
            out = []
            for sgn in (1.0, -1.0):
                pm, psim = navigation(p, psi, t, sgn * th)
                out.append(gtsam.Pose2.Logmap(rel_pose(pm, psim, j, i).between(truth)))
            num[:, c] = (out[0] - out[1]) / (2 * h)
        TG = m.gate_frame(truth) @ m.jacobian(j, i, 'mid')
        assert frob(-TG, num) <= 1e-4, (j, i, num, -TG)


def test_bias_cov_lawnmower_closed_form(hb):
    """T4: across-track sigma of a pair over opposite legs is sigma_e x along-track path: each leg
    against the first's heading adds 2 e L, half the legs do. Six 29 m legs: 0.3 deg x 174 m = 0.91 m.
    A constant heading offset moves no relative pose."""
    L, n_kf, w = 29.0, 44, 0.5
    pts, psi = [np.zeros(2)], [0.0]
    for leg in range(6):
        u = np.array([1.0, 0.0]) if leg % 2 == 0 else np.array([-1.0, 0.0])
        for _ in range(n_kf):
            pts.append(pts[-1] + (L / n_kf) * u)
            psi.append(0.0 if leg % 2 == 0 else np.pi)
        if leg < 5:   # a short cross-track step at +90 deg, then a turn on the spot to the next leg's heading
            pts.append(pts[-1] + w * np.array([0.0, 1.0]))
            psi.append(np.pi / 2)
            pts.append(pts[-1].copy())
            psi.append(np.pi if leg % 2 == 0 else 0.0)
    p, psi = np.array(pts), wrap(np.array(psi))
    t = np.r_[0.0, np.cumsum(np.hypot(*np.diff(p, axis=0).T) / 0.387)]
    C = np.full((len(p), 2), 1e-6)
    m = model_of(hb, p, psi, t, C, drift_sigma=0.0)
    j, i = 0, len(p) - 1
    G = m.jacobian(j, i, 'mid')
    S = G @ m.prior_cov @ G.T
    n = rot(psi[j]).T @ J @ np.array([1.0, 0.0])
    sigma_n = float(np.sqrt(n @ S[:2, :2] @ n))
    assert sigma_n == pytest.approx(0.3 * D2R * 174.0, rel=1e-6)
    assert sigma_n == pytest.approx(0.911, abs=1e-3)
    # constant offset A: the navigation rotated as a whole, relative poses unchanged
    A = 0.7
    pa = (rot(A) @ p.T).T
    for jj, ii in [(0, 50), (10, 200), (30, len(p) - 1)]:
        e = gtsam.Pose2.Logmap(rel_pose(pa, psi + A, jj, ii).between(rel_pose(p, psi, jj, ii)))
        assert np.allclose(e, 0.0, atol=1e-12)
    assert np.allclose(m.regressor(0), 0.0)   # no constant column: e is zero at the first keyframe


# ----------------------------------------------------------------------------- T5, T17 (Monte Carlo)
def _monte_carlo(m, p, psi, t, C, pairs, M, seed):
    rng = np.random.default_rng(seed)
    P0 = m.prior_cov
    errs = {pr: [] for pr in pairs}
    for _ in range(M):
        theta = rng.multivariate_normal(np.zeros(3), P0)
        s = rng.normal(0.0, SPEC['scale_sigma'])
        w = rng.normal(0.0, SPEC['heading_sigma'], len(p))
        w[0] = rng.normal(0.0, SPEC['start_heading_sigma'])
        n = np.c_[rng.normal(0, np.sqrt(C[:, 0])), rng.normal(0, np.sqrt(C[:, 1]))]
        pm, psim = navigation(p, psi, t, theta, s, w, n)
        for j, i in pairs:
            errs[(j, i)].append(gtsam.Pose2.Logmap(rel_pose(pm, psim, j, i).between(rel_pose(p, psi, j, i))))
    return {k: np.array(v) for k, v in errs.items()}


def test_candidate_prior_nis_consistent(hb):
    """T5: the gate prior's NIS over long pairs has the chi2_3 median (binomial 99 % interval of
    the share below it). Generation = evaluation model: passes by construction (see the module doc)."""
    p, psi, t, C = lawnmower(legs=4)
    m = model_of(hb, p, psi, t, C)
    pairs = [(3, 70), (10, 100), (25, 95)]
    M = 1500
    errs = _monte_carlo(m, p, psi, t, C, pairs, M, seed=5)
    med = chi2.ppf(0.5, 3)
    lo, hi = binom.ppf(0.005, M, 0.5) / M, binom.ppf(0.995, M, 0.5) / M
    for j, i in pairs:
        S = m.relative_cov(j, i, rel_pose(p, psi, j, i), m.prior_cov)
        nis = np.einsum('ni,ij,nj->n', errs[(j, i)], np.linalg.inv(S), errs[(j, i)])
        share = float(np.mean(nis <= med))
        assert lo <= share <= hi, ((j, i), share, lo, hi)


def test_relative_cov_in_gate_frame(hb):
    """T17: on crossing and opposite pairs Sigma_rel (middle-form G, Theta, scale, white heading and
    increment noise) equals the Monte-Carlo covariance of Logmap(pred^-1 truth), every element
    inside its 99 % bootstrap interval."""
    p, psi, t, C = lawnmower(legs=4)
    m = model_of(hb, p, psi, t, C)
    pairs = [(10, 23), (10, 45), (3, 70)]
    errs = _monte_carlo(m, p, psi, t, C, pairs, M=3000, seed=11)
    rng = np.random.default_rng(3)
    for j, i in pairs:
        E = errs[(j, i)]
        S = m.relative_cov(j, i, rel_pose(p, psi, j, i), m.prior_cov)
        boots = np.array([np.cov(E[rng.integers(0, len(E), len(E))].T) for _ in range(300)])
        lo, hi = np.quantile(boots, 0.005, axis=0), np.quantile(boots, 0.995, axis=0)
        assert np.all((S >= lo) & (S <= hi)), ((j, i), S, lo, hi)


# ----------------------------------------------------------------------------- T6
def test_heading_factor_linear_in_theta(hb):
    """T6: the factor's error and Jacobians are the closed form r = wrap(theta_k - psi_k) + g_k^T Theta,
    [0, 0, 1] and g_k^T over sigma; at Theta = 0 it is today's unary heading factor; across +-pi."""
    psi = np.array([0.3, 1.2, np.pi - 0.002, -np.pi + 0.001, -2.0])
    t = np.array([0.0, 10.0, 25.0, 31.0, 50.0])
    p = np.cumsum(np.ones((5, 2)), axis=0)
    m = model_of(hb, p, psi, t, np.full((5, 2), 1e-4))
    sig = SPEC['heading_sigma']
    rng = np.random.default_rng(0)
    for k in range(1, 5):
        f = m.heading_factor(k)
        assert set(f.keys()) == {X(k), m.key}
        for theta_k, T in [(psi[k], np.zeros(3)), (wrap(psi[k] + 0.004), rng.normal(0, 1e-3, 3)),
                           (wrap(-np.pi + 0.0005), np.array([1e-3, -2e-3, 1e-6]))]:
            v = gtsam.Values()
            v.insert(X(k), gtsam.Pose2(1.0, -2.0, theta_k))
            v.insert(m.key, T)
            r = wrap(theta_k - psi[k]) + g_of(psi[k], t[k], psi[0], t[0]) @ T
            assert f.error(v) == pytest.approx(0.5 * r ** 2 / sig ** 2, rel=1e-9, abs=1e-12)
            assert m.heading_residual(k, theta_k, T) == pytest.approx(r, abs=1e-12)
            A, b = f.linearize(v).jacobian()
            order = list(f.keys())
            Ax = A[:, 3 * order.index(X(k)):3 * order.index(X(k)) + 3]
            At = A[:, 3 * order.index(m.key):3 * order.index(m.key) + 3]
            assert np.allclose(Ax, [[0, 0, 1 / sig]]) and np.allclose(At, g_of(psi[k], t[k], psi[0], t[0]) / sig)
            if not T.any():   # Theta = 0: today's factor
                old = gtsam.PriorFactorPose2(X(k), gtsam.Pose2(0, 0, psi[k]),
                                             gtsam.noiseModel.Diagonal.Precisions(np.array([0, 0, 1 / sig ** 2])))
                assert f.error(v) == pytest.approx(old.error(v), rel=1e-9, abs=1e-15)


# ----------------------------------------------------------------------------- graphs
def nav_graph(hb, p, psi, t, C, with_theta, pm=None, psim=None):
    """The node's navigation-only graph: start prior on X(0) (slam_prior_noise), one heading factor per
    keyframe k >= 1, position-only increments with Diagonal.Precisions(1/C, 0). With Theta: the
    model's two-key heading factors and prior."""
    pm = p if pm is None else pm
    psim = psi if psim is None else psim
    m = model_of(hb, pm, psim, t, C)
    g, v = gtsam.NonlinearFactorGraph(), gtsam.Values()
    g.add(gtsam.PriorFactorPose2(X(0), gtsam.Pose2(pm[0][0], pm[0][1], psim[0]),
                                 gtsam.noiseModel.Diagonal.Sigmas(np.array([0.1, 0.1, SPEC['start_heading_sigma']]))))
    for k in range(len(p)):
        v.insert(X(k), gtsam.Pose2(pm[k][0], pm[k][1], psim[k]))
    for l in range(1, len(p)):
        u = rot(psim[l - 1]).T @ (pm[l] - pm[l - 1])
        g.add(gtsam.BetweenFactorPose2(X(l - 1), X(l), gtsam.Pose2(u[0], u[1], wrap(psim[l] - psim[l - 1])),
                                       gtsam.noiseModel.Diagonal.Precisions(np.array([1 / C[l][0], 1 / C[l][1], 0.0]))))
    if with_theta:
        v.insert(m.key, np.zeros(3))
        g.add(m.prior_factor())
        for k in range(1, len(p)):
            g.add(m.heading_factor(k))
    else:
        hm = gtsam.noiseModel.Diagonal.Precisions(np.array([0.0, 0.0, 1 / SPEC['heading_sigma'] ** 2]))
        for k in range(1, len(p)):
            g.add(gtsam.PriorFactorPose2(X(k), gtsam.Pose2(0, 0, psim[k]), hm))
    return m, g, v


def between_cov(rel, ca, cb, cab=None):
    inv = rel.inverse()
    c, s = np.cos(inv.theta()), np.sin(inv.theta())
    A = np.array([[c, -s, inv.y()], [s, c, -inv.x()], [0, 0, 1.0]])
    S = A @ ca @ A.T + cb
    if cab is not None:
        S = S - A @ cab - cab.T @ A.T
    return 0.5 * (S + S.T)


def joint_rel(marg, v, j, i):
    kv = gtsam.KeyVector()
    kv.append(X(j))
    kv.append(X(i))
    jm = marg.jointMarginalCovariance(kv)
    rel = v.atPose2(X(j)).between(v.atPose2(X(i)))
    return rel, between_cov(rel, jm.at(X(j), X(j)), jm.at(X(i), X(i)), jm.at(X(j), X(i)))


def test_nav_cov_matches_graph_marginal(hb):
    """T18: Sigma_odo (W in R(psi_l)) + Sigma_chain (the start prior's sigma for j = 0) equals the joint
    relative marginal of the node's navigation-only graph; with Theta in the graph, plus the start-form
    G P G^T. Pairs from keyframe 0 and across turns; Frobenius <= 1e-4."""
    p, psi, t, C = lawnmower()
    pairs = [(0, 15), (5, 60), (10, 95), (20, 40), (30, 85), (2, 101), (25, 33)]
    for with_theta in (False, True):
        m, g, v = nav_graph(hb, p, psi, t, C, with_theta)
        m.sigma_s = 0.0   # no scale in the graph
        marg = gtsam.Marginals(g, v)
        for j, i in pairs:
            rel, M = joint_rel(marg, v, j, i)
            S = m.relative_cov(j, i, rel, m.prior_cov if with_theta else np.zeros((3, 3)), form='start')
            assert frob(M, S) <= 1e-4, (with_theta, j, i, np.sqrt(np.diag(M)), np.sqrt(np.diag(S)))


def test_independent_sum_double_counts_origin(load_localization):
    """T19 (records today's behaviour): the loop module's independent sum of two keyframe marginals counts
    the start prior twice — shrinking the prior leaves the joint relative covariance unchanged and removes
    most of the independent sum's position spread on a long pair."""
    spec = importlib.util.spec_from_file_location('stonefish_slam.core.loop_closure', str(ROOT / 'core' / 'loop_closure.py'))
    lc = importlib.util.module_from_spec(spec)
    sys.modules['stonefish_slam.core.loop_closure'] = lc
    spec.loader.exec_module(lc)
    try:
        p, psi, t, C = lawnmower()
        out = {}
        for sp in (0.1, 1e-4):
            g, v = gtsam.NonlinearFactorGraph(), gtsam.Values()
            g.add(gtsam.PriorFactorPose2(X(0), gtsam.Pose2(0, 0, 0), gtsam.noiseModel.Diagonal.Sigmas(np.array([sp, sp, 0.01]))))
            hm = gtsam.noiseModel.Diagonal.Precisions(np.array([0.0, 0.0, 1 / SPEC['heading_sigma'] ** 2]))
            for k in range(len(p)):
                v.insert(X(k), gtsam.Pose2(p[k][0], p[k][1], psi[k]))
            for l in range(1, len(p)):
                u = rot(psi[l - 1]).T @ (p[l] - p[l - 1])
                g.add(gtsam.BetweenFactorPose2(X(l - 1), X(l), gtsam.Pose2(u[0], u[1], wrap(psi[l] - psi[l - 1])),
                                               gtsam.noiseModel.Diagonal.Precisions(np.array([1 / C[l][0], 1 / C[l][1], 0.0]))))
                g.add(gtsam.PriorFactorPose2(X(l), gtsam.Pose2(0, 0, psi[l]), hm))
            marg = gtsam.Marginals(g, v)
            j, i = 5, 95
            rel, joint = joint_rel(marg, v, j, i)
            indep = lc.between_cov(rel, marg.marginalCovariance(X(j)), marg.marginalCovariance(X(i)))
            out[sp] = (joint, indep)
        assert frob(out[1e-4][0], out[0.1][0]) <= 1e-6        # the joint relative ignores the origin
        excess = np.trace(out[0.1][1][:2, :2] - out[0.1][0][:2, :2])
        excess_small = np.trace(out[1e-4][1][:2, :2] - out[1e-4][0][:2, :2])
        assert excess > 2 * 0.1 ** 2                           # at least the prior twice, per axis pair
        assert excess_small < 0.1 * excess                     # most of it is the start prior
        assert np.sqrt(out[0.1][1][0, 0]) > 2 * np.sqrt(out[0.1][0][0, 0])
    finally:
        sys.modules.pop('stonefish_slam.core.loop_closure', None)


def test_relative_cov_fallback(hb):
    """T26: the odometry part is the covariance the node put in the increment factor — the random walk
    when the navigation reports no covariance or P_j - P_i is not positive definite (nav_covariance's
    rule), read back from the noise model the graph got."""
    nc_spec = importlib.util.spec_from_file_location('nav_cov_t26', str(ROOT / 'core' / 'nav_covariance.py'))
    nc = importlib.util.module_from_spec(nc_spec)
    nc_spec.loader.exec_module(nc)
    sm_spec = importlib.util.spec_from_file_location('smc_t26', str(ROOT / 'core' / 'scan_match_covariance.py'))
    sm = importlib.util.module_from_spec(sm_spec)
    sm_spec.loader.exec_module(sm)
    q, dt = [1.12e-3, 1.0e-3, 6.17e-3], 1.7
    rw = sm.random_walk_covariance(q, dt)
    P_i = np.diag([1e-2, 2e-2])
    for P_j in (None, P_i - np.diag([1e-3, 0.0])):            # no report; not positive definite
        assert nc.increment_position_covariance(P_i, P_j, 0.3) is None
        noise = gtsam.noiseModel.Diagonal.Precisions(sm.position_only_precisions(rw))
        C = hb.HeadingBiasModel.position_cov(noise)
        assert np.allclose(C, rw[:2, :2])
        m = hb.HeadingBiasModel(**SPEC)
        m.observe_keyframe(0, gtsam.Pose2(0, 0, 0.2), 0.0)
        m.observe_keyframe(1, gtsam.Pose2(0.5, 0.1, 0.9), dt, C)
        m.sigma_psi = m.sigma_0 = 1e-12   # leave the odometry part alone
        Rl, Rj = rot(0.9), rot(0.2)
        assert np.allclose(m.nav_cov(0, 1)[:2, :2], Rj.T @ Rl @ C @ Rl.T @ Rj, atol=1e-15)
    # a reported increment: its own covariance, and a full Gaussian model reads back its position block
    rep = nc.increment_position_covariance(P_i, P_i + np.diag([4e-4, 1e-4]), 0.3)
    full = rw.copy()
    full[:2, :2] = rep
    assert np.allclose(hb.HeadingBiasModel.position_cov(gtsam.noiseModel.Diagonal.Precisions(
        sm.position_only_precisions(full))), np.diag(np.diag(rep)))
    assert np.allclose(hb.HeadingBiasModel.position_cov(gtsam.noiseModel.Gaussian.Covariance(full)), rep)


# ----------------------------------------------------------------------------- T7
def _loop_graph(hb, theta_true, loops, sigma_loop=(0.05, 0.05, 0.005)):
    p, psi, t, C = lawnmower()
    pm, psim = navigation(p, psi, t, theta_true)
    m, g, v = nav_graph(hb, p, psi, t, C, True, pm, psim)
    for j, i in loops:
        g.add(gtsam.BetweenFactorPose2(X(j), X(i), rel_pose(p, psi, j, i),
                                       gtsam.noiseModel.Diagonal.Sigmas(np.array(sigma_loop))))
    est = gtsam.LevenbergMarquardtOptimizer(g, v).optimize()
    return m, g, est, (p, psi, t, C, pm, psim)


def test_theta_learns_from_long_loops(hb):
    """T7: deviation 4 sigma injected, exact long loops across opposite legs: Theta-hat within 3 posterior
    sigma of the truth. No loops: Theta-hat = 0 and its marginal is the prior."""
    sd = SPEC['deviation_sigma']
    theta_true = np.array([4 * sd / np.sqrt(2), -4 * sd / np.sqrt(2), 0.0])
    loops = [(5, 50), (12, 43), (40, 85), (47, 78), (8, 89), (60, 100)]
    m, g, est, _ = _loop_graph(hb, theta_true, loops)
    P = gtsam.Marginals(g, est).marginalCovariance(m.key)
    th = est.atVector(m.key)
    assert np.all(np.abs(th - theta_true) <= 3 * np.sqrt(np.diag(P))), (th, theta_true, np.sqrt(np.diag(P)))
    # legs along +-x excite C (cos psi = +-1); B (sin psi) only in the turns — the loops inform C
    assert np.sqrt(P[1, 1]) < 0.2 * sd and np.sqrt(P[0, 0]) < sd, np.sqrt(np.diag(P))
    m0, g0, est0, _ = _loop_graph(hb, theta_true, [])
    assert np.allclose(est0.atVector(m0.key), 0.0, atol=1e-12)
    assert frob(m0.prior_cov, gtsam.Marginals(g0, est0).marginalCovariance(m0.key)) <= 1e-6


# ----------------------------------------------------------------------------- FactorGraph (T28, T21)
class _KF:
    def __init__(self, t, pose):
        self.time, self.pose, self.dr_pose, self.cov, self.constraints = float(t), pose, pose, None, []
        self.points = np.zeros((0, 2))

    def update(self, new_pose, new_cov=None):
        self.pose = new_pose
        if new_cov is not None:
            self.cov = new_cov


def node_like_run(hb, on, pm, psim, t, C, loops_at=None, truth=None, icp=None):
    """Keyframes as slam.py adds them: start prior, then (icp: the sequential ICP factor, full Pose2 with its
    Cauchy kernel, a list of (measurement, sigmas) per keyframe) position-only increment + heading factor."""
    fg = hb.fg_mod.FactorGraph()
    prior = gtsam.noiseModel.Diagonal.Sigmas(np.array([0.1, 0.1, SPEC['start_heading_sigma']]))
    fg.set_noise_models(prior, prior, prior)
    if on:
        fg.heading_bias = hb.HeadingBiasModel(**SPEC)
    loops_at = loops_at or {}
    for k in range(len(pm)):
        kf = _KF(t[k], gtsam.Pose2(pm[k][0], pm[k][1], psim[k]))
        if k == 0:
            fg.add_prior_factor(kf)
        else:
            kf.pose = fg.keyframes[-1].pose.compose(fg.keyframes[-1].dr_pose.between(kf.dr_pose))
            if icp is not None:   # slam.py: the ICP factor, then the navigation increment fused with it
                fg.add_icp_factor(k, k - 1, icp[k][0], np.diag(icp[k][1] ** 2), robust_c=2.3849)
            noise = gtsam.noiseModel.Diagonal.Precisions(np.array([1 / C[k][0], 1 / C[k][1], 0.0]))
            fg.add_odometry_factor(kf, noise)
            fg.add_heading_factor(kf, SPEC['heading_sigma'], noise)
        fg.update_graph(kf)
        for j in loops_at.get(k, []):
            fg.add_icp_factor(k, j, truth[j].between(truth[k]), np.diag([0.05, 0.05, 0.005]) ** 2, robust=True)
        if k in loops_at:
            fg.update_graph()
            est = fg.isam.calculateEstimate()
            for q in range(len(fg.keyframes)):
                fg.keyframes[q].update(est.atPose2(X(q)))
    return fg


def test_search_cov_theta_conditional(hb):
    """T28: on a navigation-only chain without loops nothing informs Theta (Theta-hat = 0), and every
    keyframe's stored covariance — the loop search's simplex and the published covariance — equals the off
    run's (relative <= 1e-9); after loops it is the Theta-conditional one, of the same size (recorded). The
    node's graph also holds the sequential ICP factors; with the state they enter as translation only, so
    Theta-hat stays 0 there too (test_search_cov_with_icp_rotations, R1 reverted 12-15)."""
    p, psi, t, C = lawnmower(legs=2)
    off = node_like_run(hb, False, p, psi, t, C)
    on = node_like_run(hb, True, p, psi, t, C)
    for a, b in zip(off.keyframes, on.keyframes):
        assert frob(a.cov, b.cov) <= 1e-9
        assert np.sqrt(max(a.cov[0, 0], a.cov[1, 1])) == pytest.approx(np.sqrt(max(b.cov[0, 0], b.cov[1, 1])), rel=1e-9)
    assert np.allclose(on.isam.calculateEstimate().atVector(on.heading_bias.key), 0.0, atol=1e-12)
    assert frob(on.heading_bias.prior_cov, on.heading_bias.P_theta) <= 1e-6
    # with loops: Theta moves, the conditional stays the same order as off's
    truth = [gtsam.Pose2(p[k][0], p[k][1], psi[k]) for k in range(len(p))]
    theta = np.array([4, -4, 0]) * SPEC['deviation_sigma'] / np.sqrt(2)
    pm, psim = navigation(p, psi, t, theta)
    loops = {40: [5], 44: [2]}
    off_l = node_like_run(hb, False, pm, psim, t, C, loops, truth)
    on_l = node_like_run(hb, True, pm, psim, t, C, loops, truth)
    ratio = np.sqrt(on_l.keyframes[-1].cov[0, 0] / off_l.keyframes[-1].cov[0, 0])
    assert 0.3 < ratio < 3.0, ratio
    assert np.sqrt(on_l.heading_bias.P_theta[0, 0]) < SPEC['deviation_sigma']


def _icp(p, psi, sig, turn_scale=1.0, seed=2):
    """Sequential ICP measurements (truth relative pose, its rotation times turn_scale, plus noise sig) and
    their sigmas, per keyframe, for node_like_run."""
    rng = np.random.default_rng(seed)
    out = [None]
    for k in range(1, len(p)):
        z = gtsam.Pose2(p[k - 1][0], p[k - 1][1], psi[k - 1]).between(gtsam.Pose2(p[k][0], p[k][1], psi[k]))
        z = gtsam.Pose2(z.x(), z.y(), turn_scale * z.theta())
        out.append((z.compose(gtsam.Pose2.Expmap(rng.normal(0.0, sig))), sig))
    return out


def _sequential_heading_info(fg):
    """The heading row of each sequential (consecutive-key, robust) factor's information, at its measurement."""
    fs = fg.isam.getFactorsUnsafe()
    rows = []
    for n in range(fs.size()):
        f = fs.at(n)
        if type(f).__name__ != 'BetweenFactorPose2' or not isinstance(f.noiseModel(), gtsam.noiseModel.Robust):
            continue
        k0, k1 = f.keys()
        if abs(gtsam.Symbol(k1).index() - gtsam.Symbol(k0).index()) != 1:
            continue
        v = gtsam.Values()
        v.insert(k0, gtsam.Pose2())
        v.insert(k1, f.measured())
        rows.append(np.asarray(f.linearize(v).information())[3:6, 3:6][2])
    return np.array(rows)


def test_search_cov_with_icp_rotations(hb):
    """T28 with the node's ICP factors, after the decision to revert code review R1 (krit cov-consistency.md
    §4.8, 12-15): no loop, injected deviation (1 deg, the K = 4 size), ICP relative poses with 0.2 deg rotation
    noise. On, the sequential ICP factors enter as translation only (zero heading information; off keeps the
    full Pose2), so nothing but the prior informs Theta before a loop: Theta-hat = 0, its marginal is the prior,
    and every keyframe heading is the navigation's. Recorded: the simplex ratio against off (off's headings
    also take the ICP rotations)."""
    p, psi, t, C = lawnmower(legs=8, steps=24)
    theta = np.array([np.cos(np.radians(30)), np.sin(np.radians(30)), 0.0]) * D2R
    pm, psim = navigation(p, psi, t, theta)
    icp = _icp(p, psi, np.array([0.19, 0.19, 0.2 * D2R]))
    off = node_like_run(hb, False, pm, psim, t, C, icp=icp)
    on = node_like_run(hb, True, pm, psim, t, C, icp=icp)
    m = on.heading_bias
    th = on.isam.calculateEstimate().atVector(m.key)
    assert np.allclose(m.theta_hat, th)
    size = lambda c: np.sqrt(max(c[0, 0], c[1, 1]))  # noqa: E731
    ratio = np.array([size(b.cov) / size(a.cov) for a, b in zip(off.keyframes, on.keyframes)])
    print('T28-ICP Theta-hat', th, 'simplex ratio on/off %.4f-%.4f' % (ratio.min(), ratio.max()))
    h_on, h_off = _sequential_heading_info(on), _sequential_heading_info(off)
    assert len(h_on) == len(h_off) == len(pm) - 1
    assert np.all(h_on == 0.0) and np.all(h_off[:, 2] > 0.0)           # translation only, on only
    assert np.allclose(th, 0.0, atol=1e-12)                             # nothing informs Theta before a loop
    assert frob(m.prior_cov, m.P_theta) <= 1e-6
    assert max(abs(wrap(kf.pose.theta() - psim[k])) for k, kf in enumerate(on.keyframes)) <= 1e-9


def test_icp_rotation_bias_does_not_move_theta(hb):
    """The invariant behind reverting R1 (krit cov-consistency.md §4.8): a navigation without deviation and a
    sequential ICP that measures 88 % of every turn (the lawnmower dumps' sonar match: 88-90 %) with a stated
    rotation sigma of 0.85 deg (theirs in the turns). Without a loop the state on stays at its prior mean and the
    trajectory is the off run's up to small differences (off's headings take the ICP rotations, on's do not:
    measured max 0.012 m; 5 cm allowed). Before the revert (508f72c) Theta-hat followed the ICP's turn error
    (C -0.023 rad, 4.4 prior sigma) and moved the legs that differ from the start heading (on - off up to 3.46 m)."""
    p, psi, t, C = lawnmower(legs=8, steps=24)
    icp = _icp(p, psi, np.array([0.19, 0.19, 0.85 * D2R]), turn_scale=0.88)
    off = node_like_run(hb, False, p, psi, t, C, icp=icp)
    on = node_like_run(hb, True, p, psi, t, C, icp=icp)
    th = on.isam.calculateEstimate().atVector(on.heading_bias.key)
    dxy = np.array([np.hypot(a.pose.x() - b.pose.x(), a.pose.y() - b.pose.y())
                    for a, b in zip(off.keyframes, on.keyframes)])
    print('biased ICP: Theta-hat', th, 'on - off xy max %.4f mean %.4f m' % (dxy.max(), dxy.mean()))
    assert np.all(np.abs(th[:2]) <= 0.01 * SPEC['deviation_sigma'])   # at the prior mean (to 1 % of its sigma)
    assert dxy.max() <= 0.05


def test_conditional_marginal_failure_falls_back_to_isam(hb):
    """S8: on, when the batch solve of the Theta-conditional marginal fails, the keyframe takes ISAM2's own
    marginal (it holds the bias part — the conservative side), P_Theta keeps its last value, and the
    failure is counted and shown on the [HBIAS] line."""
    p, psi, t, C = lawnmower(legs=1, steps=6)
    fg = node_like_run(hb, True, p, psi, t, C)
    m = fg.heading_bias
    P_before = m.P_theta.copy()

    def boom(isam, key):
        raise RuntimeError('indeterminate (test)')
    m.conditional_marginal = boom
    kf = _KF(t[-1] + 1.0, gtsam.Pose2(p[-1][0] + 0.66, p[-1][1], psi[-1]))
    kf.pose = fg.keyframes[-1].pose.compose(fg.keyframes[-1].dr_pose.between(kf.dr_pose))
    noise = gtsam.noiseModel.Diagonal.Precisions(np.array([1 / 4e-6, 1 / 2e-6, 0.0]))
    fg.add_odometry_factor(kf, noise)
    fg.add_heading_factor(kf, SPEC['heading_sigma'], noise)
    fg.update_graph(kf)
    n = len(fg.keyframes) - 1
    assert m.marginal_fallback == 1
    assert np.allclose(kf.cov, fg.isam.marginalCovariance(X(n)))
    assert np.array_equal(m.P_theta, P_before)
    line = m.log_line(n)
    assert line.startswith(f'[HBIAS] key={n} B=') and line.endswith('fallback=1')
    for f in ('C=', 'd=', 'sB=', 'sC=', 'sd='):
        assert f in line


def test_nav_rate_output_uses_corrected_heading(hb):
    """T21: after loops teach Theta, the last keyframe's graph heading is the corrected one and the
    navigation-rate output (keyframe.pose + navigation since it) carries it; the stored covariance is the
    Theta-conditional marginal (today's meaning)."""
    spec = importlib.util.spec_from_file_location('nav_rate_t21', str(ROOT / 'core' / 'nav_rate_output.py'))
    nro = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(nro)
    p, psi, t, C = lawnmower(legs=2)
    truth = [gtsam.Pose2(p[k][0], p[k][1], psi[k]) for k in range(len(p))]
    theta = np.array([4, -4, 0]) * SPEC['deviation_sigma'] / np.sqrt(2)
    pm, psim = navigation(p, psi, t, theta)
    fg = node_like_run(hb, True, pm, psim, t, C, {40: [5], 44: [2], 46: [0]}, truth)
    kf = fg.keyframes[-1]
    err_nav = abs(wrap(psim[-1] - psi[-1]))
    err_graph = abs(wrap(kf.pose.theta() - psi[-1]))
    assert err_graph < 0.5 * err_nav, (err_graph, err_nav)
    nav_now = gtsam.Pose3(gtsam.Rot3.Ypr(psim[-1] + 0.01, 0.0, 0.0), gtsam.Point3(pm[-1][0] + 0.3, pm[-1][1], 1.0))
    out = nro.compose_output_pose(kf.pose, kf.dr_pose, nav_now)
    assert abs(wrap(out.rotation().yaw() - (kf.pose.theta() + 0.01))) < 1e-9
    cond, _ = fg.heading_bias.conditional_marginal(fg.isam, X(len(fg.keyframes) - 1))
    assert frob(cond, kf.cov) <= 1e-9


# ----------------------------------------------------------------------------- T12, T13
def _eval_imports(tree):
    """Import nodes of stonefish_slam.eval (import / from-import / importlib with a literal name)."""
    out = []
    for n in ast.walk(tree):
        names = [a.name for a in n.names] if isinstance(n, ast.Import) else \
            [n.module or ''] + [f"{n.module}.{a.name}" for a in n.names] if isinstance(n, ast.ImportFrom) else \
            [a.value for a in n.args if isinstance(a, ast.Constant) and isinstance(a.value, str)] \
            if isinstance(n, ast.Call) and getattr(n.func, 'attr', getattr(n.func, 'id', '')) in (
                'import_module', '__import__', 'spec_from_file_location') else []
        if any(x.startswith('stonefish_slam.eval') or x == 'eval' or '/eval/' in x for x in names if x):
            out.append(n)
    return out


def test_estimator_does_not_import_eval():
    """T12: no estimation module imports stonefish_slam.eval — the bias injection's values are not priors.
    Every core/ module and node (code review S2), and the replay script outside its --nav-bias branch (the
    evaluation input that puts a bias realisation into a dump's navigation)."""
    rels = sorted(str(f.relative_to(ROOT)) for d in ('core', 'nodes') for f in (ROOT / d).glob('*.py'))
    assert 'core/slam.py' in rels and 'core/loop_closure.py' in rels
    for rel in rels:
        bad = _eval_imports(ast.parse((ROOT / rel).read_text(encoding='utf-8')))
        assert not bad, (rel, [ast.dump(n)[:80] for n in bad])
    script = ROOT.parent / 'scripts' / 'loop_closure_offline.py'
    tree = ast.parse(script.read_text(encoding='utf-8'))
    allowed = set()
    for n in ast.walk(tree):
        if isinstance(n, ast.If) and 'nav_bias' in ast.unparse(n.test):
            allowed |= {id(x) for x in ast.walk(n)}
    bad = [n for n in _eval_imports(tree) if id(n) not in allowed]
    assert not bad, [ast.unparse(n) for n in bad]


def test_heading_bias_config_guards(hb):
    """T13: enabled without its sigmas or with odom_heading_sigma == 0, the node stops at start-up —
    the model refuses, and slam.py builds it from the declared parameters when enabled. A sigma no profile
    gives is NaN and refused; 0 drift or scale is a value (code review S1)."""
    nan = float('nan')
    for bad in (dict(heading_sigma=0.0), dict(deviation_sigma=0.0), dict(drift_sigma=-1.0),
                dict(scale_sigma=-0.1), dict(start_heading_sigma=0.0), dict(deviation_sigma=nan),
                dict(drift_sigma=nan), dict(scale_sigma=nan), dict(heading_sigma=nan)):
        with pytest.raises(ValueError):
            hb.HeadingBiasModel(**{**SPEC, **bad})
    hb.HeadingBiasModel(**{**SPEC, 'drift_sigma': 0.0, 'scale_sigma': 0.0})   # a magnetic heading, no scale term
    tree = ast.parse((ROOT / 'core' / 'slam.py').read_text(encoding='utf-8'))
    declared = {n.args[0].value: n.args[1] for n in ast.walk(tree) if isinstance(n, ast.Call)
                and isinstance(n.func, ast.Attribute) and n.func.attr == 'declare_parameter'
                and n.args and isinstance(n.args[0], ast.Constant)}
    for name in ('heading_bias.enable', 'heading_bias.deviation_sigma', 'heading_bias.drift_sigma',
                 'heading_bias.scale_sigma'):
        assert name in declared, name
    assert declared['heading_bias.enable'].value is False
    for name in ('heading_bias.deviation_sigma', 'heading_bias.drift_sigma', 'heading_bias.scale_sigma'):
        d = declared[name]   # float('nan'): not given by a profile = refused when enabled
        assert isinstance(d, ast.Call) and getattr(d.func, 'id', '') == 'float' and d.args[0].value == 'nan', name
    assert any(isinstance(n, ast.Call) and getattr(n.func, 'id', getattr(n.func, 'attr', '')) == 'HeadingBiasModel'
               for n in ast.walk(tree))
    # the start-up line naming the on run's loop scale (code review C1) exists only inside the enabled branch
    on = [n for n in ast.walk(tree) if isinstance(n, ast.If) and 'heading_bias.enable' in ast.unparse(n.test)]
    assert len(on) == 1 and 'loop.covariance_scale=' in ast.unparse(on[0]) and '[HBIAS] config' in ast.unparse(on[0])
    assert ast.unparse(tree).count('loop.covariance_scale=') == 1
    import yaml
    cfg = yaml.safe_load((ROOT.parent / 'config' / 'slam.yaml').read_text())['/**']['ros__parameters']
    assert cfg['heading_bias']['enable'] is False
