"""Navigation + scan matching in the pose graph: why switching loses and fusing does not.

1. A chain of between-factors is solved by composing the measurements, whatever
   their covariances — so with ssm.fuse_odometry: false (one factor per keyframe
   pair, ICP *or* navigation) the noise models cannot change the trajectory.
2. Two between-factors on the same pair give the information-weighted mean.
3. FactorGraph.add_odometry_factor(insert_value=False) adds a second factor to a
   pair whose initial value the ICP factor already inserted.
4. The Hessian ICP covariance (core/scan_match_covariance.py) matches the
   spread of least-squares solutions over noise draws, in gtsam's Pose2
   right-perturbation tangent (the convention a BetweenFactorPose2 needs).
"""
import numpy as np
import pytest

gtsam = pytest.importorskip("gtsam")

COV_REL = "stonefish_slam/core/scan_match_covariance.py"


@pytest.fixture
def smc(load_module):
    return load_module(COV_REL, "scan_match_covariance_under_test")


def _solve(graph, init):
    return gtsam.LevenbergMarquardtOptimizer(graph, init).optimize()


def _chain(sigmas_by_edge):
    """X0 fixed at origin, X0 -> X1 -> X2 by the given measurements and sigmas."""
    meas = [gtsam.Pose2(1.0, 0.1, 0.05), gtsam.Pose2(0.9, -0.2, -0.1)]
    g = gtsam.NonlinearFactorGraph()
    g.add(gtsam.PriorFactorPose2(0, gtsam.Pose2(), gtsam.noiseModel.Isotropic.Sigma(3, 1e-6)))
    for k, (m, s) in enumerate(zip(meas, sigmas_by_edge)):
        g.add(gtsam.BetweenFactorPose2(k, k + 1, m, gtsam.noiseModel.Diagonal.Sigmas(np.array(s))))
    init = gtsam.Values()
    for k in range(3):
        init.insert(k, gtsam.Pose2(0.5 * k, 0.0, 0.0))
    return _solve(g, init), meas


def test_chain_solution_ignores_covariances():
    a, meas = _chain([[0.2, 0.2, 0.02], [0.2, 0.2, 0.02]])
    b, _ = _chain([[0.01, 5.0, 1e-4], [3.0, 0.05, 0.5]])
    expected = meas[0].compose(meas[1])
    for sol in (a, b):
        assert sol.atPose2(2).equals(expected, 1e-6)


def test_two_factors_on_one_pair_give_information_weighted_mean():
    z_nav, z_icp = gtsam.Pose2(1.0, 0.0, 0.0), gtsam.Pose2(1.0, 0.0, 0.02)
    s_nav, s_icp = 0.001, 0.01                       # heading sigmas, rad
    g = gtsam.NonlinearFactorGraph()
    g.add(gtsam.PriorFactorPose2(0, gtsam.Pose2(), gtsam.noiseModel.Isotropic.Sigma(3, 1e-6)))
    g.add(gtsam.BetweenFactorPose2(0, 1, z_nav, gtsam.noiseModel.Diagonal.Sigmas(np.array([0.1, 0.1, s_nav]))))
    g.add(gtsam.BetweenFactorPose2(0, 1, z_icp, gtsam.noiseModel.Diagonal.Sigmas(np.array([0.1, 0.1, s_icp]))))
    init = gtsam.Values()
    init.insert(0, gtsam.Pose2())
    init.insert(1, gtsam.Pose2(1.0, 0.0, 0.0))
    theta = _solve(g, init).atPose2(1).theta()
    w_nav, w_icp = 1 / s_nav ** 2, 1 / s_icp ** 2
    assert theta == pytest.approx((w_nav * 0.0 + w_icp * 0.02) / (w_nav + w_icp), abs=1e-7)


def test_add_odometry_factor_without_value_insert(load_factor_graph):
    fg_mod = load_factor_graph
    fg = fg_mod.FactorGraph()
    diag = gtsam.noiseModel.Diagonal.Sigmas(np.array([0.1, 0.1, 0.01]))
    fg.set_noise_models(prior_model=diag, odom_model=diag, icp_odom_model=diag)
    kf0 = fg_mod.Keyframe(True, None, gtsam.Pose3())
    fg.add_prior_factor(kf0)
    fg.keyframes.append(kf0)
    kf1 = fg_mod.Keyframe(True, None, gtsam.Pose3(gtsam.Rot3(), gtsam.Point3(1.0, 0.0, 0.0)))
    fg.add_icp_factor(1, 0, gtsam.Pose2(1.0, 0.0, 0.0))
    fg.values.insert(fg_mod.X(1), gtsam.Pose2(1.0, 0.0, 0.0))
    own = gtsam.noiseModel.Diagonal.Sigmas(np.array([0.3, 0.3, 0.03]))
    fg.add_odometry_factor(kf1, own, insert_value=False)       # no duplicate-key error
    assert fg.graph.size() == 3
    assert fg.values.size() == 2
    # the odometry factor carries the model it was given: 0.03 rad off = one sigma
    v = gtsam.Values()
    v.insert(fg_mod.X(0), gtsam.Pose2())
    v.insert(fg_mod.X(1), gtsam.Pose2(1.0, 0.0, 0.03))
    assert fg.graph.at(2).error(v) == pytest.approx(0.5, rel=1e-6)


def test_outlier_params_from_icp_yaml(smc, tmp_path):
    p = tmp_path / "icp.yaml"
    p.write_text("outlierFilters:\n  - MaxDistOutlierFilter:\n      maxDist: 1.5\n"
                 "  - TrimmedDistOutlierFilter:\n      ratio: 0.7\n")
    assert smc.outlier_params_from_icp_yaml(str(p)) == (1.5, 0.7)
    q = tmp_path / "none.yaml"
    q.write_text("matcher:\n  KDTreeMatcher:\n    knn: 1\n")
    assert smc.outlier_params_from_icp_yaml(str(q)) == (float('inf'), 1.0)


def _kabsch(p, q):
    """Least-squares R, t with q ~ R p + t (known correspondences)."""
    mp, mq = p.mean(0), q.mean(0)
    u, _, vt = np.linalg.svd((p - mp).T @ (q - mq))
    d = np.sign(np.linalg.det(vt.T @ u.T))
    r = vt.T @ np.diag([1.0, d]) @ u.T
    return r, mq - r @ mp


def test_hessian_covariance_matches_monte_carlo(smc):
    rng = np.random.default_rng(1)
    src = rng.uniform([2.0, -8.0], [20.0, 8.0], size=(60, 2))      # sonar-like fan ahead
    x, y, th, sigma = 1.2, -0.4, 0.15, 0.03
    c, s = np.cos(th), np.sin(th)
    rot = np.array([[c, -s], [s, c]])
    true = gtsam.Pose2(x, y, th)
    errs, covs = [], []
    for _ in range(3000):
        tgt = src @ rot.T + np.array([x, y]) + rng.normal(scale=sigma, size=src.shape)
        r_hat, t_hat = _kabsch(src, tgt)
        est = gtsam.Pose2(t_hat[0], t_hat[1], np.arctan2(r_hat[1, 0], r_hat[0, 0]))
        errs.append(gtsam.Pose2.Logmap(true.between(est)))
    errs = np.array(errs)
    mc = np.cov(errs.T)
    # one draw at the truth: residual scale = sigma, correspondences exact (points far apart)
    tgt = src @ rot.T + np.array([x, y]) + rng.normal(scale=sigma, size=src.shape)
    r_hat, t_hat = _kabsch(src, tgt)
    h = smc.icp_hessian_covariance(src, tgt, t_hat[0], t_hat[1],
                                   np.arctan2(r_hat[1, 0], r_hat[0, 0]))
    assert h['n'] == 60
    assert h['sigma'] == pytest.approx(sigma, rel=0.25)
    # per-axis standard deviations within 20 % and the same correlation sign
    assert np.sqrt(np.diag(h['cov'])) == pytest.approx(np.sqrt(np.diag(mc)), rel=0.2)
    assert np.sign(h['cov'][1, 2]) == np.sign(mc[1, 2])


def test_hessian_covariance_gates_and_degenerate_input(smc):
    src = np.array([[1.0, 0.0], [2.0, 0.0], [3.0, 1.0], [4.0, -1.0], [5.0, 0.5]])
    far = src + np.array([10.0, 0.0])
    assert smc.icp_hessian_covariance(src, far, 0, 0, 0, max_dist=1.5) is None
    assert smc.icp_hessian_covariance(src[:2], src[:2], 0, 0, 0) is None
    trimmed = smc.icp_hessian_covariance(src, src, 0, 0, 0, trim_ratio=0.6)
    assert trimmed['n'] == 3


def test_point_to_line_sees_sliding_along_a_corridor(smc):
    # Two long walls along x (80 points each, centred on the origin so y and theta
    # decouple) and a short end wall of 5 points: only those 5 constrain x.
    # Point-to-line: var_x ~ s^2/5, var_y ~ s^2/160 (ratio ~32); point-to-point counts
    # all 165 pairs for x as well (var_x ~ s^2/165).
    rng = np.random.default_rng(2)
    xs = np.arange(-10.0, 10.0, 0.25)
    walls = np.vstack([np.column_stack([xs, np.full_like(xs, 2.0)]),
                       np.column_stack([xs, np.full_like(xs, -2.0)]),
                       np.column_stack([np.full(5, 10.0), np.linspace(-1.0, 1.0, 5)])])
    src = walls + rng.normal(scale=0.02, size=walls.shape)
    tgt = walls + rng.normal(scale=0.02, size=walls.shape)
    p2p = smc.icp_hessian_covariance(src, tgt, 0.0, 0.0, 0.0)
    p2l = smc.icp_point_to_line_covariance(src, tgt, 0.0, 0.0, 0.0)
    assert np.sqrt(p2l['cov'][1, 1]) < 0.02
    assert p2l['cov'][0, 0] > 10 * p2p['cov'][0, 0]
    assert p2l['cov'][0, 0] > 10 * p2l['cov'][1, 1]


def test_point_to_line_normals_on_a_circle(smc):
    # Points on a circle: every normal is radial, so a pure rotation about the centre
    # slides along the structure (large theta variance) while translations are pinned.
    a = np.linspace(0, 2 * np.pi, 200, endpoint=False)
    ring = np.column_stack([10 * np.cos(a), 10 * np.sin(a)])
    rng = np.random.default_rng(3)
    src = ring + rng.normal(scale=0.01, size=ring.shape)
    h = smc.icp_point_to_line_covariance(src, ring, 0.0, 0.0, 0.0)
    assert h is None or h['cov'][2, 2] > 1e3 * smc.icp_hessian_covariance(src, ring, 0, 0, 0)['cov'][2, 2]


def test_cauchy_constant_gives_95_percent_efficiency():
    # Asymptotic efficiency of an M-estimator with influence psi at N(0, 1):
    # eff = E[psi']^2 / E[psi^2]. Cauchy: psi(r) = r / (1 + (r/c)^2).
    r = np.linspace(-40.0, 40.0, 400001)
    phi = np.exp(-0.5 * r ** 2) / np.sqrt(2 * np.pi)
    c = 2.3849
    u = (r / c) ** 2
    psi = r / (1 + u)
    dpsi = (1 - u) / (1 + u) ** 2
    eff = np.trapz(dpsi * phi, r) ** 2 / np.trapz(psi ** 2 * phi, r)
    assert eff == pytest.approx(0.95, abs=5e-4)


def test_icp_factor_robust_c_wraps_cauchy(load_factor_graph):
    fg_mod = load_factor_graph
    fg = fg_mod.FactorGraph()
    diag = gtsam.noiseModel.Diagonal.Sigmas(np.array([0.1, 0.1, 0.01]))
    fg.set_noise_models(prior_model=diag, odom_model=diag, icp_odom_model=diag)
    fg.add_icp_factor(1, 0, gtsam.Pose2(), np.diag([0.01, 0.01, 1e-4]), robust_c=2.3849)
    fg.add_icp_factor(1, 0, gtsam.Pose2())                       # fixed model, not robust
    v = gtsam.Values()
    v.insert(fg_mod.X(0), gtsam.Pose2())
    v.insert(fg_mod.X(1), gtsam.Pose2(0.0, 0.0, 0.1))           # 10 sigma off in heading
    assert fg.graph.at(1).error(v) == pytest.approx(0.5 * 10.0 ** 2, rel=1e-6)
    c = 2.3849
    assert fg.graph.at(0).error(v) == pytest.approx(0.5 * c ** 2 * np.log(1 + (10.0 / c) ** 2), rel=1e-4)


def test_random_walk_covariance(smc):
    cov = smc.random_walk_covariance([0.02, 0.02, 0.001], 4.0)
    assert np.allclose(np.diag(cov), [0.02 ** 2 * 4, 0.02 ** 2 * 4, 0.001 ** 2 * 4])
