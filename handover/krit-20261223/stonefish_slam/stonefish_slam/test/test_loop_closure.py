"""Tests for core/loop_closure.py — the probabilistic loop-closure path.

Expected values are mathematical: Monte-Carlo spreads for the covariance algebra,
closed-form footprint bands, a synthetic two-lane pose graph for PCM.
"""
import importlib.util
import math
import re
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

gtsam = pytest.importorskip('gtsam')

MOD_PATH = Path(__file__).resolve().parents[1] / 'core' / 'loop_closure.py'


@pytest.fixture
def lc(load_localization):
    """loop_closure.py loaded next to the siblings load_localization put in place."""
    spec = importlib.util.spec_from_file_location('stonefish_slam.core.loop_closure', str(MOD_PATH))
    mod = importlib.util.module_from_spec(spec)
    sys.modules['stonefish_slam.core.loop_closure'] = mod
    spec.loader.exec_module(mod)
    yield mod
    sys.modules.pop('stonefish_slam.core.loop_closure', None)


def _rand_cov(rng, scale):
    A = rng.normal(size=(3, 3)) * scale
    return A @ A.T + scale ** 2 * 0.1 * np.eye(3)


def _sample(rng, cov, n):
    return rng.multivariate_normal(np.zeros(3), cov, size=n)


def _exp(p, d):
    return p.compose(gtsam.Pose2.Expmap(d))


# ----------------------------------------------------------------------------- algebra
def test_adjoint_matches_gtsam(lc):
    p = gtsam.Pose2(1.3, -0.7, 0.9)
    assert np.allclose(lc.se2_adjoint(p), p.AdjointMap())


def test_between_cov_matches_monte_carlo(lc):
    rng = np.random.default_rng(0)
    a, b = gtsam.Pose2(2.0, 1.0, 0.4), gtsam.Pose2(-3.0, 5.0, -1.2)
    # correlated joint covariance of (a, b): 6x6
    L = rng.normal(size=(6, 6)) * 0.03
    S = L @ L.T + 1e-4 * np.eye(6)
    rel = a.between(b)
    d = rng.multivariate_normal(np.zeros(6), S, size=40000)
    errs = np.array([gtsam.Pose2.Logmap(rel.between(_exp(a, x[:3]).between(_exp(b, x[3:])))) for x in d])
    emp = np.cov(errs.T)
    pred = lc.between_cov(rel, S[:3, :3], S[3:, 3:], S[:3, 3:])
    assert np.allclose(emp, pred, rtol=0.1, atol=2e-5)


def test_between_cov_of_a_pose_with_itself_is_zero(lc):
    rng = np.random.default_rng(1)
    C = _rand_cov(rng, 0.1)
    assert np.allclose(lc.between_cov(gtsam.Pose2(), C, C, C), 0.0)


def test_pcm_error_cov_matches_monte_carlo(lc):
    rng = np.random.default_rng(2)
    za, zb = gtsam.Pose2(1.0, 4.0, 2.9), gtsam.Pose2(0.6, 3.2, 3.0)
    pt, ps = gtsam.Pose2(0.3, -0.9, 0.05), gtsam.Pose2(1.1, 0.2, -0.1)
    # make the cycle consistent so E is the identity at the mean
    zb = pt.compose(za).compose(ps)
    covs = [_rand_cov(rng, 0.02) for _ in range(4)]
    n = 30000
    d = [_sample(rng, c, n) for c in covs]
    errs = np.array([
        lc.pcm_error(_exp(za, d[0][k]), _exp(zb, d[1][k]), _exp(pt, d[2][k]), _exp(ps, d[3][k]))[0]
        for k in range(n)])
    e0, E = lc.pcm_error(za, zb, pt, ps)
    assert np.allclose(e0, 0.0, atol=1e-9)
    pred = lc.pcm_error_cov(E, za, ps, covs[0], covs[1], covs[2], covs[3])
    assert np.allclose(np.cov(errs.T), pred, rtol=0.1, atol=2e-5)


def test_mahalanobis(lc):
    assert lc.mahalanobis2(np.array([2.0, 0, 0]), np.diag([4.0, 1, 1])) == pytest.approx(1.0)


# ----------------------------------------------------------------------------- footprint
def test_footprint_band_is_the_beam_on_a_flat_floor(lc):
    g0, g1 = lc.footprint_band(5.0, np.radians(30), np.radians(20), 0.5, 40.0)
    assert g0 == pytest.approx(5.0 / np.tan(np.radians(40)))
    assert g1 == pytest.approx(5.0 / np.tan(np.radians(20)))
    # no altitude: the whole slant range, no floor model
    assert lc.footprint_band(None, np.radians(30), np.radians(20), 0.5, 40.0) == (0.5, 40.0)


def _overlap(lc, rel, cov):
    band = lc.footprint_band(5.0, np.radians(30), np.radians(20), 0.5, 40.0)
    samples = lc.footprint_samples(band, np.radians(65))
    return lc.expected_overlap(samples, np.array([[rel.x(), rel.y(), rel.theta()]]),
                               cov[None], np.array([band]), np.radians(65))[0]


def test_expected_overlap_same_pose_far_pose_and_facing_pose(lc):
    tiny = np.diag([1e-6, 1e-6, 1e-8])
    assert _overlap(lc, gtsam.Pose2(), tiny) == pytest.approx(1.0, abs=1e-6)
    assert _overlap(lc, gtsam.Pose2(60.0, 0.0, 0.0), tiny) == 0.0
    # opposite heading, footprints centred on the same floor patch
    g0, g1 = 5.0 / np.tan(np.radians(40)), 5.0 / np.tan(np.radians(20))
    assert _overlap(lc, gtsam.Pose2(g0 + g1, 0.0, np.pi), tiny) > 0.3


def test_expected_overlap_grows_with_uncertainty_when_the_mean_misses(lc):
    # i's footprint starts at x = 14 + 5.96 cos 65 = 16.5 m, j's ends at 13.7 m: a miss at
    # the mean that a 5 m position sigma (sigma points at +-8.7 m) reaches
    rel = gtsam.Pose2(14.0, 0.0, 0.0)
    assert _overlap(lc, rel, np.diag([1e-6, 1e-6, 1e-8])) == 0.0
    assert _overlap(lc, rel, np.diag([25.0, 25.0, 0.01])) > 0.0


# ----------------------------------------------------------------------------- module on a graph
def _graph(fg_mod, lc, poses, odom_sigma=(0.05, 0.05, 0.005)):
    """FactorGraph holding a noise-free odometry chain over `poses` (keyframes are stubs)."""
    fg = fg_mod.FactorGraph()
    diag = gtsam.noiseModel.Diagonal.Sigmas(np.array([0.1, 0.1, 0.01]))
    fg.set_noise_models(prior_model=diag, odom_model=diag, icp_odom_model=diag)
    odom = gtsam.noiseModel.Diagonal.Sigmas(np.array(odom_sigma))
    g, v = gtsam.NonlinearFactorGraph(), gtsam.Values()
    X = lc.X
    g.add(gtsam.PriorFactorPose2(X(0), poses[0], gtsam.noiseModel.Diagonal.Sigmas(np.array([1e-3, 1e-3, 1e-4]))))
    for k, p in enumerate(poses):
        v.insert(X(k), p)
        if k:
            g.add(gtsam.BetweenFactorPose2(X(k - 1), X(k), poses[k - 1].between(p), odom))
    fg.isam.update(g, v)
    est = fg.isam.calculateEstimate()
    fg.keyframes = [SimpleNamespace(pose=est.atPose2(X(k)), cov=fg.isam.marginalCovariance(X(k)),
                                    time=float(k), constraints=[]) for k in range(len(poses))]
    return fg


def _lawnmower():
    lane1 = [gtsam.Pose2(2.0 * k, 0.0, 0.0) for k in range(15)]
    turn = [gtsam.Pose2(30.0, 3.0, np.pi)]
    lane2 = [gtsam.Pose2(30.0 - 2.0 * k, 3.0, np.pi) for k in range(1, 15)]
    return lane1 + turn + lane2


def test_pcm_keeps_the_consistent_loops_and_drops_the_outliers(lc, load_localization):
    fg_mod = sys.modules['stonefish_slam.core.factor_graph']
    poses = _lawnmower()
    fg = _graph(fg_mod, lc, poses)
    sonar = dict(horizontal_fov=np.radians(130), vertical_fov=np.radians(20), tilt=np.radians(30),
                 range_min=0.5, range_max=40.0)
    mod = lc.LoopClosure(fg, localization=None, sonar=sonar, min_pcm=3, pcm_window=10, source_frames=1)
    rng = np.random.default_rng(3)
    zc = np.diag([0.05, 0.05, 0.005]) ** 2
    pairs = [(18, 11), (20, 9), (22, 7), (24, 5)]
    for s, t in pairs:  # true loops, small measurement noise
        z = _exp(poses[t].between(poses[s]), rng.multivariate_normal(np.zeros(3), zc))
        mod.queue.append(SimpleNamespace(source_key=s, target_key=t, estimated_transform=z, cov=zc,
                                         inserted=False))
    for s, t, off in [(26, 3, (2.5, 0.0, 0.0)), (27, 2, (0.0, -3.0, 0.3))]:  # aliased, inconsistent
        z = poses[t].between(poses[s]).compose(gtsam.Pose2(*off))
        mod.queue.append(SimpleNamespace(source_key=s, target_key=t, estimated_transform=z, cov=zc,
                                         inserted=False))
    clique, size = mod.run_pcm()
    assert sorted(clique) == [0, 1, 2, 3]
    assert size == 4
    assert mod.counters['marginals_fallback'] == 0


def test_pcm_window_can_hold_min_pcm_independent_loops(lc):
    # Loops of consecutive keyframes share source clouds (window source_frames): the PCM
    # window must span min_pcm disjoint source windows, whatever pcm_window says.
    sonar = dict(horizontal_fov=np.radians(130), vertical_fov=np.radians(20), tilt=np.radians(30),
                 range_min=0.5, range_max=30.0)
    fg = SimpleNamespace(keyframes=[])
    loc = SimpleNamespace(point_resolution=0.5)
    assert lc.LoopClosure(fg, loc, sonar, min_pcm=4, pcm_window=10, source_frames=5).queue.maxlen == 20
    assert lc.LoopClosure(fg, loc, sonar, min_pcm=4, pcm_window=50, source_frames=5).queue.maxlen == 50
    assert lc.LoopClosure(fg, loc, sonar, min_pcm=3, pcm_window=10, source_frames=1).queue.maxlen == 10


def test_pcm_minimum_is_derived_from_the_window_and_the_confidence(lc):
    # smallest k with C(W, k) alpha^k <= alpha, alpha = 1 - confidence
    f = lc.pcm_min_independent
    assert f(20, 0.99) == 3 and f(10, 0.99) == 2 and f(100, 0.99) == 5
    assert f(20, 0.95) == 4 and f(20, 0.999) == 2 and f(1, 0.99) == 1
    for W, c in [(20, 0.99), (35, 0.9), (60, 0.999)]:
        a, k = 1 - c, f(W, c)
        assert math.comb(W, k) * a ** k <= a < math.comb(W, k - 1) * a ** (k - 1)
    sonar = dict(horizontal_fov=np.radians(130), vertical_fov=np.radians(20), tilt=np.radians(30),
                 range_min=0.5, range_max=30.0)
    fg, loc = SimpleNamespace(keyframes=[]), SimpleNamespace(point_resolution=0.5)
    assert lc.LoopClosure(fg, loc, sonar).min_pcm == 3                      # the node's defaults
    assert lc.LoopClosure(fg, loc, sonar, min_pcm=2).min_pcm == 2           # an offline override
    assert lc.LoopClosure(fg, loc, sonar, confidence=0.95).min_pcm == 4


def test_pcm_needs_min_pcm_candidates(lc, load_localization):
    fg_mod = sys.modules['stonefish_slam.core.factor_graph']
    poses = _lawnmower()
    fg = _graph(fg_mod, lc, poses)
    sonar = dict(horizontal_fov=np.radians(130), vertical_fov=np.radians(20), tilt=np.radians(30),
                 range_min=0.5, range_max=40.0)
    mod = lc.LoopClosure(fg, localization=None, sonar=sonar, min_pcm=4, source_frames=1)
    zc = np.diag([0.05, 0.05, 0.005]) ** 2
    for s, t in [(18, 11), (20, 9), (22, 7)]:
        mod.queue.append(SimpleNamespace(source_key=s, target_key=t,
                                         estimated_transform=poses[t].between(poses[s]), cov=zc,
                                         inserted=False))
    assert mod.run_pcm() == ([], 0)


def test_eligibility_needs_the_footprint_to_leave_and_candidates_come_back(lc, load_localization):
    fg_mod = sys.modules['stonefish_slam.core.factor_graph']
    poses = _lawnmower()
    fg = _graph(fg_mod, lc, poses)
    sonar = dict(horizontal_fov=np.radians(130), vertical_fov=np.radians(20), tilt=np.radians(30),
                 range_min=0.5, range_max=40.0)
    mod = lc.LoopClosure(fg, localization=None, sonar=sonar, source_frames=3)
    mod.observe(altitude=5.0)
    # 2 m spacing, footprint 6-14 m ahead: keyframe 0 is left once the vehicle is ~20 m on
    assert 0 in mod.left
    # the last keyframes of lane 2 still see their neighbours: not left
    assert 28 not in mod.left
    # lane 2 at x = 20 (heading -x, y = 3) looks back over the start of lane 1:
    # opposite heading, same floor patch
    j, eov, cov, unseen = mod.select_candidate(20)
    assert eov > 0.0
    assert j <= 14 and poses[j].x() < 20.0
    # the null pool's targets are the eligible keys with no expected overlap at all
    assert j not in unseen and unseen and set(unseen) <= set(mod.left)


def test_no_ground_truth_on_the_run_path():
    src = MOD_PATH.read_text()
    code = re.sub(r'(""".*?"""|#[^\n]*)', '', src, flags=re.S)
    for pat in (r'odometry', r'vehicle_synced', r'create_subscription', r'ground_truth', r'\bgt_', r'\bgt\b'):
        assert not re.search(pat, code), pat


# ----------------------------------------------------------------------------- registration
def _blobs(rng, n=250, lo=(-15, -18), hi=(50, 22), per=25, scale=0.4):
    """Floor scene of rock-like blobs: n centres, `per` returns each (sonar sees extended objects)."""
    c = rng.uniform(lo, hi, size=(n, 2))
    return (np.repeat(c, per, axis=0) + rng.normal(scale=scale, size=(n * per, 2))).astype(np.float64)


def _in_frame(points, pose):
    c, s = np.cos(pose.theta()), np.sin(pose.theta())
    d = points - [pose.x(), pose.y()]
    return np.c_[c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]]


def _mod(lc, rho_voxel=0.5):
    sonar = dict(horizontal_fov=np.radians(130), vertical_fov=np.radians(20), tilt=np.radians(30),
                 range_min=0.5, range_max=40.0)
    return lc.LoopClosure(SimpleNamespace(keyframes=[]), SimpleNamespace(point_resolution=rho_voxel), sonar)


def test_target_cloud_is_reused_only_while_its_poses_are_unchanged(lc):
    mod = _mod(lc)
    rng = np.random.default_rng(0)
    mod.fg.keyframes = [SimpleNamespace(pose=gtsam.Pose2(float(i), 0.0, 0.0), points=rng.uniform(-5, 5, (200, 2)))
                        for i in range(7)]
    c1, t1 = mod._target(3)
    c2, t2 = mod._target(3)
    assert c2 is c1 and t2 is t1
    assert np.array_equal(c1, mod.cloud(3, mod.target_keys(3)))
    mod.fg.keyframes[4].pose = gtsam.Pose2(4.0, 0.1, 0.0)   # a window pose moved
    c3, t3 = mod._target(3)
    assert c3 is not c1 and t3 is not t1
    assert np.array_equal(c3, mod.cloud(3, mod.target_keys(3)))


def test_overlap_and_thinning(lc):
    pts = np.array([[0.0, 0.0], [0.1, 0.1], [3.0, 0.0]])
    assert len(lc.thin(pts, 0.25)) == 2
    f = lc.overlap_fn(pts, pts, 0.25)
    assert f([0.0, 0.0, 0.0]) == pytest.approx(1.0)
    assert f([10.0, 0.0, 0.0]) == 0.0


def test_local_max_from_the_prior_mean_finds_the_true_pose(lc):
    rng = np.random.default_rng(21)
    world = _blobs(rng, n=60, lo=(5, -12), hi=(30, 12))
    truth = gtsam.Pose2(1.2, -0.6, 0.08)  # source keyframe in the target frame
    src = _in_frame(world, truth) + rng.normal(scale=0.05, size=world.shape)
    tgt = world + rng.normal(scale=0.05, size=world.shape)
    mod = _mod(lc)
    f = lc.overlap_fn(lc.thin(src, mod.rho), lc.thin(tgt, mod.rho), mod.rho)
    mu = np.array([truth.x() + 0.9, truth.y() - 0.7, truth.theta() + 0.04])  # prediction 1.1 m off
    x, ov = mod.local_max(f, mu, np.diag([1.0, 1.0, 0.01]))
    assert np.hypot(x[0] - truth.x(), x[1] - truth.y()) < mod.rho
    assert abs(x[2] - truth.theta()) < 0.02
    assert ov > 0.8


def test_peak_cov_is_long_along_a_sliding_floor_and_short_across(lc):
    """Parallel stripes along x, the source inside the target: sliding along them keeps every
    point matched (no curvature, no information), a step across loses them. Along x the
    variance is the prior's chi-square box; across, the curvature puts sigma below rho, and the
    stripes (8-14 m out, 20 m long) pin the rotation well inside the prior."""
    xs = np.arange(0.0, 30.0, 0.05)
    tgt = np.vstack([np.c_[xs, np.full_like(xs, y)] for y in (8.0, 10.0, 12.0, 14.0)])
    src = np.vstack([np.c_[xs[100:500], np.full(400, y)] for y in (8.0, 10.0, 12.0, 14.0)])
    mod = _mod(lc)
    f = lc.overlap_fn(src, tgt, mod.rho)
    prior = np.diag([4.0, 4.0, 0.01])
    cov = mod.peak_cov(f, np.array([0.0, 0.1, 0.0]), src, prior)
    assert np.sqrt(cov[0, 0]) == pytest.approx(mod.box_k * 2.0, rel=0.05)
    assert np.sqrt(cov[1, 1]) < mod.rho
    assert np.sqrt(cov[2, 2]) < 0.5 * np.sqrt(prior[2, 2])


def test_peak_cov_is_the_inverse_curvature_of_the_overlap_in_all_three_axes(lc):
    """Review 12-08 #2: the covariance must come from f, not from rho and the prior. With f a
    Gaussian in the tangent space at z, -log f is quadratic and the Laplace covariance is the
    inverse of its matrix, off-diagonal terms included."""
    A = np.array([[25.0, 5.0, 2.0], [5.0, 16.0, -1.0], [2.0, -1.0, 900.0]])
    z = np.array([1.0, -0.5, 0.3])
    zp = gtsam.Pose2(*z)

    def f(v):
        d = gtsam.Pose2.Logmap(zp.between(gtsam.Pose2(*v)))
        return float(np.exp(-0.5 * d @ A @ d))

    source = np.random.default_rng(4).uniform(-15.0, 15.0, (500, 2))
    cov = _mod(lc).peak_cov(f, z, source, np.diag([1.0, 1.0, 0.01]))
    assert np.allclose(cov, np.linalg.inv(A), rtol=1e-6, atol=1e-12)


# ----------------------------------------------------------------------------- end to end
class _KF:
    """Minimal keyframe: the fields FactorGraph / Localization / LoopClosure read."""

    def __init__(self, Keyframe, t, pose, points):
        self._K = Keyframe
        self.time, self.pose, self.dr_pose, self.points = float(t), pose, pose, points
        self.cov, self.constraints = None, []
        self.transf_points = Keyframe.transform_points(points, pose)

    def update(self, new_pose, new_cov=None):
        self.pose = new_pose
        self.transf_points = self._K.transform_points(self.points, new_pose)
        if new_cov is not None:
            self.cov = new_cov


def _run_lawnmower(lc, load_localization, scan, camera=None, confidence=0.99):
    """Two-lane lawnmower with heading-biased odometry; scan(k, pose, band) -> points (sensor frame)."""
    loc_mod = load_localization
    types_mod = sys.modules['stonefish_slam.core.types']
    fg_mod = sys.modules['stonefish_slam.core.factor_graph']
    h, tilt, vfov, hfov = 5.0, np.radians(30), np.radians(20), np.radians(130)
    band = lc.footprint_band(h, tilt, vfov, 0.5, 40.0)
    truth = _lawnmower()
    fg = fg_mod.FactorGraph()
    odom_sig = np.array([0.1, 0.1, 0.01])
    m = gtsam.noiseModel.Diagonal.Sigmas(odom_sig)
    fg.set_noise_models(prior_model=gtsam.noiseModel.Diagonal.Sigmas(np.array([0.01, 0.01, 0.001])),
                        odom_model=m, icp_odom_model=m)
    loc = loc_mod.Localization(fg)
    loc.icp_odom_sigmas = list(odom_sig)
    sonar = dict(horizontal_fov=hfov, vertical_fov=vfov, tilt=tilt, range_min=0.5, range_max=40.0)
    logs = []
    mod = lc.LoopClosure(fg, loc, sonar, confidence=confidence, min_pcm=2, pcm_window=10, source_frames=3,
                         log=logs.append, camera=camera)
    dr = dr_prev = truth[0]
    for k, p in enumerate(truth):
        if k:  # odometry with a heading bias: the drift a loop must undo
            inc = truth[k - 1].between(p)
            dr = dr.compose(gtsam.Pose2(inc.x(), inc.y(), inc.theta() + 0.004))
        pts = scan(k, p, band, hfov).astype(np.float32)
        if not fg.keyframes:
            kf = _KF(types_mod.Keyframe, k, dr, pts)
            fg.add_prior_factor(kf)
        else:  # as slam.py: last optimised pose composed with the odometry increment
            kf = _KF(types_mod.Keyframe, k, fg.keyframes[-1].pose.compose(dr_prev.between(dr)), pts)
            fg.add_odometry_factor(kf)
        dr_prev = dr
        fg.update_graph(kf)
        mod.on_keyframe(attempt=k >= 18, altitude=h)
    assert mod.counters['error'] == 0, [s for s in logs if 'error' in s][:3]
    return mod, fg, truth, logs


def test_end_to_end_lawnmower_closes_true_loops_only(lc, load_localization):
    """Synthetic rock-like blobs re-observed with dropout: every loop the module inserts must be
    within 1 m / 5 deg of the true relative pose (the replay evaluation's definition of a
    correct loop), and some must go in. Twelve attempts cannot fill a 0.99 null pool (99
    distinct values; the deferral has its own test), so this scene runs at 0.95 — a looser
    level, the harder case for "true loops only"."""
    rng = np.random.default_rng(7)
    world = _blobs(rng)

    def scan(k, p, band, hfov):
        local = _in_frame(world, p)
        keep = lc.in_footprint(local, band, hfov / 2) & (rng.random(len(local)) < 0.7)
        return local[keep] + rng.normal(scale=0.05, size=(keep.sum(), 2))

    mod, fg, truth, logs = _run_lawnmower(lc, load_localization, scan, confidence=0.95)
    assert mod.null_distinct() >= mod.null_min
    assert mod.counters['inserted'] >= 2, (mod.counters, logs[-5:])
    errs = []
    for s_key, cons in enumerate(fg.keyframes):
        for t_key, z in cons.constraints:
            e = truth[t_key].between(truth[s_key]).between(z)
            errs.append((s_key, t_key, round(float(np.hypot(e.x(), e.y())), 3), round(float(np.degrees(e.theta())), 2)))
    # "correct loop" as in the replay evaluation (tracks/loop.md T1, PLAN §2.1 tau): 1 m, 5 deg
    bad = [e for e in errs if e[2] > 1.0 or abs(e[3]) > 5.0]
    assert not bad, f'bad {bad} of {len(errs)} loops; counters {mod.counters}'


def test_end_to_end_independent_speckle_closes_nothing(lc, load_localization):
    """Every keyframe fills its fan with fresh speckle (the v2.7 picture without structure):
    the observed overlap is drawn from the null itself, so nothing may go in."""
    rng = np.random.default_rng(8)

    def scan(k, p, band, hfov):
        n = 1500
        r = np.sqrt(rng.uniform(band[0] ** 2, band[1] ** 2, n))
        b = rng.uniform(-hfov / 2, hfov / 2, n)
        return np.c_[r * np.cos(b), r * np.sin(b)]

    mod, fg, truth, logs = _run_lawnmower(lc, load_localization, scan)
    assert mod.counters['attempted'] > 0 and mod.counters['no_candidate'] < mod.counters['attempted']
    assert mod.counters['inserted'] == 0, (mod.counters, [s for s in logs if 'insert' in s])


def test_dump_records_every_keyframe_and_pose_factor(lc, load_localization, tmp_path):
    """The dump is what scripts/loop_closure_offline.py rebuilds the graph from."""
    import pickle
    fg_mod = sys.modules['stonefish_slam.core.factor_graph']
    poses = _lawnmower()[:6]
    fg = _graph(fg_mod, lc, poses)
    for kf in fg.keyframes:
        kf.points = np.zeros((4, 2), np.float32)
    sonar = dict(horizontal_fov=np.radians(130), vertical_fov=np.radians(20), tilt=np.radians(30),
                 range_min=0.5, range_max=40.0)
    path = tmp_path / 'dump.pkl'
    mod = lc.LoopClosure(fg, localization=None, sonar=sonar, dump_path=str(path))
    mod.dump(altitude=5.0)
    mod.dump(altitude=5.0)  # nothing new: no duplicates
    recs = []
    with open(path, 'rb') as fh:
        while True:
            try:
                recs.append(pickle.load(fh))
            except EOFError:
                break
    kfs = [r for r in recs if r[0] == 'keyframe']
    facs = [r for r in recs if r[0] == 'factor']
    assert [r[1] for r in kfs] == list(range(6))
    assert sorted(r[1] for r in facs) == ['BetweenFactorPose2'] * 5 + ['PriorFactorPose2']
    between = [r for r in facs if r[1] == 'BetweenFactorPose2']
    assert all(np.allclose(r[4], np.diag([0.05, 0.05, 0.005]) ** 2) for r in between)


def test_robust_parts_reads_back_the_base_covariance_and_cauchy_constant(lc):
    """A fused run's sequential factors carry a Cauchy kernel (ssm.icp_robust_c); the python
    wrapper exposes neither the base noise nor the constant, and the dump needs both so the
    offline rebuild is the same graph."""
    C = np.array([[0.04, 0.01, 0.0], [0.01, 0.09, 0.001], [0.0, 0.001, 0.0004]])
    rob = gtsam.noiseModel.Robust.Create(gtsam.noiseModel.mEstimator.Cauchy.Create(2.3849),
                                         gtsam.noiseModel.Gaussian.Covariance(C))
    f = gtsam.BetweenFactorPose2(lc.X(3), lc.X(4), gtsam.Pose2(1.0, 0.5, 0.2), rob)
    cov, c = lc.robust_parts(f)
    assert np.allclose(cov, C, rtol=1e-6, atol=1e-10)
    assert c == pytest.approx(2.3849, rel=1e-6)


def test_dump_survives_a_robust_factor_it_cannot_read_back(lc, load_localization, tmp_path):
    """A robust prior (one key) has no between-factor read-back: the dump keeps it without its
    noise, as older dumps did, instead of raising inside the loop-closure callback."""
    import pickle
    fg_mod = sys.modules['stonefish_slam.core.factor_graph']
    poses = _lawnmower()[:3]
    fg = _graph(fg_mod, lc, poses)
    for kf in fg.keyframes:
        kf.points = np.zeros((4, 2), np.float32)
    rob = gtsam.noiseModel.Robust.Create(gtsam.noiseModel.mEstimator.Cauchy.Create(1.0),
                                         gtsam.noiseModel.Diagonal.Sigmas(np.array([0.1, 0.1, 0.01])))
    g = gtsam.NonlinearFactorGraph()
    g.add(gtsam.PriorFactorPose2(lc.X(2), poses[2], rob))
    fg.isam.update(g, gtsam.Values())
    sonar = dict(horizontal_fov=np.radians(130), vertical_fov=np.radians(20), tilt=np.radians(30),
                 range_min=0.5, range_max=40.0)
    path = tmp_path / 'dump.pkl'
    mod = lc.LoopClosure(fg, localization=None, sonar=sonar, dump_path=str(path))
    mod.dump(altitude=5.0)
    recs = []
    with open(path, 'rb') as fh:
        while True:
            try:
                recs.append(pickle.load(fh))
            except EOFError:
                break
    robust = [r for r in recs if r[0] == 'factor' and r[5] is True]
    assert len(robust) == 1 and robust[0][1] == 'PriorFactorPose2' and robust[0][4] is None


def test_dump_keeps_precisions_of_a_factor_with_a_free_direction(lc, load_localization, tmp_path):
    """odom_heading_sigma puts a heading-only prior and position-only increments in the graph:
    their covariance() is NaN, so the dump keeps the precisions (1-D) instead."""
    import pickle
    fg_mod = sys.modules['stonefish_slam.core.factor_graph']
    poses = _lawnmower()[:3]
    fg = _graph(fg_mod, lc, poses)
    for kf in fg.keyframes:
        kf.points = np.zeros((4, 2), np.float32)
    prec = np.array([0.0, 0.0, 1.0 / 4.36e-3 ** 2])
    g = gtsam.NonlinearFactorGraph()
    g.add(gtsam.PriorFactorPose2(lc.X(2), poses[2], gtsam.noiseModel.Diagonal.Precisions(prec)))
    fg.isam.update(g, gtsam.Values())
    sonar = dict(horizontal_fov=np.radians(130), vertical_fov=np.radians(20), tilt=np.radians(30),
                 range_min=0.5, range_max=40.0)
    path = tmp_path / 'dump.pkl'
    lc.LoopClosure(fg, localization=None, sonar=sonar, dump_path=str(path)).dump(altitude=5.0)
    recs = []
    with open(path, 'rb') as fh:
        while True:
            try:
                recs.append(pickle.load(fh))
            except EOFError:
                break
    priors = [r for r in recs if r[0] == 'factor' and r[1] == 'PriorFactorPose2']
    free = [r for r in priors if np.ndim(r[4]) == 1]
    assert len(free) == 1 and np.allclose(free[0][4], prec)
    assert all(np.all(np.isfinite(r[4])) for r in recs if r[0] == 'factor' and r[4] is not None)


class _FakeCamera:
    """The camera source's interface (core/camera_place_recognition.py) over the true poses.

    Retrieval = the nearest true keyframes; a measurement right within 3 cm / 0.1 deg, except every
    fifth 2.5 m off with the same small covariance and every seventh right but with an inlier count
    inside the null (30 against a null of 40s). The pool is ready at null_min draws and its level is
    the one that minimum supports, 1 / (null_min + 1), as CameraPlaceRecognition's."""

    def __init__(self, truth, rng, null_min=20, top_k=2, sector=(4.0, 16.0, -0.6, 0.6)):
        self.truth, self.rng, self.sec = truth, rng, sector
        self.null, self.null_min, self.top_k = [], null_min, top_k
        self.calls, self.null_asked = [], []
        self.cov = np.diag([0.05, 0.05, 0.005]) ** 2

    def sector(self, k):
        return self.sec

    def retrieve(self, i, eligible):
        p = self.truth[i]
        d = [np.hypot(self.truth[j].x() - p.x(), self.truth[j].y() - p.y()) for j in eligible]
        return [eligible[k] for k in np.argsort(d, kind='stable')[:self.top_k]]

    def measure(self, i, j):
        self.calls.append((i, j))
        z = self.truth[j].between(self.truth[i])
        if len(self.calls) % 5 == 0:
            return z.compose(gtsam.Pose2(2.5, 0.0, 0.05)), self.cov, 200
        n = 30 if len(self.calls) % 7 == 0 else 200
        return z.compose(gtsam.Pose2(*self.rng.normal(scale=[0.03, 0.03, 0.002]))), self.cov, n

    def add_null(self, i, keys):
        self.null_asked.append((i, list(keys)))
        self.null.extend([40] * len(keys))
        return len(keys)

    def ready(self):
        return len(self.null) >= self.null_min

    def p_value(self, n):
        return (1.0 + sum(v >= n for v in self.null)) / (len(self.null) + 1.0)

    def critical(self):
        return 41

    def significant(self, n):
        # alpha = 1 / (null_min + 1): the smallest p a pool at its minimum can give, as in the module
        return self.ready() and self.p_value(n) <= 1.0 / (self.null_min + 1)


_SHORT_FOOTPRINT = (4.0, 5.5, -0.6, 0.6)   # camera footprint shorter than the keyframe spacing (2 m)


def _speckle(rng):
    def scan(k, p, band, hfov):
        n = 1500
        r = np.sqrt(rng.uniform(band[0] ** 2, band[1] ** 2, n))
        b = rng.uniform(-hfov / 2, hfov / 2, n)
        return np.c_[r * np.cos(b), r * np.sin(b)]
    return scan


def _loop_errors(fg, truth):
    errs = []
    for s_key, cons in enumerate(fg.keyframes):
        for t_key, z in cons.constraints:
            e = truth[t_key].between(truth[s_key]).between(z)
            errs.append((s_key, t_key, round(float(np.hypot(e.x(), e.y())), 3), round(float(np.degrees(e.theta())), 2)))
    return errs


def test_camera_loops_alone_close_nothing(lc, load_localization):
    """(c) 2026-12-19, krit tracks/sonar-main-code.md 4 — the camera is auxiliary. Speckle sonar (closes
    nothing) plus a camera whose registrations are right within 3 cm: its candidates come from its own
    retrieval among keyframes whose camera footprint the vehicle has left, its null draws from those it
    cannot be seeing, a count inside the null is dropped, and right ones are verified — more than PCM's
    minimum of them. Before, they formed a clique of their own and went in (this test asserted
    cam_inserted >= 2). Camera loops do not count toward the minimum now, so none goes in."""
    rng = np.random.default_rng(9)
    cam = _FakeCamera(_lawnmower(), rng, null_min=6, sector=_SHORT_FOOTPRINT)
    mod, fg, truth, logs = _run_lawnmower(lc, load_localization, _speckle(rng), camera=cam)
    assert cam.calls and mod.counters['cam_no_structure'] > 0
    assert mod.counters['cam_verified'] > mod.min_pcm, mod.counters
    assert mod.counters['cam_inserted'] == 0 and mod.counters['inserted'] == 0, (mod.counters, logs[-5:])
    assert not _loop_errors(fg, truth)
    assert all(j < i and j in mod.cam_left for i, j in cam.calls)
    assert all(j < i and j in mod.cam_left for i, unseen in cam.null_asked for j in unseen)
    assert sum('[LOOPCAM]' in s and 'stage=time' in s for s in logs) == mod.counters['attempted']


def test_camera_loops_go_in_with_the_sonar_loops_that_carry_them(lc, load_localization):
    """The same camera over the blob scene, where the sonar closes its own loops: camera loops that agree
    with the sonar clique go in with it, and every loop in the graph is right (1 m / 5 deg)."""
    rng = np.random.default_rng(7)
    world = _blobs(rng)
    cam = _FakeCamera(_lawnmower(), np.random.default_rng(9), null_min=6, sector=_SHORT_FOOTPRINT)
    mod, fg, truth, logs = _run_lawnmower(lc, load_localization, _blob_scan(lc, rng, world), camera=cam,
                                          confidence=0.95)
    sonar_in = mod.counters['inserted'] - mod.counters['cam_inserted']
    assert sonar_in >= mod.min_pcm and mod.counters['cam_inserted'] >= 1, (mod.counters, logs[-5:])
    bad = [e for e in _loop_errors(fg, truth) if e[2] > 1.0 or abs(e[3]) > 5.0]
    assert not bad, f'bad {bad}; counters {mod.counters}'


def test_a_wide_camera_registration_goes_on_to_the_probabilistic_gates(lc, load_localization):
    """2026-12-19 (krit tracks/sonar-main-code.md 3): the evaluation's 1 m correct-loop bound was a run gate
    (loop.camera.tolerance, P(|e_xy| > 1 m) <= 1 - confidence under the registration's own covariance). Here a
    camera with an honest but wide covariance (1.2 m; every fifth measurement 2.5 m off): with the bound every
    registration stopped at stage=imprecise (cam_verified 0, cam_inserted 0 — the test this one replaces). Without
    it they are judged by the camera null, the chi-square gate against the prediction and PCM only: they are
    verified and reach PCM. A 5 cm camera is unchanged."""
    rng = np.random.default_rng(9)
    cam = _FakeCamera(_lawnmower(), rng, null_min=6, sector=_SHORT_FOOTPRINT)
    cam.cov = np.diag([1.2, 1.2, 0.02]) ** 2
    mod, fg, truth, logs = _run_lawnmower(lc, load_localization, _speckle(rng), camera=cam)
    assert 'cam_imprecise' not in mod.counters and not any('stage=imprecise' in s for s in logs)
    assert cam.calls and mod.counters['cam_verified'] > 0, mod.counters
    assert mod.counters['cam_inserted'] == 0, mod.counters     # without sonar support none goes in (4)
    rng = np.random.default_rng(9)
    cam = _FakeCamera(_lawnmower(), rng, null_min=6, sector=_SHORT_FOOTPRINT)
    mod, fg, truth, logs = _run_lawnmower(lc, load_localization, _speckle(rng), camera=cam)
    assert mod.counters['cam_verified'] > 0, mod.counters


def test_camera_candidates_wait_for_the_camera_null(lc, load_localization):
    """Before the camera's pool holds its minimum a verified camera candidate waits untested (out of
    PCM); a pool that never fills lets none in, one that fills later tests the waiting ones then."""
    rng = np.random.default_rng(10)
    cam = _FakeCamera(_lawnmower(), rng, null_min=10 ** 9)
    mod, fg, _, logs = _run_lawnmower(lc, load_localization, _speckle(rng), camera=cam)
    assert mod.counters['cam_null_warmup'] > 0 and mod.counters['cam_inserted'] == 0
    assert any('[LOOPCAM]' in s and 'stage=deferred' in s for s in logs)
    # filled after 3 attempts; over the blob scene, where the sonar carries cliques (camera loops go in only
    # with them, 2026-12-19), the waiting camera candidates are tested and can go in
    rng = np.random.default_rng(7)
    world = _blobs(rng)
    cam = _FakeCamera(_lawnmower(), np.random.default_rng(10), null_min=6, sector=_SHORT_FOOTPRINT)
    mod, fg, truth, logs = _run_lawnmower(lc, load_localization, _blob_scan(lc, rng, world), camera=cam,
                                          confidence=0.95)
    assert mod.counters['cam_null_warmup'] > 0 and mod.counters['cam_inserted'] >= 1, mod.counters
    bad = [e for e in _loop_errors(fg, truth) if e[2] > 1.0 or abs(e[3]) > 5.0]
    assert not bad, bad


def test_pcm_does_not_count_one_registration_several_times(lc, load_localization):
    """Sources 20-23 onto targets 9-10 share most of their aggregated points: the same wrong
    registration (1.5 m, 5 deg off) four times is pairwise consistent but one measurement."""
    fg_mod = sys.modules['stonefish_slam.core.factor_graph']
    poses = _lawnmower()
    fg = _graph(fg_mod, lc, poses)
    sonar = dict(horizontal_fov=np.radians(130), vertical_fov=np.radians(20), tilt=np.radians(30),
                 range_min=0.5, range_max=40.0)
    mod = lc.LoopClosure(fg, localization=None, sonar=sonar, min_pcm=3, pcm_window=10, source_frames=5)
    zc = np.diag([0.05, 0.05, 0.005]) ** 2
    bias = gtsam.Pose2(1.5, 0.0, np.radians(5))
    for s, t in [(20, 9), (21, 9), (22, 10), (23, 10)]:
        mod.queue.append(SimpleNamespace(source_key=s, target_key=t, cov=zc, inserted=False,
                                         estimated_transform=poses[t].between(poses[s]).compose(bias)))
    assert mod.independent_count(list(mod.queue)) == 1
    clique, n = mod.run_pcm()
    assert clique == [] and n == 1
    # loops from disjoint windows (sources and targets 5 apart) are separate measurements
    mod.queue.clear()
    for s, t in [(16, 14), (21, 9), (26, 4)]:
        mod.queue.append(SimpleNamespace(source_key=s, target_key=t, cov=zc, inserted=False,
                                         estimated_transform=poses[t].between(poses[s])))
    assert mod.independent_count(list(mod.queue)) == 3
    assert sorted(mod.run_pcm()[0]) == [0, 1, 2]


def test_sector_footprint_matches_the_symmetric_one(lc):
    band, half = (6.0, 14.0), np.radians(65)
    assert np.allclose(lc.sector_samples((band[0], band[1], -half, half)), lc.footprint_samples(band, half))
    pts = np.array([[10.0, 0.0], [10.0, 20.0], [3.0, 0.0]])
    assert (lc.in_sector(pts, (band[0], band[1], -half, half)) == lc.in_footprint(pts, band, half)).all()


# ----------------------------------------------------------------------------- review 12-08
def test_null_pool_draws_each_place_once_and_tests_only_on_distinct_values(lc):
    """Review 12-08 #1: the local search is deterministic, so a place drawn twice is the same
    value twice. Three places give three null values, not 99 copies; a pool of copies stays in
    the warm-up however long it is."""
    mod = _mod(lc)
    rng = np.random.default_rng(0)
    world = _blobs(rng, n=40, lo=(0, -10), hi=(25, 10))
    poses = [gtsam.Pose2(3.0 * i, 0.0, 0.0) for i in range(8)]
    mod.fg.keyframes = [SimpleNamespace(pose=p, points=_in_frame(world, p)) for p in poses]
    source = lc.thin(mod.fg.keyframes[7].points, mod.rho)
    mod.add_null(source, np.zeros(3), np.diag([1.0, 1.0, 0.01]), [0, 1, 2], seed=1)
    assert len(mod.null) == 3
    assert not mod.significant(1.0)
    mod.null.clear()
    mod.null.extend([0.1] * 200)               # 200 draws, one value
    assert mod.null_distinct() == 1 and not mod.significant(0.9)
    mod.null.extend(np.linspace(0.0, 0.2, mod.null_min))
    assert mod.null_distinct() >= mod.null_min and mod.significant(0.9)


def test_independence_counts_a_source_window_that_is_another_loops_target(lc):
    """Review 12-08 #6: a third pass closing onto the second. A (sources 16-20 onto 3-7) and
    B (sources 36-40 onto 16-20) share keyframes 16-20: one as source, one as target."""
    mod = _mod(lc)          # source_frames 5: source window i-4..i, target window j-2..j+2
    a = SimpleNamespace(source_key=20, target_key=5)
    b = SimpleNamespace(source_key=40, target_key=18)
    assert mod.independent_count([a, b]) == 1
    c = SimpleNamespace(source_key=40, target_key=23)   # target 21-25: no keyframe shared with A
    assert mod.independent_count([a, c]) == 2
    cam = SimpleNamespace(source_key=40, target_key=18, source='camera')   # 2026-12-19: a camera loop never counts
    assert mod.independent_count([a, cam]) == 1


def test_a_dump_failure_does_not_switch_loop_closure_off(lc, load_localization, tmp_path):
    """Review 12-08 #7a: a dump path whose folder is missing used to end every keyframe in
    'error' before the attempt, and the keys were marked dumped before the write."""
    import pickle
    fg_mod = sys.modules['stonefish_slam.core.factor_graph']
    poses = _lawnmower()[:6]
    fg = _graph(fg_mod, lc, poses)
    for kf in fg.keyframes:
        kf.points = np.zeros((4, 2), np.float32)
    sonar = dict(horizontal_fov=np.radians(130), vertical_fov=np.radians(20), tilt=np.radians(30),
                 range_min=0.5, range_max=40.0)
    path = tmp_path / 'missing' / 'dump.pkl'
    mod = lc.LoopClosure(fg, localization=None, sonar=sonar, dump_path=str(path))
    mod.on_keyframe(attempt=True, altitude=5.0)
    assert mod.counters['dump_error'] == 1 and mod.counters['error'] == 0
    assert mod.counters['attempted'] == 1
    assert mod.dumped_keys == 0
    path.parent.mkdir()
    mod.dump(altitude=5.0)              # the next write carries what the failed one held
    with open(path, 'rb') as fh:
        recs = []
        while True:
            try:
                recs.append(pickle.load(fh))
            except EOFError:
                break
    assert [r[1] for r in recs if r[0] == 'keyframe'] == list(range(6))


def test_an_unexpected_error_is_counted_not_raised(lc):
    """Review 12-08 #7b: a KeyError (as a camera callback can raise) must not leave on_keyframe
    and take the SLAM callback down."""
    mod = _mod(lc)

    def boom(altitude):
        raise KeyError('camera frame')

    mod.observe = boom
    assert mod.on_keyframe(attempt=True, altitude=5.0) is False
    assert mod.counters['error'] == 1


def test_a_failed_isam2_update_inserts_nothing(lc, load_localization):
    """Review 12-08 #8: FactorGraph drops the pending factors when the ISAM2 update fails. The
    loops of that clique are then not in the graph: not counted, not marked, kept for the next
    try — which, with the update working, puts them in."""
    fg_mod = sys.modules['stonefish_slam.core.factor_graph']
    poses = _lawnmower()
    fg = _graph(fg_mod, lc, poses)
    for kf in fg.keyframes:
        kf.update = lambda p, cov=None, kf=kf: setattr(kf, 'pose', p)
    sonar = dict(horizontal_fov=np.radians(130), vertical_fov=np.radians(20), tilt=np.radians(30),
                 range_min=0.5, range_max=40.0)
    mod = lc.LoopClosure(fg, localization=None, sonar=sonar, min_pcm=3, pcm_window=10, source_frames=1)
    zc = np.diag([0.05, 0.05, 0.005]) ** 2
    for s, t in [(18, 11), (20, 9), (22, 7), (24, 5)]:
        mod.queue.append(SimpleNamespace(source_key=s, target_key=t, cov=zc, inserted=False, ov=None,
                                         source='sonar', src_t=float(s), tgt_t=float(t),
                                         estimated_transform=poses[t].between(poses[s])))
    real = fg.isam

    class _Failing:
        def update(self, *a):
            raise RuntimeError('Indeterminant linear system detected')

        def __getattr__(self, name):
            return getattr(real, name)

    fg.isam = _Failing()
    assert fg.update_graph() is False
    assert mod._pcm_and_insert() is False
    assert mod.counters['insert_failed'] == 4 and mod.counters['inserted'] == 0
    assert not any(r.inserted for r in mod.queue) and fg.pcm_inserted_count == 0
    assert all(not kf.constraints for kf in fg.keyframes) and fg.graph.size() == 0
    fg.isam = real
    assert mod._pcm_and_insert() is True
    assert mod.counters['inserted'] == 4 and all(r.inserted for r in mod.queue)
    assert sorted((s, t) for s, kf in enumerate(fg.keyframes) for t, _ in kf.constraints) == \
        [(18, 11), (20, 9), (22, 7), (24, 5)]


def test_fit_cov_scale_recovers_the_scale_and_says_when_it_cannot(lc):
    """Innovations drawn from Sigma_pred + s0 H^-1 give back s0 (median NIS = median chi2_3);
    when the prediction's covariance swamps the measurement's — a long loop — the scale is not
    identified and the fit says so by returning its lower bound."""
    rng = np.random.default_rng(11)
    s0, box_k = 0.15, np.sqrt(11.345)
    recs = []
    for _ in range(1000):
        L = rng.normal(size=(3, 3)) * [[3.0], [3.0], [60.0]]
        H = L @ L.T + np.diag([1.0, 1.0, 400.0])          # information at scale 1
        prior = np.diag([4.0, 4.0, 0.04])                 # box far wider than s0 H^-1
        pred = np.diag([0.02, 0.02, 0.002]) ** 2          # short baseline: small
        nu = rng.multivariate_normal(np.zeros(3), pred + s0 * np.linalg.inv(H))
        recs.append((nu, H, prior, pred))
    s, med, pred_only = lc.fit_cov_scale(recs, box_k)
    assert s == pytest.approx(s0, rel=0.15)
    assert med == pytest.approx(lc.chi2.ppf(0.5, 3), rel=1e-3) and pred_only > 10 * med
    swamped = [(nu, H, prior, 100.0 * np.diag([1.0, 1.0, 0.01])) for nu, H, prior, _ in recs]
    assert lc.fit_cov_scale(swamped, box_k)[0] == 1e-6


def test_measurement_cov_is_the_scaled_inverse_information_capped_at_the_box(lc):
    H = np.diag([100.0, 1e-6, 2500.0])                     # y: no curvature (a sliding floor)
    prior = np.diag([1.0, 1.0, 0.01])
    mod = _mod(lc)
    cov = lc.measurement_cov(H, prior, 0.2, mod.box_k)
    assert np.allclose(np.diag(cov), [0.2 / 100.0, mod.box_k ** 2 * 1.0, 0.2 / 2500.0])
    two = lc.LoopClosure(SimpleNamespace(keyframes=[]), SimpleNamespace(point_resolution=0.5),
                         dict(horizontal_fov=np.radians(130), vertical_fov=np.radians(20), tilt=np.radians(30),
                              range_min=0.5, range_max=40.0), cov_scale=0.2)
    z = np.array([1.0, -0.5, 0.3])
    zp = gtsam.Pose2(*z)
    A = np.diag([25.0, 16.0, 900.0])

    def f(v):
        d = gtsam.Pose2.Logmap(zp.between(gtsam.Pose2(*v)))
        return float(np.exp(-0.5 * d @ A @ d))

    source = np.random.default_rng(4).uniform(-15.0, 15.0, (500, 2))
    assert np.allclose(two.peak_cov(f, z, source, prior), 0.2 * np.linalg.inv(A), rtol=1e-6)


def test_short_baseline_pairs_the_nearest_keyframe_sharing_no_data(lc):
    """source_frames 5: source window i-4..i, target window j-2..j+2, so j = i - 7; the pair is
    registered like a loop and lands on the true relative pose."""
    mod = _mod(lc)
    rng = np.random.default_rng(5)
    world = _blobs(rng, n=120, lo=(0, -12), hi=(60, 12))
    truth = [gtsam.Pose2(2.0 * k, 0.0, 0.0) for k in range(12)]
    drift = gtsam.Pose2(0.4, -0.3, 0.01)    # the graph has drifted between keyframes 5 and 6
    est = [p if k <= 5 else drift.compose(p) for k, p in enumerate(truth)]
    mod.fg.keyframes = [SimpleNamespace(pose=e, cov=np.diag([0.2, 0.2, 0.004]) ** 2,
                                        points=_in_frame(world, p) + rng.normal(scale=0.03, size=world.shape))
                        for e, p in zip(est, truth)]
    assert mod.short_baseline(6) is None
    true_rel = truth[3].between(truth[10])
    for rng_ in (None, np.random.default_rng(10)):     # from the prediction, from a loop-like start
        j, z, ov, H, cov, start = mod.short_baseline(10, rng=rng_)
        assert j == 3
        assert np.hypot(z[0] - true_rel.x(), z[1] - true_rel.y()) < mod.rho and abs(z[2] - true_rel.theta()) < 0.02
        assert ov > 0.5 and np.all(np.linalg.eigvalsh(H) > 0)
    assert np.hypot(*(start[:2] - np.array([est[3].between(est[10]).x(), est[3].between(est[10]).y()]))) > 0.0


def test_warm_up_candidates_wait_and_are_tested_against_the_ready_pool(lc, load_localization):
    """Review 12-08 #1, lead 07:0x: a sonar candidate met before the pool holds null_min distinct
    values is not dropped (B-r1 lost 7 of its 18 loops that way). It waits untested and out of
    PCM; once the pool is ready every waiting candidate is tested against it — the weak one
    goes, the rest pass PCM and go in."""
    fg_mod = sys.modules['stonefish_slam.core.factor_graph']
    poses = _lawnmower()
    fg = _graph(fg_mod, lc, poses)
    for kf in fg.keyframes:
        kf.update = lambda p, cov=None, kf=kf: setattr(kf, 'pose', p)
    sonar = dict(horizontal_fov=np.radians(130), vertical_fov=np.radians(20), tilt=np.radians(30),
                 range_min=0.5, range_max=40.0)
    mod = lc.LoopClosure(fg, localization=None, sonar=sonar, min_pcm=3, pcm_window=10, source_frames=1)
    zc = np.diag([0.05, 0.05, 0.005]) ** 2
    for s_, t, ov in [(18, 11, 0.9), (20, 9, 0.9), (22, 7, 0.9), (24, 5, 0.15)]:
        mod.queue.append(SimpleNamespace(source_key=s_, target_key=t, cov=zc, inserted=False, ov=ov,
                                         source='sonar', src_t=float(s_), tgt_t=float(t),
                                         estimated_transform=poses[t].between(poses[s_])))
    mod.null.extend([0.1] * 200)               # many draws, one value: still the warm-up
    assert mod.run_pcm() == ([], 0)
    assert mod._pcm_and_insert() is False
    assert len(mod.queue) == 4 and mod.counters['retest_drop'] == 0 and mod.counters['inserted'] == 0
    mod.null.extend(np.linspace(0.0, 0.2, mod.null_min))
    assert mod._pcm_and_insert() is True
    assert mod.counters['retest_drop'] == 1 and mod.counters['inserted'] == 3
    assert sorted(r.source_key for r in mod.queue if r.inserted) == [18, 20, 22]


def test_a_failed_insertion_leaves_no_pending_loop_factor_behind(lc):
    """An exception between two add_icp_factor calls: the first factor must not wait for the next update."""
    fg_mod = sys.modules['stonefish_slam.core.factor_graph']
    poses = _lawnmower()
    fg = _graph(fg_mod, lc, poses)
    for kf in fg.keyframes:
        kf.update = lambda *a, **k: None
    sonar = dict(horizontal_fov=np.radians(130), vertical_fov=np.radians(20), tilt=np.radians(30),
                 range_min=0.5, range_max=40.0)
    mod = lc.LoopClosure(fg, localization=None, sonar=sonar, min_pcm=2, pcm_window=10, source_frames=1)
    zc = np.diag([0.05, 0.05, 0.005]) ** 2
    for s, t in [(18, 11), (20, 9)]:
        mod.queue.append(SimpleNamespace(source_key=s, target_key=t, estimated_transform=poses[t].between(poses[s]),
                                         cov=zc, inserted=False, ov=None, source='sonar', src_t=0.0, tgt_t=0.0))
    mod.run_pcm = lambda: ([0, 1], 2)
    add, calls = fg.add_icp_factor, []

    def flaky(*args, **kwargs):
        calls.append(args)
        if len(calls) == 2:
            raise RuntimeError('injected')
        return add(*args, **kwargs)

    fg.add_icp_factor = flaky
    pending = fg.graph.size()
    with pytest.raises(RuntimeError):
        mod._pcm_and_insert()
    assert fg.graph.size() == pending and not any(r.inserted for r in mod.queue)
    fg.add_icp_factor = add
    assert mod._pcm_and_insert() is True
    assert fg.graph.size() == 0 and all(r.inserted for r in mod.queue)   # update_graph pushed exactly two, once


# ---------------------------------------------------------------- review 12-08 (camera loop)
def _blob_scan(lc, rng, world):
    def scan(k, p, band, hfov):
        local = _in_frame(world, p)
        keep = lc.in_footprint(local, band, hfov / 2) & (rng.random(len(local)) < 0.7)
        return local[keep] + rng.normal(scale=0.05, size=(keep.sum(), 2))
    return scan


def test_waiting_camera_candidates_cannot_push_sonar_ones_out_of_pcm(lc, load_localization):
    """Review #1: the blob lawnmower closes its sonar loops whether or not a camera whose null never
    fills keeps parking up to five gated candidates per keyframe — they wait in a window of their own."""
    inserted = {}
    for label, cam in (('none', None),
                       ('camera, null never ready', _FakeCamera(_lawnmower(), np.random.default_rng(99),
                                                                null_min=10 ** 9, top_k=5))):
        rng = np.random.default_rng(7)
        mod, fg, truth, logs = _run_lawnmower(lc, load_localization, _blob_scan(lc, rng, _blobs(rng)),
                                              camera=cam, confidence=0.95)
        inserted[label] = mod.counters['inserted'] - mod.counters['cam_inserted']
        if cam is not None:
            assert mod.counters['cam_null_warmup'] > mod.queue.maxlen and mod.counters['cam_inserted'] == 0
    assert inserted['none'] > 0 and inserted['camera, null never ready'] == inserted['none'], inserted


def test_camera_loops_do_not_count_toward_the_pcm_minimum(lc):
    """2026-12-19 (krit tracks/sonar-main-code.md 4; replaces review #2's test of camera loops sharing floor):
    PCM's support is counted over sonar loops only — camera loops, near or far apart, count 0, and next to a
    sonar loop they add nothing. The minimum comes from the sonar window alone, camera or not."""
    from types import SimpleNamespace as NS
    mod = _mod(lc)
    cam = [NS(source_key=40 + d, target_key=10 + d, source='camera') for d in range(3)]
    far = [NS(source_key=40, target_key=10, source='camera'), NS(source_key=75, target_key=55, source='camera')]
    assert mod.independent_count(cam) == 0 and mod.independent_count(far) == 0
    son = NS(source_key=41, target_key=11, source='sonar')
    assert mod.independent_count(cam + far + [son]) == 1
    before = mod.min_pcm
    mod.attach_camera(object())
    assert mod.min_pcm == before == lc.pcm_min_independent(mod.pcm_window, mod.confidence)


def test_camera_null_and_candidates_are_disjoint_and_retrieved_alike(lc, load_localization):
    """Review #7: keyframes with zero expected camera overlap are null-only, the rest candidate-only,
    and each set goes through the camera's retrieval (top_k of it)."""
    rng = np.random.default_rng(9)
    cam = _FakeCamera(_lawnmower(), rng, top_k=2)
    asked = []
    real_retrieve = cam.retrieve

    def retrieve(i, keys):
        asked.append((i, list(keys)))
        return real_retrieve(i, keys)
    cam.retrieve = retrieve
    mod, fg, _, logs = _run_lawnmower(lc, load_localization, _speckle(rng), camera=cam)
    assert cam.null_asked and cam.calls
    for i, keys in cam.null_asked:
        assert len(keys) <= cam.top_k
    measured = {}
    for i, j in cam.calls:
        measured.setdefault(i, set()).add(j)
    nulls = {i: set(k) for i, k in cam.null_asked}
    assert all(not (measured.get(i, set()) & nulls.get(i, set())) for i in measured)
    # per attempt the retrieval was asked twice: the null-only set, then the candidate set — disjoint
    by_key = {}
    for i, keys in asked:
        by_key.setdefault(i, []).append(set(keys))
    assert all(len(v) == 2 and not (v[0] & v[1]) for v in by_key.values())
