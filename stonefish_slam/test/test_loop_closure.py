"""Tests for core/loop_closure.py — the probabilistic loop-closure path.

Expected values are mathematical: Monte-Carlo spreads for the covariance algebra,
closed-form footprint bands, a synthetic two-lane pose graph for PCM.
"""
import importlib.util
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
    mod = lc.LoopClosure(fg, localization=None, sonar=sonar, min_pcm=3, pcm_window=10)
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


def test_pcm_needs_min_pcm_candidates(lc, load_localization):
    fg_mod = sys.modules['stonefish_slam.core.factor_graph']
    poses = _lawnmower()
    fg = _graph(fg_mod, lc, poses)
    sonar = dict(horizontal_fov=np.radians(130), vertical_fov=np.radians(20), tilt=np.radians(30),
                 range_min=0.5, range_max=40.0)
    mod = lc.LoopClosure(fg, localization=None, sonar=sonar, min_pcm=4)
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
    j, eov, cov = mod.select_candidate(20)
    assert eov > 0.0
    assert j <= 14 and poses[j].x() < 20.0


def test_no_ground_truth_on_the_run_path():
    src = MOD_PATH.read_text()
    code = re.sub(r'(""".*?"""|#[^\n]*)', '', src, flags=re.S)
    for pat in (r'odometry', r'vehicle_synced', r'create_subscription', r'ground_truth', r'\bgt_', r'\bgt\b'):
        assert not re.search(pat, code), pat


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


def test_end_to_end_lawnmower_closes_true_loops_only(lc, load_localization):
    """Synthetic floor features, a two-lane lawnmower with drifting odometry: every loop the
    module inserts must be within 1 m / 5 deg of the true relative pose (the replay
    evaluation's definition of a correct loop)."""
    loc_mod = load_localization
    types_mod = sys.modules['stonefish_slam.core.types']
    fg_mod = sys.modules['stonefish_slam.core.factor_graph']
    rng = np.random.default_rng(7)
    h, tilt, vfov, hfov = 5.0, np.radians(30), np.radians(20), np.radians(130)
    band = lc.footprint_band(h, tilt, vfov, 0.5, 40.0)
    landmarks = rng.uniform([-15, -18], [50, 22], size=(1800, 2))
    truth = _lawnmower()
    fg = fg_mod.FactorGraph()
    odom_sig = np.array([0.1, 0.1, 0.01])
    m = gtsam.noiseModel.Diagonal.Sigmas(odom_sig)
    fg.set_noise_models(prior_model=gtsam.noiseModel.Diagonal.Sigmas(np.array([0.01, 0.01, 0.001])),
                        odom_model=m, icp_odom_model=m)
    loc = loc_mod.Localization(fg)
    loc.icp_odom_sigmas = list(odom_sig)
    # as SLAMNode does; the C++ ICP refuses to run without a matcher chain
    loc.icp.loadFromYaml(str(MOD_PATH.parents[2] / 'config' / 'icp.yaml'))
    sonar = dict(horizontal_fov=hfov, vertical_fov=vfov, tilt=tilt, range_min=0.5, range_max=40.0)
    logs = []
    mod = lc.LoopClosure(fg, loc, sonar, min_pcm=2, pcm_window=10, source_frames=3, cov_samples=20,
                         log=logs.append)
    dr = dr_prev = truth[0]
    for k, p in enumerate(truth):
        if k:  # odometry with a heading bias: the drift a loop must undo
            inc = truth[k - 1].between(p)
            dr = dr.compose(gtsam.Pose2(inc.x(), inc.y(), inc.theta() + 0.004))
        c, s = np.cos(p.theta()), np.sin(p.theta())
        d = landmarks - [p.x(), p.y()]
        local = np.c_[c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]]
        keep = lc.in_footprint(local, band, hfov / 2)
        pts = (local[keep] + rng.normal(scale=0.05, size=(keep.sum(), 2))).astype(np.float32)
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
    assert mod.counters['inserted'] >= 2, logs[-5:]
    errs = []
    for s_key, cons in enumerate(fg.keyframes):
        for t_key, z in cons.constraints:
            e = truth[t_key].between(truth[s_key]).between(z)
            errs.append((s_key, t_key, round(float(np.hypot(e.x(), e.y())), 3), round(float(np.degrees(e.theta())), 2)))
    # "correct loop" as in the replay evaluation (tracks/loop.md T1, PLAN §2.1 tau): 1 m, 5 deg
    bad = [e for e in errs if e[2] > 1.0 or abs(e[3]) > 5.0]
    assert not bad, f'bad {bad} of {len(errs)} loops; counters {mod.counters}'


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


def test_icp_sample_cov_does_not_wrap_at_pi(lc):
    """Opposite-heading loop: ICP results straddle +-pi. The legacy raw-angle MinCovDet mean
    lands between them (the end-to-end test measured 112 deg off); the tangent fit must not."""
    rng = np.random.default_rng(5)
    truth = gtsam.Pose2(2.0, -1.0, np.pi - 0.002)
    results = [truth.compose(gtsam.Pose2.Expmap(rng.normal(scale=[0.05, 0.05, 0.01]))) for _ in range(20)]
    assert min(r.theta() for r in results) < 0 < max(r.theta() for r in results)  # straddles the wrap

    class _ICP:
        def __init__(self):
            self.k = 0

        def compute(self, src, tgt, guess):
            r = results[self.k]
            self.k += 1
            return 'success', r.matrix()

    loc = SimpleNamespace(icp=_ICP(), icp_odom_sigmas=[1e-3, 1e-3, 1e-4])
    mod = lc.LoopClosure(SimpleNamespace(keyframes=[]), loc, dict(horizontal_fov=2.0, vertical_fov=0.3,
                                                                    tilt=0.5, range_min=0.5, range_max=40.0))
    msg, z, cov = mod.icp_sample_cov(np.zeros((3, 2)), np.zeros((3, 2)), [gtsam.Pose2()] * len(results))
    assert msg == 'success'
    e = truth.between(z)
    assert abs(e.theta()) < 0.02 and np.hypot(e.x(), e.y()) < 0.1
    assert np.sqrt(cov[2, 2]) < 0.05


def _loc_with_icp(load_localization):
    fg_mod = sys.modules['stonefish_slam.core.factor_graph']
    fg = fg_mod.FactorGraph()
    loc = load_localization.Localization(fg)
    loc.icp.loadFromYaml(str(MOD_PATH.parents[2] / 'config' / 'icp.yaml'))
    return fg, loc


def _fan(rng, n, r0=12.0, r1=36.0, half=np.radians(58)):
    r = np.sqrt(rng.uniform(r0 ** 2, r1 ** 2, n))
    b = rng.uniform(-half, half, n)
    return np.c_[r * np.cos(b), r * np.sin(b)].astype(np.float32)


def test_structure_test_rejects_two_filled_fans(lc, load_localization):
    """Independent speckle filling the same fan (the v2.7 picture): no shared structure."""
    fg, loc = _loc_with_icp(load_localization)
    sonar = dict(horizontal_fov=np.radians(130), vertical_fov=np.radians(20), tilt=np.radians(30),
                 range_min=0.5, range_max=40.0)
    mod = lc.LoopClosure(fg, loc, sonar)
    rng = np.random.default_rng(11)
    src, tgt = _fan(rng, 4000), _fan(rng, 4000)
    p, ov, ov_null = mod.structure_test(src, tgt, gtsam.Pose2(), seed=1)
    assert p > 1 - mod.confidence, (p, ov, ov_null)


def test_structure_test_accepts_shared_landmarks(lc, load_localization):
    """The same sparse landmarks seen twice (5 cm noise), aligned: structure, not shape."""
    fg, loc = _loc_with_icp(load_localization)
    sonar = dict(horizontal_fov=np.radians(130), vertical_fov=np.radians(20), tilt=np.radians(30),
                 range_min=0.5, range_max=40.0)
    mod = lc.LoopClosure(fg, loc, sonar)
    rng = np.random.default_rng(12)
    world = _fan(rng, 150)
    rel = gtsam.Pose2(1.5, -0.8, 0.1)  # pose of the source in the target frame
    c, s = np.cos(rel.theta()), np.sin(rel.theta())
    d = world - [rel.x(), rel.y()]
    src = np.c_[c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]] + rng.normal(scale=0.05, size=d.shape)
    tgt = world + rng.normal(scale=0.05, size=world.shape)
    p, ov, ov_null = mod.structure_test(src.astype(np.float32), tgt.astype(np.float32), rel, seed=2)
    assert p <= 1 - mod.confidence, (p, ov, ov_null)
