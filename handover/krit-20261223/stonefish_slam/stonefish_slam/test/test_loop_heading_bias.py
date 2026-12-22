"""The loop module with the heading-bias state (core/loop_closure.py + core/heading_bias.py; krit
tracks/cov-consistency-design.md §4.3–§4.5, §4.9, §5 — test names carry the design's T numbers).

T1 pins the off path to the base commit (09efee0): a synthetic run's factor list, [LOOP] lines,
counters, search simplex sizes and final poses, recorded from that commit in
test/data/heading_bias_off_golden.json (STONEFISH_T1_GOLDEN=<path> writes it instead of checking).
2026-12-19: the counter cam_imprecise went with loop.camera.tolerance (krit tracks/sonar-main-code.md) and
was dropped from the record's counters (it was 0); nothing else in the record changed.
The bit-for-bit proof on a real dump is the offline replay T2, outside pytest.
"""
import importlib.util
import json
import os
import pickle
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.stats import chi2

gtsam = pytest.importorskip('gtsam')

ROOT = Path(__file__).resolve().parents[1]
GOLDEN = Path(__file__).resolve().parent / 'data' / 'heading_bias_off_golden.json'
D2R = np.pi / 180.0
SPEC = dict(deviation_sigma=0.3 * D2R, drift_sigma=0.5 * D2R / 3600.0, scale_sigma=0.002,
            heading_sigma=4.36e-3, start_heading_sigma=0.01)
# a sequential ICP covariance of the r1 K = 1 dump (keyframe 1): x, y and heading correlated
ICP_COV = np.array([[0.05307667, -0.03180044, 0.00422346], [-0.03180044, 0.0846697, -0.00692534],
                    [0.00422346, -0.00692534, 0.00086592]])
SONAR = dict(horizontal_fov=np.radians(130), vertical_fov=np.radians(20), tilt=np.radians(30),
             range_min=0.5, range_max=40.0)


def _load(name, rel):
    spec = importlib.util.spec_from_file_location(name, str(ROOT / rel))
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture
def mods(load_localization):
    lc = _load('stonefish_slam.core.loop_closure', 'core/loop_closure.py')
    hb = None
    if (ROOT / 'core' / 'heading_bias.py').exists():
        hb = _load('stonefish_slam.core.heading_bias', 'core/heading_bias.py')
    yield SimpleNamespace(lc=lc, hb=hb, loc=load_localization, types=sys.modules['stonefish_slam.core.types'],
                          fg=sys.modules['stonefish_slam.core.factor_graph'])
    for n in ('stonefish_slam.core.loop_closure', 'stonefish_slam.core.heading_bias'):
        sys.modules.pop(n, None)


def X(k):
    return gtsam.symbol('x', k)


class _KF:
    def __init__(self, Keyframe, t, pose, dr, points):
        self._K = Keyframe
        self.time, self.pose, self.dr_pose, self.points = float(t), pose, dr, points
        self.cov, self.constraints = None, []
        self.transf_points = Keyframe.transform_points(points, pose)

    def update(self, new_pose, new_cov=None):
        self.pose = new_pose
        self.transf_points = self._K.transform_points(self.points, new_pose)
        if new_cov is not None:
            self.cov = new_cov


def _lawnmower():
    lane1 = [gtsam.Pose2(2.0 * k, 0.0, 0.0) for k in range(15)]
    turn = [gtsam.Pose2(30.0, 3.0, np.pi)]
    lane2 = [gtsam.Pose2(30.0 - 2.0 * k, 3.0, np.pi) for k in range(1, 15)]
    return lane1 + turn + lane2


def _blobs(rng, n=250, lo=(-15, -18), hi=(50, 22), per=25, scale=0.4):
    c = rng.uniform(lo, hi, size=(n, 2))
    return (np.repeat(c, per, axis=0) + rng.normal(scale=scale, size=(n * per, 2))).astype(np.float64)


def _in_frame(points, pose):
    c, s = np.cos(pose.theta()), np.sin(pose.theta())
    d = points - [pose.x(), pose.y()]
    return np.c_[c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]]


def run_scene(m, on=False, dump_path='', guard=True, seed=7, bias=0.004, icp=False):
    """Two-lane lawnmower over rock-like blobs, the node's factor layout: start prior, then a
    position-only navigation increment and the absolute-heading factor per keyframe; heading-biased
    navigation (bias per step, rad); icp: the sequential ICP factor first, as slam.py (truth increment with
    88 % of its rotation, ICP_COV, Cauchy 2.3849). Returns (module, graph, truth, logs, simplex sizes)."""
    rng = np.random.default_rng(seed)
    world = _blobs(rng)
    h = 5.0
    band = m.lc.footprint_band(h, SONAR['tilt'], SONAR['vertical_fov'], 0.5, 40.0)
    truth = _lawnmower()
    fg = m.fg.FactorGraph()
    fg.set_noise_models(prior_model=gtsam.noiseModel.Diagonal.Sigmas(np.array([0.01, 0.01, 0.01])),
                        odom_model=gtsam.noiseModel.Diagonal.Sigmas(np.array([0.1, 0.1, 0.01])),
                        icp_odom_model=gtsam.noiseModel.Diagonal.Sigmas(np.array([0.1, 0.1, 0.01])))
    loc = m.loc.Localization(fg)
    loc.icp_odom_sigmas = [0.1, 0.1, 0.01]
    logs = []
    kw = {}
    if on:
        fg.heading_bias = m.hb.HeadingBiasModel(**SPEC)
        kw = dict(heading_bias=fg.heading_bias, joint_guard=guard)
    mod = m.lc.LoopClosure(fg, loc, SONAR, confidence=0.95, min_pcm=2, pcm_window=10, source_frames=3,
                           log=logs.append, dump_path=dump_path, **kw)
    sizes = []
    orig = mod.local_max

    def local_max(f, mu, cov):
        sizes.append((float(np.sqrt(max(cov[0, 0], cov[1, 1]))), float(np.sqrt(cov[2, 2]))))
        return orig(f, mu, cov)
    mod.local_max = local_max
    noise = gtsam.noiseModel.Diagonal.Precisions(np.array([1 / 0.1 ** 2, 1 / 0.1 ** 2, 0.0]))
    dr = dr_prev = truth[0]
    for k, p in enumerate(truth):
        if k:
            inc = truth[k - 1].between(p)
            dr = dr.compose(gtsam.Pose2(inc.x(), inc.y(), inc.theta() + bias))
        local = _in_frame(world, p)
        keep = m.lc.in_footprint(local, band, SONAR['horizontal_fov'] / 2) & (rng.random(len(local)) < 0.7)
        pts = (local[keep] + rng.normal(scale=0.05, size=(keep.sum(), 2))).astype(np.float32)
        if not fg.keyframes:
            kf = _KF(m.types.Keyframe, 2.0 * k, dr, dr, pts)
            fg.add_prior_factor(kf)
        else:
            kf = _KF(m.types.Keyframe, 2.0 * k, fg.keyframes[-1].pose.compose(dr_prev.between(dr)), dr, pts)
            if icp:
                z = truth[k - 1].between(p)
                fg.add_icp_factor(k, k - 1, gtsam.Pose2(z.x(), z.y(), 0.88 * z.theta()), ICP_COV, robust_c=2.3849)
            fg.add_odometry_factor(kf, noise)
            fg.add_heading_factor(kf, SPEC['heading_sigma'], noise) if on else fg.add_heading_factor(kf, SPEC['heading_sigma'])
        dr_prev = dr
        fg.update_graph(kf)
        if mod.on_keyframe(attempt=k >= 18, altitude=h):
            fg.update_graph()
    return mod, fg, truth, logs, sizes


def record(mod, fg, logs, sizes):
    facs = []
    fs = fg.isam.getFactorsUnsafe()
    for n in range(fs.size()):
        f = fs.at(n)
        m = f.measured() if hasattr(f, 'measured') else f.prior()
        nm = f.noiseModel()
        if isinstance(nm, gtsam.noiseModel.Robust):
            noise = None
        else:
            cov = np.asarray(nm.covariance())
            noise = (np.asarray(nm.precisions()) if not np.all(np.isfinite(cov)) else cov).ravel().tolist()
        facs.append([type(f).__name__, [int(gtsam.Symbol(k).index()) for k in f.keys()],
                     [m.x(), m.y(), m.theta()], noise])
    est = fg.isam.calculateEstimate()
    poses = [[est.atPose2(X(k)).x(), est.atPose2(X(k)).y(), est.atPose2(X(k)).theta()] for k in range(len(fg.keyframes))]
    return dict(factors=facs, logs=list(logs), counters=dict(mod.counters), sizes=[list(s) for s in sizes],
                poses=poses, covs=[np.asarray(kf.cov).ravel().tolist() for kf in fg.keyframes])


def mismatches(gold, rec):
    """Every difference between a golden record and this run's. Categories exact (factor kinds and keys,
    [LOOP] lines, counters); numbers to round-off between machines (the golden is written on one, read on
    others — an exact 0 here is 1e-15 there, CI 12-14): lengths and angles 1e-9 absolute, covariances 1e-6
    relative to the matrix's largest entry."""
    out = []

    def num(path, a, b, atol, rtol=1e-9):
        if a is None or b is None:
            if a is not b:
                out.append((path, a, b))
            return
        a, b = np.asarray(a, float), np.asarray(b, float)
        if a.shape != b.shape or not np.allclose(a, b, rtol=rtol, atol=atol):
            out.append((path, a.tolist(), b.tolist()))

    for k in ('logs', 'counters'):
        if gold[k] != rec[k]:
            out.append((k, [x for x in gold[k] if x not in rec[k]][:3] if k == 'logs' else gold[k],
                        [x for x in rec[k] if x not in gold[k]][:3] if k == 'logs' else rec[k]))
    if len(gold['factors']) != len(rec['factors']):
        out.append(('factors', len(gold['factors']), len(rec['factors'])))
    for n, (fa, fb) in enumerate(zip(gold['factors'], rec['factors'])):
        if fa[:2] != fb[:2]:
            out.append((f'factors[{n}]', fa[:2], fb[:2]))
        num(f'factors[{n}].measured', fa[2], fb[2], 1e-9)
        scale = 0.0 if fa[3] is None else float(np.max(np.abs(fa[3])))
        num(f'factors[{n}].noise', fa[3], fb[3], 1e-6 * scale, 1e-6)
    num('sizes', gold['sizes'], rec['sizes'], 1e-9)
    num('poses', gold['poses'], rec['poses'], 1e-9)
    for n, (ca, cb) in enumerate(zip(gold['covs'], rec['covs'])):
        num(f'covs[{n}]', ca, cb, 1e-6 * float(np.max(np.abs(ca))), 1e-6)
    return out


# ----------------------------------------------------------------------------- T1
def test_heading_bias_off_is_bit_identical(mods):
    """T1: off, the factors ISAM2 got, every [LOOP] line, the counters, the search simplex sizes, the
    final poses and the stored covariances are the base commit's (numbers to round-off between machines,
    see mismatches; the same-machine bitwise check is T2)."""
    mod, fg, truth, logs, sizes = run_scene(mods)
    rec = record(mod, fg, logs, sizes)
    out = os.environ.get('STONEFISH_T1_GOLDEN')
    if out:
        Path(out).write_text(json.dumps(rec))
        pytest.skip(f'golden written to {out}')
    assert mod.counters['inserted'] >= 1 and any('stage=verified' in s for s in logs)   # the scene exercises loops
    bad = mismatches(json.loads(GOLDEN.read_text()), rec)
    assert not bad, bad[:5]
    assert not any(k in s for s in logs for k in ('null_src=', ' ss=', '[LOOP] guard'))


# ----------------------------------------------------------------------------- T24, T15
def test_null_source_not_exhausted(mods):
    """T24: on, every sonar attempt logs its null source count; with the specification prior the
    E[ov] = 0 set still feeds the pool (it fills, attempts are tested)."""
    mod, fg, truth, logs, sizes = run_scene(mods, on=True)
    lines = [s for s in logs if s.startswith('[LOOP] key=') and 'stage=' in s and 'no_candidate' not in s]
    assert lines and all('null_src=' in s for s in lines)
    srcs = [int(s.split('null_src=')[1].split()[0]) for s in lines]
    assert max(srcs) > 0
    assert len(mod.null) > 0
    assert all(' ss=' in s for s in lines)   # the search's own (today's) size is logged next to the gate's


def test_dump_records_bias_factor(mods, tmp_path):
    """T15: on, the dump holds the bias prior and one heading factor per keyframe k >= 1 (key, navigation
    heading, precisions); the offline replay rebuilds Theta's factors from such a dump and, with
    --heading-bias, from an off dump's unary heading priors."""
    path = tmp_path / 'on.pkl'
    mod, fg, truth, logs, sizes = run_scene(mods, on=True, dump_path=str(path))
    recs = []
    with open(path, 'rb') as fh:
        while True:
            try:
                recs.append(pickle.load(fh))
            except EOFError:
                break
    kinds = [r[1] for r in recs if r[0] == 'factor']
    hf = [r for r in recs if r[0] == 'factor' and r[1] == 'HeadingBiasFactor']
    assert kinds.count('HeadingBiasPrior') == 1
    assert sorted(r[2][0] for r in hf) == list(range(1, len(fg.keyframes) - 0))[:len(hf)]
    assert len(hf) >= len(fg.keyframes) - 2
    kf_heading = {r[1]: r[3][2] for r in recs if r[0] == 'keyframe'}
    assert all(r[3][2] == pytest.approx(kf_heading[r[2][0]]) for r in hf)
    assert all(np.allclose(r[4], [0, 0, 1 / SPEC['heading_sigma'] ** 2]) for r in hf)
    assert 'PriorFactorPose2' in kinds and kinds.count('PriorFactorPose2') == 1   # only the start prior
    # offline: an off dump replayed with the state builds the two-key factors
    off = tmp_path / 'off.pkl'
    run_scene(mods, on=False, dump_path=str(off))
    off_mod = _load('lco', '../scripts/loop_closure_offline.py')
    for dump, n_expect in ((off, None), (path, None)):
        fg2, lc2 = off_mod.main([str(dump), str(tmp_path / 'o.npz'), '--heading-bias', 'state',
                                 '--prior', '0.01,0.01,0.01', '--method', 'off'])
        fs = fg2.isam.getFactorsUnsafe()
        names = [type(fs.at(n)).__name__ for n in range(fs.size())]
        assert names.count('LinearContainerFactor') == len(fg2.keyframes) - 1, names
        assert names.count('PriorFactorVector') == 1
        assert fg2.heading_bias.n == len(fg2.keyframes)
    # and the on dump replayed off rebuilds today's unary heading factors
    fg3, _ = off_mod.main([str(path), str(tmp_path / 'o3.npz'), '--prior', '0.01,0.01,0.01', '--method', 'off'])
    fs = fg3.isam.getFactorsUnsafe()
    names = [type(fs.at(n)).__name__ for n in range(fs.size())]
    assert 'LinearContainerFactor' not in names and names.count('PriorFactorPose2') == len(fg3.keyframes)


def _sequential(fg):
    """(information block of the second key at the measurement, keys) of each consecutive robust Between."""
    fs = fg.isam.getFactorsUnsafe()
    out = []
    for n in range(fs.size()):
        f = fs.at(n)
        if type(f).__name__ != 'BetweenFactorPose2' or not isinstance(f.noiseModel(), gtsam.noiseModel.Robust):
            continue
        k0, k1 = f.keys()
        if abs(gtsam.Symbol(k1).index() - gtsam.Symbol(k0).index()) == 1:
            v = gtsam.Values()
            v.insert(k0, gtsam.Pose2())
            v.insert(k1, f.measured())
            out.append(np.asarray(f.linearize(v).information())[3:6, 3:6])
    return out


def test_sequential_factor_translation_only_dump_and_replay(mods, tmp_path):
    """R1 reverted (krit cov-consistency.md §4.8, 12-15): with the state the node's sequential ICP factor is
    translation only — information Sigma_tt^-1 on x, y, none on the heading — and keeps its Cauchy kernel. The
    dump records it as [[Sigma_tt, 0], [0, inf]] with the kernel's constant; the replay rebuilds it from that,
    and with --heading-bias state turns an off dump's full sequential factors into the same. Off is untouched."""
    info_t = np.linalg.inv(ICP_COV[:2, :2])
    on_path, off_path = tmp_path / 'on.pkl', tmp_path / 'off.pkl'
    _, fg_on, _, _, _ = run_scene(mods, on=True, dump_path=str(on_path), icp=True)
    _, fg_off, _, _, _ = run_scene(mods, on=False, dump_path=str(off_path), icp=True)
    on_i, off_i = _sequential(fg_on), _sequential(fg_off)
    assert len(on_i) == len(off_i) == len(fg_on.keyframes) - 1
    assert all(np.allclose(I[:2, :2], info_t, rtol=1e-9) and not I[2].any() and not I[:, 2].any() for I in on_i)
    assert all(np.allclose(I, np.linalg.inv(ICP_COV), rtol=1e-9) for I in off_i)

    def seq_records(path):
        recs = []
        with open(path, 'rb') as fh:
            while True:
                try:
                    r = pickle.load(fh)
                except EOFError:
                    break
                if r[0] == 'factor' and r[1] == 'BetweenFactorPose2' and r[5] and abs(r[2][1] - r[2][0]) == 1:
                    recs.append(r)
        return recs
    on_r, off_r = seq_records(on_path), seq_records(off_path)
    assert len(on_r) == len(on_i) and len(off_r) == len(off_i)
    assert all(np.isinf(r[4][2, 2]) and np.allclose(r[4][:2, :2], ICP_COV[:2, :2], rtol=1e-6)
               and r[5] == pytest.approx(2.3849, rel=1e-6) for r in on_r)
    assert all(np.allclose(r[4], ICP_COV, rtol=1e-6) and r[5] == pytest.approx(2.3849, rel=1e-6) for r in off_r)
    lco = _load('lco3', '../scripts/loop_closure_offline.py')
    common = ['--prior', '0.01,0.01,0.01', '--method', 'off']
    for path, extra, translation_only in ((off_path, ['--heading-bias', 'state'], True),
                                          (on_path, ['--heading-bias', 'state'], True),
                                          (on_path, [], True),      # its rotation is not in the dump
                                          (off_path, [], False)):
        fg2, _ = lco.main([str(path), str(tmp_path / 'r.npz')] + common + extra)
        got = _sequential(fg2)
        assert len(got) == len(on_i)
        if translation_only:
            assert all(np.allclose(I[:2, :2], info_t, rtol=1e-6) and not I[2].any() for I in got)
        else:
            assert all(np.allclose(I, np.linalg.inv(ICP_COV), rtol=1e-6) for I in got)
        if extra:   # no loop in the replay: nothing informs Theta
            assert np.allclose(fg2.isam.calculateEstimate().atVector(fg2.heading_bias.key), 0.0, atol=1e-12)


# ----------------------------------------------------------------------------- T27, T22, T23
def _nav_graph_fg(mods, n_legs=4, theta=np.zeros(3)):
    """A FactorGraph with the state on, the node's layout over a lawnmower (legs along +-x, 25 m),
    navigation with the bias Theta applied (middle form). Returns (fg, truth poses)."""
    p, psi = [np.zeros(2)], [0.0]
    for leg in range(n_legs):
        u = 1.0 if leg % 2 == 0 else -1.0
        for _ in range(38):
            p.append(p[-1] + [0.66 * u, 0.0])
            psi.append(psi[-1])
        if leg < n_legs - 1:
            d = 1.0 if leg % 2 == 0 else -1.0
            for _ in range(8):
                mid = psi[-1] + 0.5 * d * np.pi / 8
                p.append(p[-1] + 2 * 2.0 * np.sin(np.pi / 16) * np.array([np.cos(mid), np.sin(mid)]))
                psi.append(psi[-1] + d * np.pi / 8)
    p, psi = np.array(p), (np.array(psi) + np.pi) % (2 * np.pi) - np.pi
    t = np.r_[0.0, np.cumsum(np.hypot(*np.diff(p, axis=0).T) / 0.387)]
    g = lambda a, tt: np.array([np.sin(a) - np.sin(psi[0]), np.cos(a) - np.cos(psi[0]), tt - t[0]])  # noqa: E731
    pm, psim = p.copy(), psi.copy()
    for l in range(1, len(p)):
        mid = psi[l - 1] + 0.5 * ((psi[l] - psi[l - 1] + np.pi) % (2 * np.pi) - np.pi)
        e = g(mid, 0.5 * (t[l] + t[l - 1])) @ theta
        c, s = np.cos(e), np.sin(e)
        pm[l] = pm[l - 1] + np.array([[c, -s], [s, c]]) @ (p[l] - p[l - 1])
    psim = np.array([psi[k] + g(psi[k], t[k]) @ theta for k in range(len(p))])
    fg = mods.fg.FactorGraph()
    prior = gtsam.noiseModel.Diagonal.Sigmas(np.array([0.1, 0.1, 0.01]))
    fg.set_noise_models(prior, prior, prior)
    fg.heading_bias = mods.hb.HeadingBiasModel(**SPEC)
    noise = gtsam.noiseModel.Diagonal.Precisions(np.array([1 / 4e-6, 1 / 2e-6, 0.0]))
    for k in range(len(p)):
        kf = _KF(mods.types.Keyframe, t[k], gtsam.Pose2(pm[k][0], pm[k][1], psim[k]),
                 gtsam.Pose2(pm[k][0], pm[k][1], psim[k]), np.zeros((0, 2), np.float32))
        if k == 0:
            fg.add_prior_factor(kf)
        else:
            fg.add_odometry_factor(kf, noise)
            fg.add_heading_factor(kf, SPEC['heading_sigma'], noise)
        fg.update_graph(kf)
    return fg, [gtsam.Pose2(p[k][0], p[k][1], psi[k]) for k in range(len(p))]


def _rec(i, j, z, cov=np.diag([0.1, 0.1, 0.01]) ** 2):
    return SimpleNamespace(source_key=i, target_key=j, estimated_transform=z, cov=np.asarray(cov), inserted=False,
                           source='sonar', ov=None)


def _guard_mod(mods, fg, pairs):
    """A module whose PCM window holds these (target, source) pairs, with PCM's joint marginals made."""
    mod = mods.lc.LoopClosure(fg, SimpleNamespace(point_resolution=0.5), SONAR, heading_bias=fg.heading_bias)
    for j, i in pairs:
        mod.queue.append(_rec(i, j, gtsam.Pose2()))
    mod._path_cov_fn()
    mod.queue.clear()
    return mod

# keyframes of _nav_graph_fg: leg 0 (+x) 1-38, turn 39-46, leg 1 (-x) 47-84, turn 85-92, leg 2 (+x) 93-130,
# turn 131-138, leg 3 (-x) 139-176


def test_joint_guard(mods):
    """T27: two loops that each pass the gate but ask for opposite Theta are refused together, a
    consistent pair passes; N = 1: the guard's and the gate's d2 are both recorded (the guard uses the
    graph posterior); the DVL scale block (cross included) is in Sigma_e; without the joint marginals the
    block form stands in — equal to the Theta graph's joint (start form) for loops over disjoint stretches,
    the chain's cross terms the recorded difference where they overlap."""
    fg, truth = _nav_graph_fg(mods)
    kfs = fg.keyframes
    hb = fg.heading_bias
    pairs = [(10, 70), (100, 160)]   # leg 0 -> leg 1 and leg 2 -> leg 3: both across opposite legs
    mod = _guard_mod(mods, fg, pairs)
    sd = SPEC['deviation_sigma']
    # each loop's measurement as if Theta were +-2.5 sigma on C: each inside the gate on its own
    good, bad = [], []
    for (j, i), sgn in zip(pairs, (+1, -1)):
        pred = kfs[j].pose.between(kfs[i].pose)
        G = hb.gate_frame(pred) @ hb.jacobian(j, i, 'mid')
        dth = np.array([0.0, 2.5 * sd, 0.0])
        good.append(_rec(i, j, pred.compose(gtsam.Pose2.Expmap(-G @ dth))))
        bad.append(_rec(i, j, pred.compose(gtsam.Pose2.Expmap(-G @ (sgn * dth)))))
        S = hb.relative_cov(j, i, pred) + bad[-1].cov
        e = gtsam.Pose2.Logmap(pred.between(bad[-1].estimated_transform))
        assert e @ np.linalg.solve(S, e) < chi2.ppf(0.99, 3)
    d2g, dofg, okg, jg = mod.joint_test(good)
    d2b, dofb, okb, jb = mod.joint_test(bad)
    print('T27 consistent pair d2', d2g, 'opposite-Theta pair d2', d2b)
    assert jg and jb and dofg == 6
    assert okg and not okb, (d2g, d2b)
    # N = 1: both recorded (the guard is the graph posterior + the scale term, the gate the navigation model)
    d2_guard = mod.joint_test([good[0]])[0]
    j, i = pairs[0]
    pred = kfs[j].pose.between(kfs[i].pose)
    e = gtsam.Pose2.Logmap(pred.between(good[0].estimated_transform))
    d2_gate = e @ np.linalg.solve(hb.relative_cov(j, i, pred) + good[0].cov, e)
    print('T27 N=1 d2 guard', d2_guard, 'gate', d2_gate)
    assert np.isfinite(d2_guard) and np.isfinite(d2_gate)
    # the scale block: one scale for all, so cross blocks
    trip = [(r.target_key, r.source_key, kfs[r.target_key].pose.between(kfs[r.source_key].pose)) for r in good]
    assert np.abs(hb.scale_block(trip)[:3, 3:]).max() > 0
    # block form against the Theta graph's joint (gtsam.Marginals) on disjoint and overlapping stretches
    marg = gtsam.Marginals(fg.isam.getFactorsUnsafe(), fg.isam.getLinearizationPoint())
    for trip2, disjoint in (([(5, 30), (100, 160)], True), ([(10, 70), (30, 55)], False)):
        loops = [(j, i, kfs[j].pose.between(kfs[i].pose)) for j, i in trip2]
        keys = sorted({k for j, i, _ in loops for k in (j, i)})
        kv = gtsam.KeyVector()
        for k in keys:
            kv.append(X(k))
        jm = marg.jointMarginalCovariance(kv)
        at = {k: m for m, k in enumerate(keys)}
        SX = np.block([[np.asarray(jm.at(X(a), X(b))) for b in keys] for a in keys])
        A = np.zeros((6, 3 * len(keys)))
        for m, (j, i, pr) in enumerate(loops):
            A[3 * m:3 * m + 3, 3 * at[j]:3 * at[j] + 3] = -mods.lc.se2_adjoint(pr.inverse())
            A[3 * m:3 * m + 3, 3 * at[i]:3 * at[i] + 3] += np.eye(3)
        ref = A @ SX @ A.T + hb.scale_block(loops)
        blk = hb.joint_block_cov(loops)
        err = np.linalg.norm(ref - blk) / np.linalg.norm(ref)
        print('T27 block form vs Marginals', 'disjoint' if disjoint else 'overlapping', err)
        if disjoint:
            assert err <= 1e-4, err
    # the guard on the block form (no joint marginals): the same verdicts
    mod._pcm_jm = None
    assert mod.joint_test(good)[2] and not mod.joint_test(bad)[2]


def test_poison_loop_blocks_the_window(mods):
    """T27 (poison set), today's rule fixed: cliques are tried in PCM's order, the first whose new loops
    pass the joint test goes in; when one loop sits in every clique and fails them all, nothing goes in
    (guard_blocked) — the window stays blocked until that loop leaves it."""
    fg, truth = _nav_graph_fg(mods)
    mod = _guard_mod(mods, fg, [])
    recs = [_rec(70, 10, gtsam.Pose2()), _rec(160, 100, gtsam.Pose2()), _rec(60, 20, gtsam.Pose2())]
    poison = recs[2]
    mod.queue.extend(recs)
    mod.joint_test = lambda loops: (99.0, 3 * len(loops), not any(r is poison for r in loops), True)
    mod._pcm_ranked = [([0, 1, 2], 3), ([1, 2], 2), ([0, 2], 2)]
    out, n = mod._guarded_clique([0, 1, 2], 3)
    assert out == [] and n == 0
    assert mod.counters['guard_reject'] == 3 and mod.counters['guard_blocked'] == 1
    mod._pcm_ranked = [([0, 1, 2], 3), ([0, 1], 2)]   # a clique without it: that one goes in
    out, n = mod._guarded_clique([0, 1, 2], 3)
    assert out == [0, 1] and n == 2
    poison.inserted = True                           # already in the graph: not re-tested
    mod._pcm_ranked = [([0, 1, 2], 3)]
    assert mod._guarded_clique([0, 1, 2], 3)[0] == [0, 1, 2]


def test_wrong_first_cluster(mods):
    """T22: a first long cluster that is wrong. Wrong loops that disagree with each other (each asking
    another Theta) are refused by the guard; a cluster wrong the same way for all — the repeated wrong
    prediction — is jointly consistent and passes (the known limit, design §6): recorded with its size."""
    fg, truth = _nav_graph_fg(mods)
    kfs = fg.keyframes
    pairs = [(10, 70), (14, 66), (100, 160)]
    mod = _guard_mod(mods, fg, pairs)
    same, mixed = [], []
    for n, (j, i) in enumerate(pairs):
        pred = kfs[j].pose.between(kfs[i].pose)
        same.append(_rec(i, j, pred.compose(gtsam.Pose2(0.0, 1.2, 0.0))))
        mixed.append(_rec(i, j, pred.compose(gtsam.Pose2(0.0, 1.2 * (-1) ** n, 0.0))))
    ok_mixed = mod.joint_test(mixed)[2]
    ok_same = mod.joint_test(same)[2]
    print('T22 mixed passes', ok_mixed, '| same-way wrong passes', ok_same, 'cluster size', len(same))
    assert not ok_mixed


def test_prior_mismatch(mods):
    """T23: realised bias at 1 sigma vs 4 sigma of the specification prior: the gate's rejection of
    correct loops (no measurement error) rises with the mismatch; recorded, not bounded."""
    rates = {}
    for k_sig in (1.0, 4.0):
        th = np.array([0.0, k_sig * SPEC['deviation_sigma'], 0.0])
        fg, truth = _nav_graph_fg(mods, theta=th)
        kfs = fg.keyframes
        hb = fg.heading_bias
        rej, n = 0, 0
        for j in range(0, 40, 4):
            for i in range(80, 170, 6):
                pred = kfs[j].pose.between(kfs[i].pose)
                z = truth[j].between(truth[i])
                e = gtsam.Pose2.Logmap(pred.between(z))
                S = hb.relative_cov(j, i, pred) + np.diag([0.1, 0.1, 0.01]) ** 2
                rej += e @ np.linalg.solve(S, e) > chi2.ppf(0.99, 3)
                n += 1
        rates[k_sig] = rej / n
    print('T23 correct-loop rejection at 1 sigma, 4 sigma:', rates)
    assert rates[4.0] > rates[1.0]
    assert rates[1.0] <= 0.2


# ----------------------------------------------------------------------------- T25
def _cycle_records(lc, rng, s_true, n, capped=False, repeat=False, box_k=None):
    """Synthetic cycle records: two short-path loops a, b per record; H with curvature on all axes (or one
    flat axis: capped); errors drawn from the truth (the flat axis's actual error small — the box is a
    bound, not the error's spread). repeat: registrations that keep their start (error = the start draw)."""
    box_k = box_k or np.sqrt(chi2.ppf(0.99, 3))
    recs = []
    for _ in range(n):
        Pa = np.diag([0.6, 0.6, 0.01]) ** 2
        Pb = np.diag([0.6, 0.6, 0.01]) ** 2
        Ha = np.diag([rng.uniform(5, 20), 1e-6 if capped else rng.uniform(5, 20), rng.uniform(500, 2000)])
        Hb = np.diag([rng.uniform(5, 20), 1e-6 if capped else rng.uniform(5, 20), rng.uniform(500, 2000)])
        za = gtsam.Pose2(rng.normal(0, 1), rng.normal(0, 1), rng.normal(0, 0.1))
        ps = gtsam.Pose2(rng.normal(0, 2), rng.normal(0, 2), rng.normal(0, 0.05))
        pt = gtsam.Pose2(rng.normal(0, 2), rng.normal(0, 2), rng.normal(0, 0.05))
        Sps, Spt = np.diag([0.02, 0.02, 0.003]) ** 2, np.diag([0.02, 0.02, 0.003]) ** 2
        zb = pt.compose(za).compose(ps)
        E = gtsam.Pose2()
        Ae, As, At = lc.se2_adjoint(E.inverse()), lc.se2_adjoint(ps.inverse()), lc.se2_adjoint(za.compose(ps).inverse())
        def draw(H, P):
            if repeat:   # the registration kept its start: its error is the start's draw from the prior
                return rng.multivariate_normal(np.zeros(3), P)
            var = s_true / np.diag(H)
            if capped:   # the flat axis: the actual error is small, its covariance is the box
                var[1] = 0.05 ** 2
            return rng.normal(0.0, np.sqrt(var))
        ea, eb = draw(Ha, Pa), draw(Hb, Pb)
        e = As @ ea - Ae @ eb + rng.multivariate_normal(np.zeros(3), Sps) + At @ rng.multivariate_normal(np.zeros(3), Spt)
        recs.append(dict(e=e, Ae=Ae, As=As, At=At, Ha=Ha, Pa=Pa, Hb=Hb, Pb=Pb, Sps=Sps, Spt=Spt))
    return recs


def test_loop_scale_identifiable(mods):
    """T25: the cycle-NIS fit recovers a known scale; it reveals registrations that repeat their start
    (large scale); with flat (box-capped) directions the chi2_3-median fit comes out small while the PIT
    fit on the annihilator of the capped directions recovers the scale; without capped directions the two
    are the same rule. The candidate-NIS fit with a prediction covariance far over the measurement's is not
    identified (it sticks at the range end)."""
    lc = mods.lc
    box_k = np.sqrt(chi2.ppf(0.99, 3))
    rng = np.random.default_rng(4)
    s_true = 0.05
    plain = _cycle_records(lc, rng, s_true, 400)
    s, med, info = lc.fit_cycle_scale(plain, box_k)
    assert 0.8 * s_true < s < 1.25 * s_true, s
    assert info['n'] == len(plain) and 'failed' not in info   # counted at the fitted scale (S4)
    lo, hi, n_nan = lc.cycle_scale_interval(plain, box_k, 0.99, n_boot=60, seed=1)
    assert lo < s_true < hi and lo > 1e-6 and hi < 1e6 and n_nan == 0
    s_chi2 = lc.fit_cycle_scale(plain, box_k, pit=False)[0]
    assert s_chi2 == pytest.approx(s, rel=1e-6)            # d_k = 3 everywhere: the same rule
    rep = _cycle_records(lc, np.random.default_rng(5), s_true, 300, repeat=True)
    s_rep, _, info_rep = lc.fit_cycle_scale(rep, box_k)
    print('T25 start-repeating registrations:', s_rep, info_rep.get('failed', ''))
    assert np.isnan(s_rep) or s_rep > 10 * s_true          # a large scale, or none before every record is capped
    # S4: a population with no free direction at any scale is reported as such, not as a crossing
    flat = [dict(r, Ha=np.eye(3) * 1e-12, Hb=np.eye(3) * 1e-12) for r in plain[:20]]
    s_flat, m_flat, info_flat = lc.fit_cycle_scale(flat, box_k)
    assert np.isnan(s_flat) and info_flat['failed'] and info_flat['n'] == 0
    cap = _cycle_records(lc, np.random.default_rng(6), s_true, 400, capped=True)
    s_pit = lc.fit_cycle_scale(cap, box_k)[0]
    s_c3 = lc.fit_cycle_scale(cap, box_k, pit=False)[0]
    print('T25 capped: PIT', s_pit, 'chi2_3 median', s_c3)
    assert 0.75 * s_true < s_pit < 1.33 * s_true
    assert s_c3 < 0.75 * s_true
    # candidate NIS (prediction covariance swamping the measurement's, the prior conservative): not identified
    cand = []
    for _ in range(300):
        H = np.diag([rng.uniform(5, 20), rng.uniform(5, 20), rng.uniform(500, 2000)])
        P = np.diag([0.8, 0.8, 0.02]) ** 2
        nu = rng.multivariate_normal(np.zeros(3), 0.25 * P + s_true * np.linalg.inv(H))
        cand.append((nu, H, P, P))
    s_cand = lc.fit_cov_scale(cand, box_k)[0]
    assert s_cand == pytest.approx(1e-6)


def test_offline_replay_with_the_state_runs_end_to_end(mods, tmp_path):
    """The replay paths the lead's harness runs (T14, T16, T29): the state on with loop closure, the B1
    comparison, the counterfactuals, and --calibrate-loops writing its fit — on the synthetic scene's dump."""
    dump = tmp_path / 'on.pkl'
    run_scene(mods, on=True, dump_path=str(dump))
    off_mod = _load('lco2', '../scripts/loop_closure_offline.py')
    common = [str(dump), str(tmp_path / 'r.npz'), '--confidence', '0.95', '--source-frames', '3', '--pcm-window', '10',
              '--min-pcm', '2', '--prior', '0.01,0.01,0.01']
    fg, lc = off_mod.main(common + ['--heading-bias', 'state', '--log', str(tmp_path / 'a.log')])
    assert lc.counters['error'] == 0 and lc.counters['attempted'] > 0 and 'guard_reject' in lc.counters
    log = (tmp_path / 'a.log').read_text()
    assert 'null_src=' in log
    assert [s.split()[1] for s in log.splitlines() if s.startswith('[HBIAS]')] == \
        [f'key={k}' for k in range(len(fg.keyframes))]               # one line per keyframe (code review R1)
    off_log = tmp_path / 'off.log'
    off_mod.main(common + ['--log', str(off_log)])
    assert '[HBIAS]' not in off_log.read_text() and 'null_src=' not in off_log.read_text()
    for extra in (['--heading-bias', 'consider'], ['--heading-bias', 'state', '--no-joint-guard', '--search-prior',
                                                   '--sonar-tolerance', '1.0', '--heading-bias-prior-k', '4']):
        fg, lc = off_mod.main(common + extra)
        assert lc.counters['error'] == 0
    cal = tmp_path / 'cal.json'
    fg, lc = off_mod.main(common[:2] + ['--confidence', '0.95', '--source-frames', '3', '--pcm-window', '10',
                                        '--heading-bias', 'state', '--calibrate-loops', str(cal), '--calibrate-boot', '5'])
    res = json.loads(cal.read_text())
    assert res['candidates'] >= 1 and 'check_short_baseline_scale' in res
    assert lc.counters['inserted'] == 0
    pairs = [tuple(sorted((tuple(r['a']), tuple(r['b'])))) for r in res['records']]
    assert len(pairs) == len(set(pairs)) and 'mutual_pairs_counted_once' in res   # S3: an unordered pair once
    if res['pairs']:
        assert 'scale' in res and len(res['interval']) == 2 and res['records'][0]['a']
