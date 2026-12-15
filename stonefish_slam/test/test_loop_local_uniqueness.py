"""Local uniqueness of a sonar loop candidate (core/loop_local_uniqueness.py, flag `loop.local_uniqueness.enable`,
off by default; krit tracks/goal3-u1b-port.md).

(a) Off changes nothing: three synthetic loop scenes (sonar blobs, sonar speckle, speckle + a fake camera) run through
    LoopClosure with the flag at its default give the factors, [LOOP] lines, counters, poses and null pool recorded from
    the base commit (09efee0, before the module existed). The node's wiring is read through the AST.
(b) The McNemar test is the exact one-sided binomial.
(c) On recorded gate dumps of the offline replay (stonefish_slam/test/data/loop_local_uniqueness_*), the node's function
    gives the offline `--u1b` verdicts: blocked or not, rival count, p, n01, n10.
(d) With the flag on, the scene's [LOOPUNIQ] lines match its sonar candidates that passed the gate.

Regenerate the golden with LOOP_GOLDEN_RECORD=1 (on the base commit it records the base).
"""
import ast
import importlib.util
import json
import os
import sys
from functools import partial
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml
from scipy.spatial import cKDTree

gtsam = pytest.importorskip('gtsam')

ROOT = Path(__file__).resolve().parents[1]
DATA = Path(__file__).resolve().parent / 'data'
GOLDEN = DATA / 'loop_local_uniqueness_off_golden.json'
SCENES = ('blobs', 'speckle', 'camera')


def _load(name, rel):
    spec = importlib.util.spec_from_file_location(name, str(ROOT / rel))
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture
def env(load_localization):
    """test_loop_closure.py's scene builders and the loop module, loaded next to the siblings load_localization gave."""
    base = _load('test_loop_closure_for_uniqueness', 'test/test_loop_closure.py')
    lc = _load('stonefish_slam.core.loop_closure', 'core/loop_closure.py')
    yield SimpleNamespace(base=base, lc=lc, loc=load_localization)
    for n in ('stonefish_slam.core.loop_closure', 'test_loop_closure_for_uniqueness'):
        sys.modules.pop(n, None)


def _run(env, scene, **kw):
    """One scene (the seeds and levels of test_loop_closure.py's end-to-end tests); kw go to LoopClosure."""
    b, lc = env.base, env.lc
    if kw:   # _run_lawnmower builds `lc.LoopClosure(...)`: hand it the module with the keyword filled in
        lc = SimpleNamespace(**vars(lc))
        lc.LoopClosure = partial(env.lc.LoopClosure, **kw)
    if scene == 'blobs':
        rng = np.random.default_rng(7)
        world = b._blobs(rng)

        def scan(k, p, band, hfov):
            local = b._in_frame(world, p)
            keep = env.lc.in_footprint(local, band, hfov / 2) & (rng.random(len(local)) < 0.7)
            return local[keep] + rng.normal(scale=0.05, size=(keep.sum(), 2))
        return b._run_lawnmower(lc, env.loc, scan, confidence=0.95)
    if scene == 'speckle':
        return b._run_lawnmower(lc, env.loc, b._speckle(np.random.default_rng(8)))
    rng = np.random.default_rng(9)
    cam = b._FakeCamera(b._lawnmower(), rng, null_min=6, sector=b._SHORT_FOOTPRINT)
    return b._run_lawnmower(lc, env.loc, b._speckle(rng), camera=cam)


def _record(mod, fg, logs):
    return dict(
        logs=[s for s in logs if 'stage=time' not in s],   # those lines carry wall-clock seconds
        counters=dict(mod.counters), null=[float(v) for v in mod.null],
        poses=[[k.pose.x(), k.pose.y(), k.pose.theta()] for k in fg.keyframes],
        loops=[[s, t, [z.x(), z.y(), z.theta()]] for s, k in enumerate(fg.keyframes) for t, z in k.constraints])


# ----------------------------------------------------------------------------- (a) off changes nothing
@pytest.mark.parametrize('scene', SCENES)
def test_off_is_the_base_commit_bit_for_bit(env, scene):
    mod, fg, _, logs = _run(env, scene)
    rec = _record(mod, fg, logs)
    if os.environ.get('LOOP_GOLDEN_RECORD'):
        gold = json.loads(GOLDEN.read_text()) if GOLDEN.exists() else {}
        gold[scene] = rec
        GOLDEN.write_text(json.dumps(gold))
        pytest.skip('golden recorded')
    gold = json.loads(GOLDEN.read_text())[scene]
    assert rec['counters'] == gold['counters']
    assert rec['logs'] == gold['logs']
    for key in ('null', 'poses', 'loops'):
        assert rec[key] == gold[key], key
    assert not any('LOOPUNIQ' in s for s in logs)


def _tree(rel):
    return ast.parse((ROOT / rel).read_text(encoding='utf-8'), filename=rel)


def test_the_flag_is_declared_false_read_once_and_the_module_is_called_only_under_it():
    slam = _tree('core/slam.py')
    declared = {n.args[0].value: n.args[1] for n in ast.walk(slam) if isinstance(n, ast.Call)
                and getattr(n.func, 'attr', '') == 'declare_parameter' and n.args and isinstance(n.args[0], ast.Constant)}
    assert declared['loop.local_uniqueness.enable'].value is False
    reads = [n for n in ast.walk(slam) if isinstance(n, ast.Call) and getattr(n.func, 'attr', '') == 'get_parameter'
             and n.args and getattr(n.args[0], 'value', '') == 'loop.local_uniqueness.enable']
    assert len(reads) == 1
    cfg = yaml.safe_load((ROOT.parent / 'config' / 'slam.yaml').read_text())['/**']['ros__parameters']
    assert cfg['loop']['local_uniqueness']['enable'] is False
    for rel in ('config/real_bag_overrides.yaml', 'config/v2_7_scenario_overrides.yaml', 'config/sim_eval_fusion.yaml'):
        text = (ROOT.parent / rel).read_text(encoding='utf-8')
        assert 'local_uniqueness' not in text, rel
    # the module is called once, in _sonar_candidate, under `ok and self.local_uniqueness`
    loop = _tree('core/loop_closure.py')
    calls = [n for n in ast.walk(loop) if isinstance(n, ast.Call) and getattr(n.func, 'id', '') == '_local_uniqueness']
    assert len(calls) == 1
    (sonar,) = [n for n in ast.walk(loop) if isinstance(n, ast.FunctionDef) and n.name == '_sonar_candidate']
    guards = [n for n in ast.walk(sonar) if isinstance(n, ast.If) and calls[0] in set(ast.walk(n))
              and 'self.local_uniqueness' in ast.unparse(n.test)]
    assert guards and 'ok' in ast.unparse(guards[0].test)


def test_the_module_needs_no_ros_and_is_not_given_the_truth():
    mod = _tree('core/loop_local_uniqueness.py')
    top = {a.name.split('.')[0] for n in ast.walk(mod) if isinstance(n, (ast.Import, ast.ImportFrom))
           for a in (n.names if isinstance(n, ast.Import) else [SimpleNamespace(name=n.module or '')])}
    assert top <= {'gtsam', 'numpy', 'scipy'}, top
    text = (ROOT / 'core/loop_local_uniqueness.py').read_text(encoding='utf-8').lower()
    assert 'ground_truth' not in text and 'odometry' not in text


# ----------------------------------------------------------------------------- (b) McNemar
def _mcnemar(env):
    return _load('stonefish_slam.core.loop_local_uniqueness', 'core/loop_local_uniqueness.py')


def test_mcnemar_p_is_the_exact_one_sided_binomial(env):
    m = _mcnemar(env)
    try:
        assert m.mcnemar_p(0, 0) == 1.0                 # nothing disagrees
        assert m.mcnemar_p(0, 5) == 1.0                 # the rival is never better
        assert m.mcnemar_p(5, 0) == pytest.approx(0.5 ** 5)
        assert m.mcnemar_p(3, 1) == pytest.approx((4 + 1) / 16)       # P(X >= 3), n = 4
        assert m.mcnemar_p(2, 2) == pytest.approx(11 / 16)            # P(X >= 2), n = 4
        for n01 in range(0, 12):                         # one-sided: ties and fewer wins are never significant
            assert m.mcnemar_p(n01, n01 + 1) > 0.5
        ps = [m.mcnemar_p(k, 20 - k) for k in range(21)]
        assert all(a >= b for a, b in zip(ps, ps[1:]))   # more wins for the rival, smaller p
        assert m.mcnemar_p(97, 57) == pytest.approx(7.94e-4, rel=5e-3)   # the offline replay's key 20 -> 8
        assert m.mcnemar_p(87, 28) == pytest.approx(1.59e-8, rel=5e-3)   # key 294 -> 137 (offline, GM recording)
    finally:
        sys.modules.pop('stonefish_slam.core.loop_local_uniqueness', None)


# ----------------------------------------------------------------------------- (c) the offline verdicts
def _cases():
    return json.loads((DATA / 'loop_local_uniqueness_expected.json').read_text())


@pytest.mark.parametrize('case', _cases(), ids=lambda c: c['name'])
def test_dump_verdicts_equal_the_offline_replay(env, case):
    """Each case is one recorded gate call: the clouds, the prediction, both covariances and the registration the
    offline `--u1b` saw. Expected values are its [U1B] line (rep13 logs) or, for the two key-294 dumps (a recording
    the replay did not run), the analysis script's result."""
    m = _load('stonefish_slam.core.loop_local_uniqueness', 'core/loop_local_uniqueness.py')
    try:
        d = np.load(DATA / 'loop_local_uniqueness_dumps.npz')
        g = lambda k: d[f"{case['name']}__{k}"]  # noqa: E731
        rho, chi2_3 = g('rho_chi2')
        # the offline replay searched with cov_search; the node's context has only cov_rel (equal while the heading-bias
        # state is off, as in every recording here)
        assert np.array_equal(g('cov_rel'), g('cov_search'))
        lc = object.__new__(env.lc.LoopClosure)
        lc.rho, lc.chi2_3 = float(rho), float(chi2_3)
        ctx = SimpleNamespace(i=case['key'], j=case['tgt'], prior=gtsam.Pose2(*g('mu')), cov_rel=g('cov_rel'))
        z = gtsam.Pose2(*g('z'))
        target = g('target')
        blocked, (p, n01, n10), n_rival = m.local_uniqueness(lc, ctx, z, g('cov'), g('source'), target,
                                                             cKDTree(target), 0.01)
        assert (int(blocked), n_rival, n01, n10) == (case['reject'], case['cand'], case['n01'], case['n10']), case
        assert p == pytest.approx(case['p'], rel=6e-3)
    finally:
        sys.modules.pop('stonefish_slam.core.loop_local_uniqueness', None)


def test_the_cases_hold_the_blocks_the_replay_made_and_the_loops_it_let_through():
    by = {c['name']: c for c in _cases()}
    assert by['x294_ym']['reject'] == by['x294_cur']['reject'] == 1       # the wrong registration 1.1 m off
    assert by['lmr1_n_20_8']['reject'] == 1                                # a correct one it also blocked
    for k in ('lmr1_n_228_109', 'lmr1_c_213_34', 'lmr2_n_208_37', 'lmr2_n_21_0'):
        assert by[k]['reject'] == 0 and by[k]['cand'] > 0                  # loops that went in, rivals existed


# ----------------------------------------------------------------------------- (d) on, in the scene
def test_on_tests_exactly_the_sonar_candidates_that_passed_the_gate(env):
    mod, fg, truth, logs = _run(env, 'blobs', local_uniqueness=True)
    lines = [s for s in logs if s.startswith('[LOOPUNIQ]')]
    blocked = [s for s in lines if ' reject=1 ' in s]
    c = mod.counters
    assert lines, c
    assert len(lines) == c['verified'] + c['null_warmup'] + len(blocked)
    assert c['gate_reject'] >= len(blocked)
    bad = [e for e in env.base._loop_errors(fg, truth) if e[2] > 1.0 or abs(e[3]) > 5.0]
    assert not bad, bad
