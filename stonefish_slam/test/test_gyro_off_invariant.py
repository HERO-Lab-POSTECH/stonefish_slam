"""`heading_bias.gyro` off (the default) changes nothing: no IMU subscription, no filter, no factor, and the
results are the base branch's (tracks/cov-consistency-v2.md §22.1 'off = no module', §23.1 T-G3).

Two layers. (1) The loop scene of test_loop_heading_bias.py T1, run with the gyro module loaded beside it, against
the same golden recorded from the base commit. (2) The node's wiring read through the AST, as
test_loop_enable_wiring.py does (slam.py pulls rclpy, gtsam and cv_bridge in at import time): every gyro line
sits under the flag. The bit-for-bit proof on real dumps is the offline replay without --gyro (T-G3, outside pytest).
"""
import ast
import importlib.util
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

gtsam = pytest.importorskip('gtsam')

ROOT = Path(__file__).resolve().parents[1]


def _load(name, rel):
    spec = importlib.util.spec_from_file_location(name, str(ROOT / rel))
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture
def scene(load_localization):
    """The loop scene's modules, and the T1 test's own runner, golden and comparison."""
    t1 = _load('test_loop_heading_bias_for_gyro', 'test/test_loop_heading_bias.py')
    lc = _load('stonefish_slam.core.loop_closure', 'core/loop_closure.py')
    gyro = _load('stonefish_slam.core.gyro_swing', 'core/gyro_swing.py')
    mods = SimpleNamespace(lc=lc, hb=None, loc=load_localization, types=sys.modules['stonefish_slam.core.types'],
                           fg=sys.modules['stonefish_slam.core.factor_graph'])
    yield t1, mods, gyro
    for n in ('stonefish_slam.core.loop_closure', 'stonefish_slam.core.gyro_swing', 'test_loop_heading_bias_for_gyro'):
        sys.modules.pop(n, None)


def test_gyro_off_is_bit_identical(scene):
    """With the gyro module present and its flag off, the loop scene's factors, [LOOP] lines, counters, simplex sizes,
    poses and covariances are the base commit's golden (the same record test_heading_bias_off_is_bit_identical reads)."""
    t1, mods, gyro = scene
    mod, fg, truth, logs, sizes = t1.run_scene(mods)
    bad = t1.mismatches(json.loads(t1.GOLDEN.read_text()), t1.record(mod, fg, logs, sizes))
    assert not bad, bad[:5]
    assert fg.heading_bias is None and not any('GYRO' in s for s in logs)


# ----------------------------------------------------------------------------- the node's wiring
def _slam():
    return ast.parse((ROOT / 'core' / 'slam.py').read_text(encoding='utf-8'))


def _ifs_with(tree, text):
    return [n for n in ast.walk(tree) if isinstance(n, ast.If) and text in ast.unparse(n.test)]


def _calls(tree, name):
    return [n for n in ast.walk(tree) if isinstance(n, ast.Call)
            and getattr(n.func, 'id', getattr(n.func, 'attr', '')) == name]


def test_the_flag_is_declared_false_and_everything_gyro_sits_under_it():
    tree = _slam()
    declared = {n.args[0].value: n.args[1] for n in ast.walk(tree) if isinstance(n, ast.Call)
                and getattr(n.func, 'attr', '') == 'declare_parameter' and n.args and isinstance(n.args[0], ast.Constant)}
    assert declared['heading_bias.gyro'].value is False
    cfg = yaml.safe_load((ROOT.parent / 'config' / 'slam.yaml').read_text())['/**']['ros__parameters']
    assert cfg['heading_bias']['gyro'] is False
    # the feed is built once, only under the flag
    (build,) = _ifs_with(tree, "'heading_bias.gyro'")
    assert len(_calls(tree, 'GyroKeyframeFeed')) == 1
    assert all(n in set(ast.walk(build)) for n in _calls(tree, 'GyroKeyframeFeed'))
    # the IMU is subscribed once, only when the feed exists
    subs = [n for n in _calls(tree, 'create_subscription') if n.args and getattr(n.args[0], 'id', '') == 'Imu']
    assert len(subs) == 1
    guards = [n for n in _ifs_with(tree, 'self._gyro is not None') if subs[0] in set(ast.walk(n))]
    assert guards
    # the keyframe step feeds it once, only when the feed exists
    feeds = _calls(tree, 'add_keyframe')
    gyro_feeds = [n for n in feeds if 'self._gyro' in ast.unparse(n.func)]
    assert len(gyro_feeds) == 1
    assert any(gyro_feeds[0] in set(ast.walk(n)) for n in _ifs_with(tree, 'self._gyro is not None'))


def test_the_gyro_module_needs_no_ros_and_the_node_imports_it_lazily():
    mod = ast.parse((ROOT / 'core' / 'gyro_swing.py').read_text(encoding='utf-8'))
    top = {a.name.split('.')[0] for n in mod.body if isinstance(n, (ast.Import, ast.ImportFrom))
           for a in (n.names if isinstance(n, ast.Import) else [SimpleNamespace(name=n.module or '')])}
    assert top <= {'__future__', 'bisect', 'threading', 'numpy'}, top
    for n in _slam().body:           # not at module scope of slam.py: off, the module is never imported
        if isinstance(n, ast.ImportFrom):
            assert n.module != 'stonefish_slam.core.gyro_swing'
