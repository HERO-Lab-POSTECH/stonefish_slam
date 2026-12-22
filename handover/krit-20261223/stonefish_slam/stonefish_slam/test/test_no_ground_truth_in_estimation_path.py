"""Static check: with the shipped defaults no estimation node subscribes to ground truth.

Ground truth may feed evaluation (accuracy monitor, trajectory-error observer,
offline `stonefish_slam.eval`), never the estimate — tank and sea runs have none
(operator: "priv info 사용 지양"). Estimation nodes here are slam_node and
dead_reckoning_node; the observers are excluded on purpose.

1. slam.yaml: the SLAM input is the dead-reckoning output, not ground truth, and
   the privileged LIGnav anchor is off. The v2.7 profile stack keeps it off too.
2. slam.launch.py: the simulator default starts dead_reckoning_node; the v2.7
   profile stack (its own navigation topic) does not.
3. dead_reckoning_node subscribes to ground truth only through an opt-in
   parameter whose default is empty.
"""
import ast
import importlib.util
import sys
import types
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
GROUND_TRUTH = {'/bluerov2/odometry', '/vehicle_synced/dynamics/odometry'}
CONFIG = ROOT / 'config'


def _params(name):
    doc = yaml.safe_load((CONFIG / name).read_text())
    return doc['/**']['ros__parameters']


def _stack(*names):
    merged = {}
    for n in names:
        merged.update(_params(n))
    return merged


def test_slam_default_input_is_dead_reckoning():
    p = _params('slam.yaml')
    # '' would fall back to /{vehicle}/odometry = simulator ground truth (core/slam.py)
    assert p['odom_topic'] == '/dead_reck/odom'
    assert p['lignav_gt_anchor_topic'] == ''


def test_v27_profile_stack_has_no_ground_truth_input():
    p = _stack('slam.yaml', 'real_bag_overrides.yaml', 'v2_7_scenario_overrides.yaml')
    assert p['odom_topic'] == '/lig_nav'
    assert p['odom_topic'] not in GROUND_TRUTH
    assert p.get('lignav_gt_anchor_topic', '') == ''


def _declared_defaults(path):
    """declare_parameter('name', default) pairs with literal defaults."""
    tree = ast.parse(Path(path).read_text())
    out = {}
    for node in ast.walk(tree):
        if (isinstance(node, ast.Call) and getattr(node.func, 'attr', '') == 'declare_parameter'
                and len(node.args) >= 2 and isinstance(node.args[0], ast.Constant)):
            try:
                out[node.args[0].value] = ast.literal_eval(node.args[1])
            except ValueError:
                pass
    return out


def test_dead_reckoning_ground_truth_log_is_opt_in():
    src = ROOT / 'stonefish_slam' / 'core' / 'dead_reckoning.py'
    assert _declared_defaults(src)['gt_compare_topic'] == ''
    text = src.read_text()
    # the topic name must come from that parameter, never be built from the vehicle name
    assert "f'/{self.vehicle_name}/odometry'" not in text


def test_slam_node_anchor_default_off():
    defaults = _declared_defaults(ROOT / 'stonefish_slam' / 'core' / 'slam.py')
    assert defaults['lignav_gt_anchor_topic'] == ''


@pytest.fixture
def launch_mod(monkeypatch):
    pytest.importorskip('launch')
    pytest.importorskip('launch_ros')
    fake = types.ModuleType('ament_index_python.packages')
    fake.get_package_share_directory = lambda pkg: str(ROOT)
    monkeypatch.setitem(sys.modules, 'ament_index_python.packages', fake)
    spec = importlib.util.spec_from_file_location('slam_launch_under_test',
                                                  ROOT / 'launch' / 'slam.launch.py')
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_launch_starts_dead_reckoning_exactly_for_its_topic(launch_mod):
    slam_yaml = str(CONFIG / 'slam.yaml')
    sim = launch_mod._effective_odom_topic([slam_yaml])
    v27 = launch_mod._effective_odom_topic(
        [slam_yaml, str(CONFIG / 'real_bag_overrides.yaml'),
         str(CONFIG / 'v2_7_scenario_overrides.yaml')])
    assert sim == launch_mod.DEAD_RECKONING_TOPIC
    assert v27 == '/lig_nav'
    # no yaml sets it -> the node's code default, which is dead reckoning too (2026-12-19)
    assert launch_mod._effective_odom_topic([]) == launch_mod.DEAD_RECKONING_TOPIC


def test_code_default_input_is_dead_reckoning_too():
    """2026-12-19 (krit tracks/sonar-main-code.md 5): slam.py's own default was '' = ground truth, so a node
    started without slam.yaml read the simulator's noise-free odometry. It equals slam.yaml now."""
    tree = ast.parse((ROOT / 'stonefish_slam' / 'core' / 'slam.py').read_text())
    d = [n.args[1].value for n in ast.walk(tree) if isinstance(n, ast.Call)
         and getattr(n.func, 'attr', '') == 'declare_parameter' and n.args
         and isinstance(n.args[0], ast.Constant) and n.args[0].value == 'odom_topic']
    assert d == [_params('slam.yaml')['odom_topic']] == ['/dead_reck/odom']
    assert d[0] not in GROUND_TRUTH


def _flat(d, prefix=''):
    out = {}
    for k, v in d.items():
        if isinstance(v, dict):
            out.update(_flat(v, f'{prefix}{k}.'))
        else:
            out[f'{prefix}{k}'] = v
    return out


@pytest.mark.parametrize('stack', [('slam.yaml',),
                                   ('slam.yaml', 'real_bag_overrides.yaml', 'v2_7_scenario_overrides.yaml')])
def test_no_topic_parameter_is_ground_truth_or_gps(stack):
    """GPS is privileged underwater too: the V2.7 data guide lists a 1 Hz GPS
    (/vehicle_synced/navigator/gps_ned) that a submerged vehicle never has."""
    topics = {k: v for k, v in _flat(_stack(*stack)).items()
              if k.endswith('topic') and isinstance(v, str) and v}
    assert topics, 'no topic parameters found'
    for key, topic in topics.items():
        assert topic not in GROUND_TRUTH, (key, topic)
        assert 'gps' not in topic.lower(), (key, topic)



@pytest.mark.parametrize('rel', ['camera_loop_input.py', 'camera_place_recognition.py', 'stereo_registration.py',
                                 'stereo_camera_backend.py', 'learned_features.py'])
def test_camera_loop_source_reads_no_ground_truth(rel):
    """The camera loop source (review 12-08 #4): no ground-truth or GPS topic, no /tf, anywhere in its
    code or its declared defaults."""
    path = ROOT / 'stonefish_slam' / 'core' / rel
    strings = {n.value for n in ast.walk(ast.parse(path.read_text())) if isinstance(n, ast.Constant)
               and isinstance(n.value, str)}
    for s in strings:
        assert s not in GROUND_TRUTH and s not in ('/tf', 'tf') and 'gps' not in s.lower(), (rel, s)
        assert not any(t in s for t in GROUND_TRUTH), (rel, s)
