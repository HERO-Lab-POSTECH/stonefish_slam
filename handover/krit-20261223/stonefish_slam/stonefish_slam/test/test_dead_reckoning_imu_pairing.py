"""Dead reckoning takes the IMU attitude at the DVL stamp (core/dead_reckoning.py).

The node buffers IMU attitudes in core/lignav.py SonarNavPairer (the pairer SLAM uses for sonar +
odometry) and gives each DVL sample the attitude interpolated at its own stamp. dead_reckoning.py
imports rclpy at module top, so its wiring is checked on the source (AST, as the other dead-reckoning
tests do) and the pairing on a SonarNavPairer built with the node's arguments, which the first test
holds to the source.
"""
import ast
import importlib.util
import pathlib
import sys

import numpy as np
import pytest

gtsam = pytest.importorskip("gtsam")

from stonefish_slam.eval.trajectory import wrap_angle  # noqa: E402


def _by_path(rel, name):
    """A pure core module by file path, as conftest's load_module does: stonefish_slam.core's __init__
    imports rclpy (mapping_2d), which the CI runner does not have."""
    spec = importlib.util.spec_from_file_location(name, str(pathlib.Path(__file__).resolve().parents[2] / rel))
    mod = sys.modules[name] = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


SonarNavPairer = _by_path('stonefish_slam/core/lignav.py', 'lignav_under_test').SonarNavPairer

SRC = pathlib.Path(__file__).resolve().parents[1] / 'core' / 'dead_reckoning.py'
BUFFER_S = 30.0          # the node's IMU_BUFFER_S


def _tree():
    return ast.parse(SRC.read_text())


def _method(name):
    for n in ast.walk(_tree()):
        if isinstance(n, ast.FunctionDef) and n.name == name:
            return ast.unparse(n)
    raise KeyError(name)


def _pairer(out):
    return SonarNavPairer(lambda dvl, pose, imu: out.append((dvl, pose, imu)),
                          max_gap_s=BUFFER_S, buffer_s=BUFFER_S)


def _ns(t):
    return int(round(t * 1e9))


def _att(yaw):
    return gtsam.Pose3(gtsam.Rot3.Ypr(yaw, 0.02, -0.01), gtsam.Point3(0.0, 0.0, 0.0))


def test_node_builds_the_pairer_with_these_arguments():
    tree = _tree()
    consts = {t.id: n.value.value for n in ast.walk(tree) if isinstance(n, ast.Assign)
              for t in n.targets if isinstance(t, ast.Name) and isinstance(n.value, ast.Constant)}
    assert consts['IMU_BUFFER_S'] == BUFFER_S
    calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and getattr(n.func, 'id', '') == 'SonarNavPairer']
    assert len(calls) == 1
    assert {k.arg: ast.unparse(k.value) for k in calls[0].keywords} == {
        'max_gap_s': 'IMU_BUFFER_S', 'buffer_s': 'IMU_BUFFER_S'}
    imports = [n.module for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)]
    assert 'message_filters' not in imports


def test_imu_and_dvl_are_kept_all_reliably_and_both_streams_go_through_the_pairer():
    """A DVL or IMU sample lost in transport changes the dead reckoning, SLAM's navigation input and its
    keyframes from run to run (tracks/spread.md: same-run DR mean 0.262 m at load 4, 0.249 with one CPU)."""
    init = _method('init_node_params')
    assert "inputs_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_ALL)" in init
    assert 'self.create_subscription(Imu, imu_topic, self.imu_callback, inputs_qos)' in init
    assert 'self.create_subscription(DVL, dvl_topic, self.dvl_callback, inputs_qos)' in init
    assert 'self.imu_pairer.add_nav(' in _method('imu_callback')
    assert 'self.imu_pairer.add_sonar(' in _method('dvl_callback')
    assert 'self.callback(imu_pose.rotation(), dvl_msg)' in _method('_dvl_with_attitude')
    assert 'imu_attitude.compose(self.imu_rot.inverse())' in _method('callback')


def test_constant_yaw_rate_leaves_no_delay_across_the_wrap():
    """IMU 20 Hz, DVL 5 Hz 37 ms off the IMU grid, 10 deg/s through +-pi: the heading at every DVL
    stamp is the true one (the synchronizer it replaces paired up to 0.1 s away)."""
    rate, t0, psi0 = np.radians(10.0), 100.0, np.pi - 0.3
    imu_t = t0 + 0.05 * np.arange(200)
    dvl_t = t0 + 0.037 + 0.2 * np.arange(45)
    events = sorted([(t, 'imu') for t in imu_t] + [(t + 0.01, 'dvl') for t in dvl_t])   # DVL arrives 10 ms late
    out = []
    p = _pairer(out)
    for ta, kind in events:
        if kind == 'imu':
            p.add_nav(_ns(ta), _att(psi0 + rate * (ta - t0)), None)
        else:
            p.add_sonar(_ns(ta - 0.01), ta - 0.01)
    assert len(out) == len(dvl_t) and p.stats['dropped_old'] == p.stats['dropped_gap'] == 0
    t = np.array([o[0] for o in out])
    err = wrap_angle(np.array([o[1].rotation().yaw() for o in out]) - (psi0 + rate * (t - t0)))
    assert np.max(np.abs(err)) < 1e-9
    assert abs(np.mean(err) / rate) < 1e-9            # delay (s): heading error / yaw rate
    assert np.any(np.diff([o[1].rotation().yaw() for o in out]) < -np.pi)   # the run crossed +-pi


def test_dvl_waits_while_the_imu_has_fewer_than_two_samples_or_has_not_reached_its_stamp():
    out = []
    p = _pairer(out)
    p.add_sonar(_ns(0.03), 'early')                   # no IMU yet: waits
    assert p.pending == 1 and not out
    p.add_nav(_ns(0.02), _att(0.0), None)             # one sample before it: still waits
    assert p.pending == 1 and not out
    p.add_nav(_ns(0.07), _att(0.5), None)             # bracketed now
    assert [o[0] for o in out] == ['early'] and p.pending == 0
    assert out[0][1].rotation().yaw() == pytest.approx(0.1)   # 1/5 of the way


def test_dvl_older_than_the_imu_buffer_is_dropped():
    out = []
    p = _pairer(out)
    p.add_nav(_ns(0.05), _att(0.0), None)
    p.add_nav(_ns(0.10), _att(0.1), None)
    p.add_sonar(_ns(0.03), 'before the buffer')
    assert not out and p.stats['dropped_old'] == 1 and p.pending == 0


def test_an_imu_gap_does_not_drop_the_dvl_sample():
    out = []
    p = _pairer(out)
    p.add_nav(_ns(0.0), _att(0.0), None)
    p.add_sonar(_ns(0.3), 'inside the gap')
    p.add_nav(_ns(0.6), _att(0.6), None)              # 0.6 s gap: wider than the old slop and SLAM's 0.5 s
    assert [o[0] for o in out] == ['inside the gap'] and p.stats['dropped_gap'] == 0
    assert out[0][1].rotation().yaw() == pytest.approx(0.3)


def test_dvl_samples_wait_for_a_stalled_imu_while_they_span_less_than_its_history():
    out = []
    p = _pairer(out)
    p.add_nav(_ns(0.0), _att(0.0), None)
    p.add_nav(_ns(0.05), _att(0.0), None)
    for k in range(151):                              # 5 Hz DVL, 0.1 … 30.1 s: exactly the history
        p.add_sonar(_ns(0.1 + 0.2 * k), k)
    assert p.pending == 151 and p.stats['dropped_overflow'] == 0 and not out
    p.add_sonar(_ns(0.1 + 0.2 * 151), 151)            # 30.3 s: the 0.1 s sample is now out of it
    assert p.pending == 151 and p.stats['dropped_overflow'] == 1 and not out
