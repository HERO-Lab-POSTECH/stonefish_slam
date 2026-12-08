"""Dead-reckoning covariance propagation (core/nav_covariance.py) and its wiring into the dead
reckoning node and the SLAM fusion path.

Expected values are closed forms of the propagation model and of the datasheet numbers, not
outputs of the code under test.
"""
import ast
import importlib.util
import math
import pathlib
import sys

import numpy as np
import pytest


def _by_path(rel, name):
    """A pure core module by file path, as conftest's load_module does: stonefish_slam.core's __init__
    imports rclpy (mapping_2d), which the CI runner does not have."""
    spec = importlib.util.spec_from_file_location(name, str(pathlib.Path(__file__).resolve().parents[2] / rel))
    mod = sys.modules[name] = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


_nc = _by_path('stonefish_slam/core/nav_covariance.py', 'nav_covariance_under_test')
DeadReckoningCovariance, increment_position_covariance, rot2, velocity_cov_body = (
    _nc.DeadReckoningCovariance, _nc.increment_position_covariance, _nc.rot2, _nc.velocity_cov_body)

CORE = pathlib.Path(__file__).resolve().parents[1] / 'core'
V, DT = 0.375, 0.2                      # m/s along track, s (5 Hz DVL)
SX, SY = 0.002 * V + 0.0015, 0.0015     # Pathfinder 0.2 % + 1.5 mm/s, per body axis


def run(cov, n, valid=True, yaw=0.0, v=V):
    for _ in range(n):
        cov.step(DT, yaw, rot2(yaw) @ np.array([v * DT, 0.0]), np.diag([SX ** 2, SY ** 2]), valid)


def test_valid_dvl_reproduces_the_fusion_profile_density():
    sig_psi = math.radians(0.25)
    c = DeadReckoningCovariance(0.0, sig_psi)
    n = 500
    run(c, n)
    P = c.position_covariance()
    assert P[0, 0] == pytest.approx(n * SX ** 2 * DT ** 2, rel=1e-12)
    assert P[1, 1] == pytest.approx(n * (SY ** 2 * DT ** 2 + sig_psi ** 2 * (V * DT) ** 2), rel=1e-12)
    q = np.sqrt(np.diag(P) / (n * DT))
    # config/sim_eval_fusion.yaml odom_noise_density x, y = 1.12e-3, 1.0e-3 m/sqrt(s) (README DVL 2.5 mm/s)
    assert q == pytest.approx([1.12e-3, 1.0e-3], rel=0.15)


def test_held_velocity_follows_the_nearly_constant_velocity_closed_form():
    q_a = 3.5e-3
    c = DeadReckoningCovariance(q_a, 0.0)
    run(c, 50)
    P0 = c.position_covariance()
    m = 150
    run(c, m, valid=False)
    tau = m * DT
    # p error = p0 + e0 tau + integral of the velocity random walk: var = P0 + S tau^2 + q_a tau^3 / 3
    expect = P0 + np.diag([SX ** 2, SY ** 2]) * tau ** 2 + q_a * tau ** 3 / 3.0 * np.eye(2)
    assert np.allclose(c.position_covariance(), expect, rtol=1e-9, atol=1e-15)
    # the next valid sample measures the velocity afresh: position keeps its variance, growth is back to S dt^2
    run(c, 1)
    assert np.allclose(c.position_covariance(), expect + np.diag([SX ** 2, SY ** 2]) * DT ** 2, rtol=1e-9)


def test_velocity_cov_body_follows_the_dvl_message_convention():
    flip = np.diag([1.0, -1.0, -1.0])                 # sensor facing down (roll pi)
    v = np.array([0.375, -0.02, 0.0])
    cov, ok = velocity_cov_body([-1.0] + [0.0] * 8, flip, v, 0.002, 0.0015)
    assert cov is None and not ok
    cov, ok = velocity_cov_body(np.zeros(9), flip, np.array([np.nan, 0, 0]), 0.002, 0.0015)
    assert cov is None and not ok
    cov, ok = velocity_cov_body(np.zeros(9), flip, v, 0.002, 0.0015)       # unknown -> datasheet
    assert ok and np.allclose(cov, np.diag([(0.002 * 0.375 + 0.0015) ** 2, (0.002 * 0.02 + 0.0015) ** 2]))
    a, b, h = 4e-6, 5e-6, 1e-6
    sensor = np.array([[a, h, 0.0], [h, b, 0.0], [0.0, 0.0, 6e-6]])
    cov, ok = velocity_cov_body(sensor.ravel(), flip, v, 0.002, 0.0015)     # known -> rotated
    assert ok and np.allclose(cov, [[a, -h], [-h, b]])


def test_increment_covariance_is_the_difference_in_the_previous_keyframe_frame():
    Pi = 0.1 * np.eye(2)
    Pj = Pi + np.diag([4.0, 1.0])
    assert np.allclose(increment_position_covariance(Pi, Pj, math.pi / 2), np.diag([1.0, 4.0]))
    assert increment_position_covariance(None, Pj, 0.0) is None
    assert increment_position_covariance(Pi, Pi, 0.0) is None            # no growth: not a covariance


def _calls_in(path, func):
    tree = ast.parse(path.read_text())
    fn = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == func)
    names = set()
    for n in ast.walk(fn):
        if isinstance(n, ast.Call):
            f = n.func
            names.add(f.attr if isinstance(f, ast.Attribute) else getattr(f, 'id', ''))
        if isinstance(n, ast.Assign):
            for t in n.targets:
                if isinstance(t, ast.Attribute):
                    names.add('=' + t.attr)
    return names


def test_dead_reckoning_publishes_and_slam_uses_the_propagated_covariance():
    dr = CORE / 'dead_reckoning.py'
    assert {'step', 'velocity_cov_body'} <= _calls_in(dr, 'send_odometry')
    assert '=covariance' in _calls_in(dr, 'publish_pose')
    slam = CORE / 'slam.py'
    assert '=dr_cov' in _calls_in(slam, 'slam_callback_integrated')
    # the increment covariance is built once (_navigation_increment_cov) for the navigation factor
    # and the FFT seed gate (fix/fft-gate-chi2)
    assert '_navigation_increment_cov' in _calls_in(slam, '_odometry_noise_model')
    assert 'increment_position_covariance' in _calls_in(slam, '_navigation_increment_cov')
