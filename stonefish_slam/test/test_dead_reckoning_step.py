"""Dead-reckoning step: the body displacement rotated with the mid-step heading.

core/nav_covariance.py step_displacement, used by core/dead_reckoning.py send_odometry (dead_reckoning.py
imports rclpy at module top, so its use is checked on the source). The midpoint rule is second order:
on a circle (constant yaw rate w, constant body velocity) each step's direction is exact and its length
exceeds the chord by (w dt)^2 / 24 of a step; the step-start heading it replaces is first order.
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
rot2, step_displacement = _nc.rot2, _nc.step_displacement

SRC = pathlib.Path(__file__).resolve().parents[1] / 'core' / 'dead_reckoning.py'
V = 0.4      # m/s, about the eval recordings' speed


def _arc_error(rate, dt, rule, duration=3.0):
    """Position error after integrating a circle arc from the origin (heading 0) for `duration` s."""
    n = int(round(duration / dt))
    p = np.zeros(2)
    for k in range(n):
        y0, y1 = rate * k * dt, rate * (k + 1) * dt
        d = np.array([V * dt, 0.0])
        p = p + (step_displacement(y0, y1, d)[0] if rule == 'mid' else rot2(y0) @ d)
    yaw = rate * n * dt
    true = (V / rate) * np.array([np.sin(yaw), 1.0 - np.cos(yaw)])
    return float(np.linalg.norm(p - true))


@pytest.mark.parametrize('rate_dps', [10.0, 30.0, 120.0])
def test_circle_step_direction_is_exact_and_length_within_the_analytic_bound(rate_dps):
    w, dt, y0 = math.radians(rate_dps), 0.2, 0.7
    d, yaw_mid = step_displacement(y0, y0 + w * dt, np.array([V * dt, 0.0, 0.01]))
    chord = 2.0 * V / w * math.sin(w * dt / 2.0)
    assert yaw_mid == pytest.approx(y0 + w * dt / 2.0, abs=1e-12)
    assert math.atan2(d[1], d[0]) == pytest.approx(y0 + w * dt / 2.0, abs=1e-12)   # chord direction
    excess = (np.linalg.norm(d) - chord) / (V * dt)
    bound = (w * dt) ** 2 / 24.0                       # 0.7 % of a step at 120 deg/s, 0.2 s
    assert 0.9 * bound < excess <= bound


def test_mid_step_rule_is_second_order_and_the_step_start_rule_first_order():
    w = math.radians(30.0)
    mid = _arc_error(w, 0.2, 'mid'), _arc_error(w, 0.1, 'mid')
    start = _arc_error(w, 0.2, 'start'), _arc_error(w, 0.1, 'start')
    assert 0.22 < mid[1] / mid[0] < 0.28                # dt halved: error about 1/4
    assert 0.45 < start[1] / start[0] < 0.55            # dt halved: error about 1/2
    assert mid[0] < start[0] / 10.0


def test_mid_heading_takes_the_short_way_across_the_wrap():
    d, yaw_mid = step_displacement(math.pi - 0.05, -math.pi + 0.05, [1.0, 0.0])
    assert abs(math.remainder(yaw_mid - math.pi, 2.0 * math.pi)) < 1e-12
    assert np.allclose(d, [-1.0, 0.0], atol=1e-12)


def test_node_rotates_each_step_with_the_mid_step_heading():
    tree = ast.parse(SRC.read_text())
    fn = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == 'send_odometry')
    src = ast.unparse(fn)
    assert 'step_displacement(self.pose.rotation().yaw(), rot.yaw(), trans)' in src
    assert 'self.nav_cov.step(dt, yaw_mid, disp,' in src
    assert 'transformFrom' not in src
