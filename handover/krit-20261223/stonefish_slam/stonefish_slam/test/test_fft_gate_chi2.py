"""FFT seed gate: chi-square test of FFT - navigation on both covariances (replaces the fixed
fft_localization.max_position_error), its single confidence, and its wiring in slam.py.

Expected values are closed forms (Mahalanobis distance of diagonal covariances, chi-square
quantiles), not outputs of the code under test.

Changed 2026-12-19 (krit tracks/sonar-main-code.md): the gate's navigation covariance is the graph's
navigation model, which now depends on ssm.sequential. The default sonar_main uses slam_odom_noise
(0.2 m per keyframe pair), so an FFT seed 0.3 m off dead reckoning is kept; the old test held only the
fused case (navigation at mm, the same seed rejected), which stays below as the fused case.
"""
import ast
import importlib.util
import pathlib
import sys

import numpy as np
import pytest
from scipy.stats import chi2


def _by_path(rel, name):
    """A pure core module by file path, as conftest's load_module does: stonefish_slam.core's __init__
    imports rclpy (mapping_2d), which the CI runner does not have."""
    spec = importlib.util.spec_from_file_location(name, str(pathlib.Path(__file__).resolve().parents[2] / rel))
    mod = sys.modules[name] = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


agreement_d2 = _by_path('stonefish_slam/core/nav_covariance.py', 'nav_covariance_under_test').agreement_d2

PKG = pathlib.Path(__file__).resolve().parents[1]
CFG = PKG.parent / 'config'
Q99_2 = chi2.ppf(0.99, 2)          # 9.2103...


def _tree(name):
    return ast.parse((PKG / 'core' / name).read_text())


def test_agreement_d2_closed_form():
    # e = (0.3, -0.4), S = diag(0.01 + 0.03, 0.02 + 0.02) -> 0.09 / 0.04 + 0.16 / 0.04 = 6.25
    d2 = agreement_d2((1.3, 0.6), np.diag([0.01, 0.02]), (1.0, 1.0), np.diag([0.03, 0.02]))
    assert d2 == pytest.approx(6.25)
    # not positive definite / not finite -> inf, so the gate rejects
    assert agreement_d2((0, 0), np.zeros((2, 2)), (0, 0), np.zeros((2, 2))) == float('inf')
    assert agreement_d2((0, 0), np.full((2, 2), np.nan), (0, 0), np.eye(2)) == float('inf')


def test_gate_follows_the_navigation_model_of_the_mode():
    fft_cov = np.diag([0.05 ** 2, 0.05 ** 2])            # FFT translation sigma 5 cm
    fft, nav = (1.0, 0.0), (1.0, 0.3)                    # 0.3 m apart across track
    # sonar_main (default): the navigation increment is slam_odom_noise, read from slam.yaml
    import yaml
    with open(CFG / 'slam.yaml') as fh:
        p = next(iter(yaml.safe_load(fh).values()))['ros__parameters']
    assert p['ssm']['sequential'] == 'sonar_main'
    nav_main = np.diag(np.square(p['slam_odom_noise'][:2]))
    assert agreement_d2(fft, fft_cov, nav, nav_main) == pytest.approx(0.09 / (0.0025 + 0.04))
    assert agreement_d2(fft, fft_cov, nav, nav_main) < Q99_2        # kept: the seed may disagree by ~0.6 m
    # fused: the navigation increment at mm (DVL valid) rejects the same seed, a DVL outage keeps it
    nav_ok = np.diag([0.015 ** 2, 0.015 ** 2])           # navigation increment, DVL valid
    nav_lost = np.diag([5.0 ** 2, 5.0 ** 2])             # after tens of seconds of held velocity
    assert agreement_d2(fft, fft_cov, nav, nav_ok) == pytest.approx(0.09 / (0.0025 + 0.000225))
    assert agreement_d2(fft, fft_cov, nav, nav_ok) > Q99_2          # rejected: navigation trusted
    assert agreement_d2(fft, fft_cov, nav, nav_lost) < Q99_2        # kept: navigation lost


def test_gate_boundary_is_the_chi2_quantile():
    s2 = 0.01                                            # summed variance per axis
    r = np.sqrt(Q99_2 * s2)                              # distance at which d2 == chi2_2(0.99)
    cov = np.diag([s2 / 2, s2 / 2])
    assert agreement_d2((r * (1 - 1e-6), 0.0), cov, (0.0, 0.0), cov) < Q99_2
    assert agreement_d2((r * (1 + 1e-6), 0.0), cov, (0.0, 0.0), cov) > Q99_2


def test_one_confidence_and_no_fixed_position_threshold():
    src = (PKG / 'core' / 'slam.py').read_text()
    assert "fft_localization.max_position_error" not in src
    assert 'max_position_error:' not in (CFG / 'slam.yaml').read_text()
    assert 'fft_localization.max_position_error:' not in (CFG / 'real_bag_overrides.yaml').read_text()
    tree = _tree('slam.py')
    # the gate quantile is chi2.ppf(<loop.confidence>, 2) and loop.confidence is the only level read
    ppf = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
           and n.func.attr == 'ppf' and isinstance(n.func.value, ast.Name) and n.func.value.id == 'chi2']
    assert len(ppf) == 1
    arg = ppf[0].args[0]
    assert 'loop.confidence' in ast.unparse(arg)
    assert isinstance(ppf[0].args[1], ast.Constant) and ppf[0].args[1].value == 2
    reads = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
             and n.func.attr == 'get_parameter' and n.args and isinstance(n.args[0], ast.Constant)
             and 'confidence' in str(n.args[0].value)]
    assert {r.args[0].value for r in reads} == {'loop.confidence'}


def test_gate_uses_the_navigation_increment_covariance_of_the_graph():
    tree = _tree('slam.py')
    fns = {n.name: n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef)}
    # one source of the increment covariance for the factor and for the gate
    def calls(fn, name):
        return [n for n in ast.walk(fns[fn]) if isinstance(n, ast.Call)
                and (getattr(n.func, 'attr', None) == name or getattr(n.func, 'id', None) == name)]
    assert calls('_odometry_noise_model', '_navigation_increment_cov')
    assert calls('_navigation_increment_cov', 'increment_position_covariance')
    # every call of validate_fft_with_odom passes a covariance (3rd positional argument)
    v = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
         and n.func.attr == 'validate_fft_with_odom']
    assert len(v) == 2 and all(len(c.args) >= 3 for c in v)
    # the gate decides on agreement_d2 against the quantile, not on the metric distance
    body = ast.unparse(fns['validate_fft_with_odom'])
    assert 'agreement_d2(' in body and 'self.fft_pos_chi2' in body
    assert 'self.fft_max_pos_error' not in ast.unparse(tree)
