"""Fusion is the default (2026-12-08, tracks/eval-loc.md §12): the shared evaluation profile equals the
defaults, and the v2.7 scenario carries its own calibrated values (no datasheet for /lig_nav)."""
import pathlib

import pytest

yaml = pytest.importorskip('yaml')
REPO = pathlib.Path(__file__).resolve().parents[2]


def params(name):
    with open(REPO / 'config' / name) as fh:
        d = yaml.safe_load(fh)
    return flat(d[next(iter(d))]['ros__parameters'])


def flat(d, prefix=''):
    out = {}
    for k, v in d.items():
        if isinstance(v, dict):
            out.update(flat(v, prefix + k + '.'))
        else:
            out[prefix + k] = v
    return out


def test_fusion_is_the_default():
    p = params('slam.yaml')
    assert p['ssm.fuse_odometry'] is True
    assert p['ssm.icp_covariance'] == 'point_to_line'
    assert p['odom_covariance'] == 'random_walk'
    assert p['odom_heading_sigma'] > 0.0 and p['ssm.icp_covariance_scale'] > 1.0 and p['ssm.icp_robust_c'] > 0.0


def test_the_shared_evaluation_profile_equals_the_defaults():
    defaults, profile = params('slam.yaml'), params('sim_eval_fusion.yaml')
    for key, value in profile.items():
        assert defaults[key] == value, key


def test_the_v27_scenario_carries_its_own_fusion_values():
    v = params('v2_7_scenario_overrides.yaml')
    assert v['odom_noise_density'] == [0.07342, 0.08034, 0.000247]
    assert v['odom_heading_sigma'] == 0.0
    assert v['ssm.icp_covariance_scale'] == 8436.1
