"""Which sequential factor the default runs, and what the fusion profile changes.

Changed 2026-12-19 (krit tracks/sonar-main-code.md): this file used to hold fusion as the default
(odom_heading_sigma > 0, icp_covariance_scale > 1, icp_robust_c > 0 in slam.yaml, and the fusion profile
equal to slam.yaml). The operator's direction is sonar main, IMU / DVL auxiliary: the default is
ssm.sequential sonar_main (the operator's 09-11 sequential matching) with the heading factor off, and fusion
is a profile (sim_eval_fusion.yaml) that selects it. The fused values stay in slam.yaml, so selecting fused
gives the 2026-12-08 .. 12-18 graph. The v2.7 profile still carries its own fused values (read only under
fused)."""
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


def test_sonar_main_is_the_default():
    p = params('slam.yaml')
    assert p['ssm.sequential'] == 'sonar_main'
    assert p['odom_heading_sigma'] == 0.0
    assert p['slam_icp_noise'] == [0.1, 0.1, 0.01] and p['slam_odom_noise'] == [0.2, 0.2, 0.02]


def test_the_fusion_profile_selects_fused_and_turns_the_heading_factor_on():
    defaults, profile = params('slam.yaml'), params('sim_eval_fusion.yaml')
    assert profile['ssm.sequential'] == 'fused' and profile['odom_heading_sigma'] == 4.36e-3
    # the fused values themselves are slam.yaml's: the profile changes the mode and the heading factor only
    for key, value in profile.items():
        if key not in ('ssm.sequential', 'odom_heading_sigma'):
            assert defaults[key] == value, key
    assert profile['ssm.icp_covariance_scale'] > 1.0 and profile['ssm.icp_robust_c'] > 0.0


def test_the_v27_scenario_carries_its_own_fusion_values():
    v = params('v2_7_scenario_overrides.yaml')
    assert 'ssm.sequential' not in v          # runs the default, sonar_main
    assert v['odom_noise_density'] == [0.07342, 0.08034, 0.000247]
    assert v['odom_heading_sigma'] == 0.0
    assert v['ssm.icp_covariance_scale'] == 8436.1


def test_the_heading_bias_profile_turns_on_the_heading_factor_it_needs():
    # heading_bias.enable without odom_heading_sigma > 0 stops the node (test_heading_bias T13)
    h = params('heading_bias_spec.yaml')
    assert h['heading_bias.enable'] is True and h['odom_heading_sigma'] == 4.36e-3
