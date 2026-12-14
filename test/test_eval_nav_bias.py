"""Dead-reckoning bias injection (stonefish_slam/eval/nav_bias.py) on synthetic routes.

Expected values come from plane geometry of the route, not from the code under test.
"""
import math

import numpy as np
import pytest

from stonefish_slam.eval.nav_bias import (
    DVL_SCALE, HEADING_BOUND, HEADING_DRIFT, apply_dvl_outage, apply_nav_bias, biased_increment,
    realisations)
from stonefish_slam.eval.noise_calibration import se2_between
from stonefish_slam.eval.trajectory import wrap_angle

ZERO = dict(s=0.0, b0=0.0, a1=0.0, phi=0.0, d=0.0)


def straight(length=100.0, n=1001, yaw=0.0):
    t = np.linspace(0.0, 500.0, n)
    r = np.linspace(0.0, length, n)
    return np.stack([t, r * math.cos(yaw), r * math.sin(yaw), np.full(n, 2.5), np.full(n, yaw)], axis=1)


def out_and_back(length=100.0, n=1001):
    """East for `length` m, then west back to the start (a lawnmower's two legs)."""
    a = straight(length, n, 0.0)
    a[-1, 4] = math.pi             # turns on the spot at the end, so each step starts on its leg's heading
    b = straight(length, n, math.pi)
    b[:, 0] += a[-1, 0] + 0.5
    b[:, 1:3] += a[-1, 1:3]
    return np.vstack([a, b[1:]])


def test_realisations_follow_the_datasheet_magnitudes_and_the_seed():
    for mode in ('constant', 'deviation'):
        r = realisations(mode, 8, seed=3)
        assert r == realisations(mode, 8, seed=3)
        assert all(abs(abs(b['s']) - DVL_SCALE) < 1e-15 and abs(abs(b['d']) - HEADING_DRIFT) < 1e-18 for b in r)
        signs = {(np.sign(b['s']), np.sign(b['d']), np.sign(b['b0'] if mode == 'constant' else 1.0)) for b in r}
        assert len(signs) == (8 if mode == 'constant' else 4)
    c, d = realisations('constant', 4, 0), realisations('deviation', 4, 0)
    assert all(abs(abs(b['b0']) - HEADING_BOUND) < 1e-15 and b['a1'] == 0.0 for b in c)
    assert all(b['b0'] == 0.0 and abs(b['a1'] - HEADING_BOUND) < 1e-15 and 0 <= b['phi'] < 2 * math.pi for b in d)
    with pytest.raises(ValueError):
        realisations('gyro', 1)


def test_scale_multiplies_every_magnitude_and_keeps_signs_and_phase():
    for mode in ('constant', 'deviation'):
        one, four = realisations(mode, 8, seed=3), realisations(mode, 8, seed=3, scale=4.0)
        for a, b in zip(one, four):
            for key in ('s', 'b0', 'a1', 'd'):
                assert b[key] == pytest.approx(4.0 * a[key], rel=1e-15, abs=0.0)
            assert b['phi'] == a['phi']
    assert realisations('deviation', 3, 1, scale=1.0) == realisations('deviation', 3, 1)
    for bad in (0.0, -2.0, float('nan')):
        with pytest.raises(ValueError):
            realisations('deviation', 1, 0, scale=bad)


def test_zero_bias_returns_the_recorded_trajectory():
    tr = out_and_back()
    out = apply_nav_bias(tr, ZERO)
    assert np.allclose(out[:, :4], tr[:, :4], atol=1e-9)
    assert np.allclose(wrap_angle(out[:, 4] - tr[:, 4]), 0.0, atol=1e-12)      # pi and -pi are one heading


def test_constant_heading_bias_and_scale_on_a_straight_line():
    tr = straight(100.0)
    b0 = math.radians(0.25)
    out = apply_nav_bias(tr, dict(ZERO, b0=b0))
    # the whole 100 m displacement is rotated by b0: end error = 2 L sin(b0 / 2)
    assert np.hypot(*(out[-1, 1:3] - tr[-1, 1:3])) == pytest.approx(2 * 100.0 * math.sin(b0 / 2), rel=1e-9)
    assert out[-1, 4] == pytest.approx(b0)
    out = apply_nav_bias(tr, dict(ZERO, s=0.002))
    assert out[-1, 1] == pytest.approx(100.2, rel=1e-12)
    assert out[-1, 3] == tr[-1, 3]                     # depth untouched


def test_constant_bias_cancels_on_out_and_back_but_deviation_accumulates():
    tr = out_and_back(100.0)
    out = apply_nav_bias(tr, dict(ZERO, b0=math.radians(0.25)))
    assert np.hypot(*(out[-1, 1:3] - tr[-1, 1:3])) < 1e-9          # net displacement 0
    a1 = math.radians(0.25)
    out = apply_nav_bias(tr, dict(ZERO, a1=a1, phi=0.0))
    # east leg turned by +a1, west leg by -a1: both lateral errors to +y, 2 L sin(a1) in total
    err = out[-1, 1:3] - tr[-1, 1:3]
    assert err[0] == pytest.approx(0.0, abs=1e-9)
    assert err[1] == pytest.approx(2 * 100.0 * math.sin(a1), rel=1e-9)


def test_constant_heading_bias_is_removed_by_first_pose_alignment():
    """b0 rotates the whole trajectory about its start; the evaluation's first-pose alignment
    rotates it back, so only scale and drift (and the deviation) reach the metrics."""
    from stonefish_slam.eval.trajectory import evaluate
    tr = out_and_back(100.0)
    tr[1001:, 2] += 10.0 * np.sin(np.linspace(0, 3, len(tr) - 1001))     # not a pure line
    m = evaluate(apply_nav_bias(tr, dict(ZERO, b0=math.radians(0.25))), tr)['first']
    assert m['ate_rmse'] < 1e-6
    m = evaluate(apply_nav_bias(tr, dict(ZERO, a1=math.radians(0.25), phi=0.3)), tr)['first']
    assert m['ate_rmse'] > 0.1


def test_biased_course_follows_the_biased_heading():
    """Frame check for this consumer of /dead_reck/odom (test_dead_reckoning_depth_frame): the
    recorded rows move along their heading, (cos yaw, sin yaw) in the x-y plane, so the biased rows
    must move along the biased heading; depth (NED, positive down) is copied."""
    tr = straight(50.0, 501, yaw=1.2)
    tr[:, 3] = np.linspace(2.0, 6.0, len(tr))
    bias = dict(s=-0.002, b0=math.radians(0.25), a1=math.radians(0.25), phi=0.4, d=HEADING_DRIFT)
    out = apply_nav_bias(tr, bias)
    course = np.arctan2(np.diff(out[:, 2]), np.diff(out[:, 1]))
    assert np.allclose(wrap_angle(course - out[:-1, 4]), 0.0, atol=1e-9)
    assert np.array_equal(out[:, 3], tr[:, 3])


def test_dvl_outage_keeps_the_last_valid_body_velocity():
    # constant speed on a constant turn: holding the body velocity changes nothing
    t = np.arange(0.0, 200.0, 0.2)
    yaw = 0.01 * t
    x = np.cumsum(np.r_[0.0, 0.375 * 0.2 * np.cos(yaw[:-1])])
    y = np.cumsum(np.r_[0.0, 0.375 * 0.2 * np.sin(yaw[:-1])])
    tr = np.stack([t, x, y, np.zeros_like(t), yaw], 1)
    out, valid = apply_dvl_outage(tr, 50.0, 30.0)
    assert np.allclose(out, tr, atol=1e-9)
    assert valid.sum() == len(t) - 1 - 150 and not valid[(t[1:] > 50.0) & (t[1:] <= 80.0)].any()
    # the vehicle halves its speed inside the outage: the held velocity overshoots by v/2 * 30 s
    sp = np.where((t[:-1] >= 50.0) & (t[:-1] < 80.0), 0.1875, 0.375)
    st = straight(1.0, len(t))
    st[:, 0] = t
    st[:, 1] = np.r_[0.0, np.cumsum(sp * 0.2)]
    out, _ = apply_dvl_outage(st, 50.0, 30.0)
    assert out[-1, 1] - st[-1, 1] == pytest.approx(0.1875 * 30.0, rel=1e-6)


def test_biased_increment_adds_only_the_injected_error():
    tr = out_and_back(100.0)
    bias = dict(s=0.002, b0=0.0, a1=math.radians(0.25), phi=1.0, d=HEADING_DRIFT)
    tb = apply_nav_bias(tr, bias)
    t0, t1 = 400.0, 700.0
    z_logged = np.array([0.31, -0.02, 0.004])                  # any logged value
    assert np.allclose(biased_increment(z_logged, tr, tr, t0, t1), z_logged, atol=1e-12)
    u = se2_between(*(np.array([np.interp(t, tr[:, 0], tr[:, k]) for k in (1, 2, 4)]) for t in (t0, t1)))
    b = se2_between(*(np.array([np.interp(t, tb[:, 0], tb[:, k]) for k in (1, 2, 4)]) for t in (t0, t1)))
    assert np.allclose(biased_increment(u, tr, tb, t0, t1), b, atol=1e-9)
