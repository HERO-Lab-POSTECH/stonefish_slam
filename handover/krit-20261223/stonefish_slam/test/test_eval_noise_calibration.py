"""Noise-model calibration (stonefish_slam/eval/noise_calibration.py) on synthetic data.

Each estimator is checked by drawing errors from the model it assumes with a
known parameter and recovering that parameter; expected values come from the
generator, not from the code under test.
"""
import math

import numpy as np
import pytest

from stonefish_slam.eval.noise_calibration import (
    CHI2_3_MEDIAN, calibrate, icp_scale_from_innovation, icp_scale_from_nees, increment_error,
    nav_noise_density, parse_kf_line, se2_between, se2_log)


def se2_exp(v):
    """Inverse of the SE(2) logarithm: t = V(w) v_xy."""
    vx, vy, w = v
    if abs(w) < 1e-10:
        return np.array([vx, vy, w])
    s, one_c = math.sin(w), 1.0 - math.cos(w)
    return np.array([(s * vx - one_c * vy) / w, (one_c * vx + s * vy) / w, w])


def se2_compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]])


def random_spd(rng, scales):
    a = rng.normal(size=(3, 3)) * 0.3 + np.eye(3)
    d = np.diag(np.sqrt(scales))
    return d @ (a @ a.T) @ d


def test_chi2_3_median_from_closed_form_cdf():
    # chi2 with 3 dof: F(x) = erf(sqrt(x/2)) - sqrt(2x/pi) exp(-x/2)
    x = CHI2_3_MEDIAN
    cdf = math.erf(math.sqrt(x / 2)) - math.sqrt(2 * x / math.pi) * math.exp(-x / 2)
    assert cdf == pytest.approx(0.5, abs=1e-12)


def test_se2_log_inverts_exp_and_handles_pure_translation():
    rng = np.random.default_rng(0)
    for _ in range(50):
        v = rng.normal(size=3) * [2.0, 2.0, 1.0]
        assert np.allclose(se2_log(se2_exp(v)), v, atol=1e-12)
    assert np.allclose(se2_log([1.5, -0.5, 0.0]), [1.5, -0.5, 0.0])
    # tiny rotations, where 1 - cos(w) underflows to 0, stay finite and continuous
    for w in (1e-9, -3e-8, 1e-6, 2e-4):
        v = rng.normal(size=2)
        out = se2_log(se2_exp([v[0], v[1], w]))
        assert np.all(np.isfinite(out)) and np.allclose(out, [v[0], v[1], w], atol=1e-12)
    # quarter turn while moving 1 m forward along the arc of radius 2/pi: v = (1, 0, pi/2)
    r = 2 / math.pi
    assert np.allclose(se2_log([r, r, math.pi / 2]), [1.0, 0.0, math.pi / 2])


def test_se2_between_is_relative_pose():
    a = np.array([1.0, 2.0, math.pi / 2])
    b = np.array([1.0, 5.0, math.pi / 2 + 0.1])
    # b is 3 m straight ahead of a (a faces +y)
    assert np.allclose(se2_between(a, b), [3.0, 0.0, 0.1])
    assert np.allclose(increment_error(se2_between(a, b), se2_between(a, b)), 0.0)


def test_nav_noise_density_recovers_random_walk():
    rng = np.random.default_rng(1)
    q = np.array([0.1, 0.08, 0.003])
    dts = rng.uniform(0.5, 6.0, size=20000)
    e = rng.normal(size=(dts.size, 3)) * q * np.sqrt(dts)[:, None]
    assert np.allclose(nav_noise_density(e, dts), q, rtol=0.03)


def test_icp_scale_from_nees_recovers_scale():
    rng = np.random.default_rng(2)
    alpha = 9000.0
    covs = [random_spd(rng, [1e-5, 1e-5, 1e-8]) for _ in range(4000)]
    errs = [rng.multivariate_normal(np.zeros(3), alpha * c) for c in covs]
    assert icp_scale_from_nees(errs, covs) == pytest.approx(alpha, rel=0.06)


def test_icp_scale_from_innovation_recovers_scale_without_reference():
    rng = np.random.default_rng(3)
    alpha, q = 6000.0, np.array([0.1, 0.08, 0.003])
    icp_covs = [random_spd(rng, [2e-6, 2e-6, 2e-9]) for _ in range(4000)]
    nav_covs = [np.diag(q ** 2 * dt) for dt in rng.uniform(1.0, 5.0, size=4000)]
    nu = [rng.multivariate_normal(np.zeros(3), alpha * ci + cn) for ci, cn in zip(icp_covs, nav_covs)]
    assert icp_scale_from_innovation(nu, icp_covs, nav_covs) == pytest.approx(alpha, rel=0.15)


def test_icp_scale_from_innovation_floor_when_navigation_explains_everything():
    rng = np.random.default_rng(4)
    nav_covs = [np.diag([0.01, 0.01, 1e-5])] * 2000
    nu = [rng.multivariate_normal(np.zeros(3), 0.25 * c) for c in nav_covs]   # smaller than nav alone
    icp_covs = [np.eye(3) * 1e-6] * 2000
    assert icp_scale_from_innovation(nu, icp_covs, nav_covs, lo=1e-6) == 1e-6


def _kf_line(src, t_src, nav, icp, cov, accepted=1):
    p = ','.join(f'{v:.6f}' for v in nav)
    i = ','.join(f'{v:.6f}' for v in icp)
    c = ','.join(f'{v:.4e}' for v in (cov[0, 0], cov[0, 1], cov[0, 2], cov[1, 1], cov[1, 2], cov[2, 2]))
    return (f"[slam_node-1] [INFO] [1.0] [slam_node]: [INSTR] kf src={src} tgt={src - 1} "
            f"t_src={int(t_src * 1e9)} t_tgt={int((t_src - 2.0) * 1e9)} nav={p} icp={i} seed={p} seed_src=fft "
            f"accepted={accepted} status=SUCCESS hcov={c} hn=100 hsig=0.0100 lcov={c} ln=100 lsig=0.0100")


def test_parse_kf_line_reads_the_node_format():
    cov = np.array([[2e-5, 1e-6, 0.0], [1e-6, 3e-5, 2e-7], [0.0, 2e-7, 1e-8]])
    r = parse_kf_line(_kf_line(7, 100.0, [1.0, 0.1, 0.02], [1.01, 0.09, 0.021], cov))
    assert (r['src'], r['tgt'], r['accepted'], r['seed_src']) == (7, 6, True, 'fft')
    assert r['t_src'] - r['t_tgt'] == pytest.approx(2.0)
    assert np.allclose(r['icp'], [1.01, 0.09, 0.021])
    assert np.allclose(r['cov_p2l'], cov, rtol=1e-4)
    assert parse_kf_line('[INSTR] counters kf=3') is None
    nan_line = _kf_line(8, 102.0, [1, 0, 0], [1, 0, 0], cov).replace(
        'lcov=' + ','.join(f'{v:.4e}' for v in (cov[0, 0], cov[0, 1], cov[0, 2], cov[1, 1], cov[1, 2], cov[2, 2])),
        'lcov=nan,nan,nan,nan,nan,nan')
    assert parse_kf_line(nan_line)['cov_p2l'] is None


def test_calibrate_end_to_end_and_window():
    rng = np.random.default_rng(5)
    q, alpha, dt = np.array([0.1, 0.08, 0.003]), 8000.0, 2.0
    recs, ref = [], []
    for k in range(3000):
        z = np.array([1.0, 0.0, rng.normal() * 0.05])
        cov = random_spd(rng, [2e-6, 2e-6, 2e-9])
        nav = se2_compose(z, se2_exp(rng.normal(size=3) * q * math.sqrt(dt)))   # z * exp(e)
        icp = se2_compose(z, se2_exp(rng.multivariate_normal(np.zeros(3), alpha * cov)))
        recs.append(dict(src=k + 1, tgt=k, t_src=dt * (k + 1), t_tgt=dt * k, nav=nav, icp=icp,
                         seed=nav, seed_src='fft', accepted=True, cov_p2p=cov, cov_p2l=cov))
        ref.append(z)
    out = calibrate(recs, ref)
    assert np.allclose(out['q_reference'], q, rtol=0.06)
    assert out['alpha_p2l_reference'] == pytest.approx(alpha, rel=0.08)
    assert out['alpha_p2l_innovation'] == pytest.approx(alpha, rel=0.2)
    assert calibrate(recs, ref, t1=dt * 1000)['n_records'] == 1000
    with pytest.raises(ValueError):
        calibrate(recs)
    # a sensor-spec q needs no reference at all
    assert calibrate(recs, q=q)['alpha_p2l_innovation'] == pytest.approx(alpha, rel=0.2)
