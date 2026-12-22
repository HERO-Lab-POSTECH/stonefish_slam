"""Trajectory metrics (stonefish_slam/eval/trajectory.py) against hand-computed values.

Every expected number below is derived in the comment next to it from the
synthetic trajectory, not read off the code's output.
"""
import numpy as np
import pytest

REL = "stonefish_slam/eval/trajectory.py"


@pytest.fixture
def tr(load_module):
    return load_module(REL, "eval_trajectory_under_test")


def _line(scale=1.0, n=101, rate=10):
    """Ground truth x = t (1 m/s along x), estimate x = scale * t; sampled at `rate` Hz."""
    t = np.arange(0, (n - 1) * rate + 1) / rate          # 0 .. n-1 s
    gt = np.column_stack([t, t, 0 * t, 0 * t, 0 * t])
    est = np.column_stack([t, scale * t, 0 * t, 0 * t, 0 * t])
    return est, gt


def test_identical_trajectories_score_zero(tr):
    est, gt = _line(1.0)
    r = tr.evaluate(est, gt)
    for mode in tr.ALIGNMENTS:
        m = r[mode]
        assert m['ate_rmse'] == pytest.approx(0.0, abs=1e-12)
        assert m['N1_final_over_gtlen_pct'] == pytest.approx(0.0, abs=1e-12)
        assert m['yaw_rmse_deg'] == pytest.approx(0.0, abs=1e-12)
        assert m['Rloc_0.25'] == 1.0


def test_scale_error_on_a_line(tr):
    # x_est = 1.008 t: error 0.008 t on the 1 s grid t = 0..100.
    est, gt = _line(1.008)
    r = tr.evaluate(est, gt)
    assert r['n_grid'] == 101
    m = r['first']
    assert m['len_gt'] == pytest.approx(100.0)
    assert m['final_err'] == pytest.approx(0.8)                    # 0.008 * 100
    assert m['N1_final_over_gtlen_pct'] == pytest.approx(0.8)      # 0.8 m / 100 m
    # RMSE = 0.008 * sqrt(mean t^2), mean t^2 = sum_{k=0}^{100} k^2 / 101 = 3350
    assert m['ate_rmse'] == pytest.approx(0.008 * np.sqrt(3350.0))
    # every segment of length L is 1.008 L long in the estimate: 0.8 %
    for length in (5, 10, 20, 50):
        assert m[f'rte_{length}'] == pytest.approx(0.8)
        assert m[f'rte_{length}_n'] == 101 - length                # starts 0 .. 100-L
    assert m['N2_mean_pct'] == pytest.approx(0.8)
    assert m['N3_mean_err_over_dist_pct'] == pytest.approx(0.8)    # 0.008 t / t
    # recall: 0.008 t <= tau  <=>  t <= 125 tau; heading is exact
    assert m['Rloc_0.25'] == pytest.approx(32 / 101)               # t = 0..31
    assert m['Rloc_0.5'] == pytest.approx(63 / 101)                # t = 0..62
    assert m['Rloc_1.0'] == pytest.approx(1.0)
    assert m['yaw_rmse_deg'] == pytest.approx(0.0, abs=1e-12)


def _arc():
    """Circle of radius 20 m at 0.05 rad/s for 100 s, heading along the tangent, 10 Hz."""
    t = np.arange(0, 1001) / 10.0
    a = 0.05 * t
    x, y = 20 * np.sin(a), 20 * (1 - np.cos(a))
    return np.column_stack([t, x, y, 0 * t, a])


def test_rigid_offset_is_removed_by_first_pose_and_umeyama(tr):
    gt = _arc()
    th, off = np.radians(30.0), np.array([5.0, -3.0])
    c, s = np.cos(th), np.sin(th)
    xy = gt[:, 1:3] @ np.array([[c, -s], [s, c]]).T + off
    est = np.column_stack([gt[:, 0], xy, gt[:, 3], gt[:, 4] + th])
    r = tr.evaluate(est, gt)
    for mode in ('first', 'umeyama'):
        assert r[mode]['ate_max'] == pytest.approx(0.0, abs=1e-9)
        assert r[mode]['yaw_rmse_deg'] == pytest.approx(0.0, abs=1e-9)
    # unaligned: the start alone is |off| away
    assert r['none']['ate_max'] >= np.linalg.norm(off) - 1e-9
    # relative errors do not depend on the alignment
    for length in (5, 10, 20, 50):
        assert r['none'][f'rte_{length}'] == pytest.approx(0.0, abs=1e-9)


def test_heading_error_alone_drives_recall(tr):
    gt = _arc()
    for deg, recall in ((3.0, 1.0), (6.0, 0.0)):
        est = gt.copy()
        est[:, 4] += np.radians(deg)
        m = tr.evaluate(est, gt, alignments=('none',))['none']
        assert m['ate_max'] == pytest.approx(0.0, abs=1e-12)
        assert m['yaw_rmse_deg'] == pytest.approx(deg)
        assert m['Rloc_0.25'] == recall                            # 5 deg heading tolerance


def test_heading_wraps_through_pi(tr):
    t = np.arange(0, 201) / 10.0
    yaw = tr.wrap_angle(np.pi - 0.5 + 0.05 * t)                    # crosses +pi -> -pi at t = 10
    gt = np.column_stack([t, t, 0 * t, 0 * t, yaw])
    m = tr.evaluate(gt.copy(), gt)['first']
    assert m['yaw_rmse_deg'] == pytest.approx(0.0, abs=1e-9)


def test_window_limits_the_grid(tr):
    est, gt = _line(1.0)
    r = tr.evaluate(est, gt, t0=10.2, t1=40.0)
    assert r['window_s'] == [11.0, 40.0]
    assert r['n_grid'] == 30


def test_unknown_alignment_is_rejected(tr):
    est, gt = _line(1.0)
    with pytest.raises(ValueError):
        tr.evaluate(est, gt, alignments=('sim3',))


def test_umeyama_recovers_known_transform(tr):
    rng = np.random.default_rng(0)
    src = rng.normal(size=(50, 2)) * 10
    th, t = 0.7, np.array([3.0, -2.0])
    c, s = np.cos(th), np.sin(th)
    dst = src @ np.array([[c, -s], [s, c]]).T + t
    th_hat, t_hat = tr.umeyama_se2(src, dst)
    assert th_hat == pytest.approx(th)
    assert t_hat == pytest.approx(t)


def test_improvement_over_reference_is_one_minus_mean_error_ratio():
    from stonefish_slam.eval.trajectory import improvement_over_reference
    assert improvement_over_reference({'ate_mean': 0.7}, {'ate_mean': 1.0}) == pytest.approx(0.3)
    assert improvement_over_reference({'ate_mean': 1.5}, {'ate_mean': 1.0}) == pytest.approx(-0.5)
    assert np.isnan(improvement_over_reference({'ate_mean': 1.0}, {'ate_mean': 0.0}))
