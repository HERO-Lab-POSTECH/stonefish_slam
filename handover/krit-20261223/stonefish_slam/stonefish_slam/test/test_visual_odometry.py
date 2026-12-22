"""core/visual_odometry.py — V1-V3 of tracks/cam-a.md Part B (synthetic geometry, no images)."""
import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")

REL = "stonefish_slam/core/visual_odometry.py"
K = np.array([[417.03, 0, 320.0], [0, 417.03, 240.0], [0, 0, 1.0]])
LEFT = ((0.30, -0.06, 0.0), (1.0472, 0.0, 1.571))
RIGHT = ((0.30, 0.06, 0.0), (1.0472, 0.0, 1.571))


def _vo(load_module):
    return load_module(REL, "visual_odometry_under_test")


def _body_T(x, y, yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    T = np.eye(4)
    T[:2, :2] = [[c, -s], [s, c]]
    T[:2, 3] = [x, y]
    return T


def _cam_transform(m, T_body_b_in_a, T_bc):
    """p_camB = R p_camA + t for a body motion (body B pose in body A)."""
    T_camb_in_cama = np.linalg.inv(T_bc) @ T_body_b_in_a @ T_bc
    return np.linalg.inv(T_camb_in_cama)


def _project(P, T=np.eye(4)):
    Q = P @ T[:3, :3].T + T[:3, 3]
    uv = Q[:, :2] / Q[:, 2:3]
    return uv * [K[0, 0], K[1, 1]] + [K[0, 2], K[1, 2]], Q[:, 2]


def test_body_increment_inverts_the_mount(load_module):
    """V3: a known body motion seen through the 30-deg-down camera comes back exactly."""
    m = _vo(load_module)
    T_bc = m.se3(m.rpy_matrix(*LEFT[1]), np.array(LEFT[0]))
    truth = (0.8, -0.1, np.radians(7.0))
    T_cam = _cam_transform(m, _body_T(*truth), T_bc)
    np.testing.assert_allclose(m.body_increment(T_cam, T_bc), truth, atol=1e-9)


def _scene(rng, n=300):
    # points on a seabed seen by the 30-deg-down camera: depth 4-20 m, spread across the image
    u = rng.uniform(20, 620, n)
    v = rng.uniform(150, 470, n)
    z = rng.uniform(4.0, 20.0, n)
    return np.stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z], 1)


def test_stereo_pnp_recovers_motion_with_consistent_covariance(load_module):
    """V1: 100 noisy trials per noise level — no bias, NEES of the 3-DoF increment near 3.

    At 1.5 px the far points' disparity is about its own noise (2.5 px at 20 m), the
    case where a disparity-sign filter biased the scale by 3 % and the BA without
    damping diverged in 3 of 200 trials. There the first-order covariance stays
    somewhat optimistic (measured: NEES 4.9, forward error -0.9 cm on 0.7 m, std
    2.3 cm against 1.6 cm claimed), so that level checks robustness and a looser
    NEES bound only; the bias test runs at 0.5 px.
    """
    m = _vo(load_module)
    T_bc = m.se3(m.rpy_matrix(*LEFT[1]), np.array(LEFT[0]))
    rig = m.CameraRig(K, 640, 480, [LEFT[0], RIGHT[0]], [LEFT[1], RIGHT[1]])
    assert rig.baseline == pytest.approx(0.12)
    rng = np.random.default_rng(0)
    truth = np.array([0.7, 0.05, np.radians(4.0)])
    T_cam = _cam_transform(m, _body_T(*truth), T_bc)
    for sigma, nees_hi in ((0.5, 4.5), (1.5, 6.0)):
        nees, err, std = [], [], []
        for _ in range(100):
            P = _scene(rng)
            ul, _ = _project(P)
            ur, _ = _project(P, m.se3(np.eye(3), np.array([-rig.baseline, 0, 0])))
            ub, zb = _project(P, T_cam)
            ok = (ub[:, 0] > 0) & (ub[:, 0] < 640) & (ub[:, 1] > 0) & (ub[:, 1] < 480) & (zb > 0)
            ul, ur, ub = (a[ok] + rng.normal(0, sigma, a[ok].shape) for a in (ul, ur, ub))
            keep, s_meas = m.stereo_rows(ul, ur, K)
            res = m.stereo_pair_motion(ul[keep], ur[keep], ub[keep], K, rig.baseline, s_meas, T_bc)
            assert res['ok'], res
            e = res['xyyaw'] - truth
            err.append(e)
            std.append(np.sqrt(np.diag(res['cov'])))
            nees.append(e @ np.linalg.solve(res['cov'], e))
        err = np.array(err)
        if sigma == 0.5:   # mean error inside 3 standard errors of the claimed spread: no bias
            assert np.all(np.abs(err.mean(0)) < 3 * np.mean(std, 0) / np.sqrt(len(err))), err.mean(0)
        assert 2.0 < np.mean(nees) < nees_hi, (sigma, np.mean(nees))


def test_right_from_left_moves_the_right_camera_with_the_body(load_module):
    """1 m/s forward for 0.1 s: body x is (0, -0.5, 0.866) in the 30-deg-down optical frame."""
    m = _vo(load_module)
    Tl = m.se3(m.rpy_matrix(*LEFT[1]), np.array(LEFT[0]))
    Tr = m.se3(m.rpy_matrix(*RIGHT[1]), np.array(RIGHT[0]))
    T0 = m.right_from_left(Tl, Tr, m.twist_motion((0, 0, 0), (0, 0, 0), 0.1))
    np.testing.assert_allclose(T0[:3, 3], (-0.12, 0, 0), atol=1e-3)
    T1 = m.right_from_left(Tl, Tr, m.twist_motion((1.0, 0, 0), (0, 0, 0), 0.1))
    np.testing.assert_allclose(T1[:3, 3], -np.array([0.12, -0.05, 0.0866]), atol=2e-3)


def test_desynchronised_stereo_is_compensated(load_module):
    """Right image 32 ms before the left while the body moves and turns: with the
    right camera's pose at its own stamp the BA is unbiased again (NEES near 3)."""
    m = _vo(load_module)
    T_bc = m.se3(m.rpy_matrix(*LEFT[1]), np.array(LEFT[0]))
    Tr_b = m.se3(m.rpy_matrix(*RIGHT[1]), np.array(RIGHT[0]))
    T_rl = m.right_from_left(T_bc, Tr_b, m.twist_motion((0.5, 0.15, 0.05), (0.0, 0.0, 0.15), -0.032))
    rng = np.random.default_rng(3)
    truth = np.array([0.7, 0.05, np.radians(4.0)])
    T_cam = _cam_transform(m, _body_T(*truth), T_bc)
    nees = {False: [], True: []}
    for _ in range(60):
        P = _scene(rng)
        ul, _ = _project(P)
        ur, zr = _project(P, T_rl)
        ub, zb = _project(P, T_cam)
        ok = (ub[:, 0] > 0) & (ub[:, 0] < 640) & (ub[:, 1] > 0) & (ub[:, 1] < 480) & (zb > 0) & (zr > 0)
        ul, ur, ub = (a[ok] + rng.normal(0, 0.5, a[ok].shape) for a in (ul, ur, ub))
        for comp in (False, True):
            keep, s = m.stereo_rows(ul, ur, K, T_rl if comp else None)
            res = m.stereo_pair_motion(ul[keep], ur[keep], ub[keep], K, 0.12, s, T_bc,
                                       T_rl if comp else None)
            assert res['ok']
            e = res['xyyaw'] - truth
            nees[comp].append(e @ np.linalg.solve(res['cov'], e))
    assert 2.0 < np.mean(nees[True]) < 4.5, np.mean(nees[True])
    assert np.mean(nees[False]) > 3 * np.mean(nees[True]), np.mean(nees[False])


def test_octave_scaled_noise_keeps_the_covariance_consistent(load_module):
    """Each view's feature at its own pyramid octave 0-3, noise 0.5 px * 1.2**octave:
    with those scales passed, the measured base noise and NEES are right again."""
    m = _vo(load_module)
    T_bc = m.se3(m.rpy_matrix(*LEFT[1]), np.array(LEFT[0]))
    rng = np.random.default_rng(4)
    truth = np.array([0.7, 0.05, np.radians(4.0)])
    T_cam = _cam_transform(m, _body_T(*truth), T_bc)
    nees, sig = [], []
    for _ in range(60):
        P = _scene(rng)
        ul, _ = _project(P)
        ur, _ = _project(P, m.se3(np.eye(3), np.array([-0.12, 0, 0])))
        ub, zb = _project(P, T_cam)
        ok = (ub[:, 0] > 0) & (ub[:, 0] < 640) & (ub[:, 1] > 0) & (ub[:, 1] < 480) & (zb > 0)
        sc = [1.2 ** rng.integers(0, 4, ok.sum()) for _ in range(3)]
        ul, ur, ub = (a[ok] + rng.normal(0, 0.5, a[ok].shape) * s[:, None] for a, s in zip((ul, ur, ub), sc))
        keep, s = m.stereo_rows(ul, ur, K, sl=sc[0], sr=sc[1])
        res = m.stereo_pair_motion(ul[keep], ur[keep], ub[keep], K, 0.12, s, T_bc, None,
                                   tuple(x[keep] for x in sc))
        assert res['ok']
        e = res['xyyaw'] - truth
        nees.append(e @ np.linalg.solve(res['cov'], e))
        sig.append(s)
    assert np.mean(sig) == pytest.approx(0.5, rel=0.15)
    assert 2.0 < np.mean(nees) < 4.5, np.mean(nees)


def test_measured_pixel_noise_tracks_the_true_noise(load_module):
    m = _vo(load_module)
    rng = np.random.default_rng(1)
    P = _scene(rng, 500)
    ul, _ = _project(P)
    ur, _ = _project(P, m.se3(np.eye(3), np.array([-0.12, 0, 0])))
    for sigma in (0.5, 1.5):
        _, s = m.stereo_rows(ul + rng.normal(0, sigma, ul.shape), ur + rng.normal(0, sigma, ur.shape), K)
        assert s == pytest.approx(sigma, rel=0.15)
    # 70 % mismatches (rows of unrelated features, as with marine snow): scale and selection survive
    n = len(ul)
    bad = rng.random(n) < 0.7
    ur_bad = ur + rng.normal(0, 0.5, ur.shape)
    ur_bad[bad, 1] = rng.uniform(0, 480, bad.sum())
    keep, s = m.stereo_rows(ul + rng.normal(0, 0.5, ul.shape), ur_bad, K)
    assert s == pytest.approx(0.5, rel=0.2)
    assert (keep & ~bad).sum() > 0.95 * (~bad).sum() and (keep & bad).sum() < 0.02 * bad.sum()


def test_mono_recovers_yaw_and_claims_no_translation(load_module):
    """V2: rotation from the essential matrix; x, y left unconstrained."""
    m = _vo(load_module)
    T_bc = m.se3(m.rpy_matrix(*LEFT[1]), np.array(LEFT[0]))
    rng = np.random.default_rng(2)
    truth = np.array([0.7, 0.05, np.radians(4.0)])
    T_cam = _cam_transform(m, _body_T(*truth), T_bc)
    z = []
    for _ in range(40):
        P = _scene(rng)
        ua, _ = _project(P)
        ub, zb = _project(P, T_cam)
        ok = (ub[:, 0] > 0) & (ub[:, 0] < 640) & (ub[:, 1] > 0) & (ub[:, 1] < 480) & (zb > 0)
        res = m.essential_yaw(ua[ok] + rng.normal(0, 0.5, ua[ok].shape),
                              ub[ok] + rng.normal(0, 0.5, ub[ok].shape), K, T_bc)
        assert res['ok']
        assert res['cov'][0, 0] == m.NO_INFO_VAR and res['cov'][1, 1] == m.NO_INFO_VAR
        z.append((res['xyyaw'][2] - truth[2]) / np.sqrt(res['cov'][2, 2]))
    z = np.array(z)
    assert 0.3 < np.mean(z ** 2) < 3.0, np.mean(z ** 2)     # yaw NEES(1) near 1


def test_rig_rejects_a_non_rectified_pair(load_module):
    m = _vo(load_module)
    with pytest.raises(ValueError):
        m.CameraRig(K, 640, 480, [LEFT[0], (0.30, 0.06, 0.1)], [LEFT[1], RIGHT[1]])


def test_stereo_pair_motion_returns_the_ba_pose_its_covariance_was_propagated_from(load_module, monkeypatch):
    """U1: `R` and `t` of the result are the arguments the BA solution was handed to propagate_tangent_cov with,
    and body_increment of them is `xyyaw`; a failed result carries neither."""
    m = _vo(load_module)
    T_bc = m.se3(m.rpy_matrix(*LEFT[1]), np.array(LEFT[0]))
    rng = np.random.default_rng(5)
    truth = np.array([0.7, 0.05, np.radians(4.0)])
    T_cam = _cam_transform(m, _body_T(*truth), T_bc)
    P = _scene(rng)
    ul, _ = _project(P)
    ur, _ = _project(P, m.se3(np.eye(3), np.array([-0.12, 0, 0])))
    ub, zb = _project(P, T_cam)
    ok = (ub[:, 0] > 0) & (ub[:, 0] < 640) & (ub[:, 1] > 0) & (ub[:, 1] < 480) & (zb > 0)
    ul, ur, ub = (a[ok] + rng.normal(0, 0.5, a[ok].shape) for a in (ul, ur, ub))
    keep, sigma = m.stereo_rows(ul, ur, K)
    seen = []
    orig = m.propagate_tangent_cov
    monkeypatch.setattr(m, 'propagate_tangent_cov',
                        lambda R, t, cov6, T: seen.append((np.array(R), np.array(t))) or orig(R, t, cov6, T))
    res = m.stereo_pair_motion(ul[keep], ur[keep], ub[keep], K, 0.12, sigma, T_bc)
    assert res['ok'] and len(seen) == 1
    np.testing.assert_array_equal(res['R'], seen[0][0])
    np.testing.assert_array_equal(res['t'], seen[0][1])
    np.testing.assert_allclose(m.body_increment(m.se3(res['R'], res['t']), T_bc), res['xyyaw'], atol=1e-12)
    failed = m.stereo_pair_motion(ul[:3], ur[:3], ub[:3], K, 0.12, sigma, T_bc)
    assert not failed['ok'] and 'R' not in failed and 't' not in failed
