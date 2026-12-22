"""core/stereo_registration.py — U2 and U3 of tracks/stereo-loop-module-design.md (synthetic geometry, no images,
no GPU, no ROS).

U2 tests the visual-odometry mathematics on a synthetic scene (known pose, pixel noise), not the port from the
offline experiment (E1 does, on its recorded pairs). U3 tests the level-plane projection analytically.
"""
import numpy as np
import pytest

pytest.importorskip("cv2")

K = np.array([[417.03, 0, 320.0], [0, 417.03, 240.0], [0, 0, 1.0]])
LEFT = ((0.30, -0.06, 0.0), (1.0472, 0.0, 1.571))
RIGHT = ((0.30, 0.06, 0.0), (1.0472, 0.0, 1.571))


@pytest.fixture
def mods(load_module):
    """(visual_odometry, stereo_registration): the sibling import resolves from sys.modules, so the package
    __init__ (C++ modules) is not run."""
    vo = load_module("stonefish_slam/core/visual_odometry.py", "stonefish_slam.core.visual_odometry")
    sr = load_module("stonefish_slam/core/stereo_registration.py", "stereo_registration_under_test")
    return vo, sr


def _body_T(x, y, yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    T = np.eye(4)
    T[:2, :2] = [[c, -s], [s, c]]
    T[:2, 3] = [x, y]
    return T


def _cam_transform(T_body_b_in_a, T_bc):
    """p_camB = R p_camA + t for a body motion (body B pose in body A)."""
    return np.linalg.inv(np.linalg.inv(T_bc) @ T_body_b_in_a @ T_bc)


def _project(P, T=np.eye(4)):
    Q = P @ T[:3, :3].T + T[:3, 3]
    uv = Q[:, :2] / Q[:, 2:3]
    return uv * [K[0, 0], K[1, 1]] + [K[0, 2], K[1, 2]], Q[:, 2]


def _scene(rng, n=300):
    # points on a seabed seen by the 30-deg-down camera: depth 4-20 m, spread across the image
    u = rng.uniform(20, 620, n)
    v = rng.uniform(150, 470, n)
    z = rng.uniform(4.0, 20.0, n)
    return np.stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z], 1)


def _R_lb(roll, pitch):
    cr, sr, cp, sp = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch)
    return np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]) @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])


def _rig(vo):
    rig = vo.CameraRig(K, 640, 480, [LEFT[0], RIGHT[0]], [LEFT[1], RIGHT[1]])
    return rig, vo.se3(np.eye(3), np.array([-rig.baseline, 0.0, 0.0]))


def _pair(rng, T_rl, T_cam, sigma=0.5):
    """One synthetic keyframe pair: A stereo (left, right) and B left pixels of the same points, noisy."""
    P = _scene(rng)
    ul, _ = _project(P)
    ur, _ = _project(P, T_rl)
    ub, zb = _project(P, T_cam)
    ok = (ub[:, 0] > 0) & (ub[:, 0] < 640) & (ub[:, 1] > 0) & (ub[:, 1] < 480) & (zb > 0)
    return tuple(a[ok] + rng.normal(0, sigma, a[ok].shape) for a in (ul, ur, ub))


# ------------------------------------------------------------------ U2
def test_register_gives_the_true_pose_with_a_consistent_covariance(mods):
    """U2: 200 noisy synthetic pairs (0.5 px) — the mean NEES of the 3-DoF pose is 3 +- 0.5 (the mean of 200
    chi-square(3) values has a standard deviation sqrt(6 / 200) = 0.17; 0.5 is three of them)."""
    vo, sr = mods
    T_bc = vo.se3(vo.rpy_matrix(*LEFT[1]), np.array(LEFT[0]))
    rig, T_rl = _rig(vo)
    rng = np.random.default_rng(0)
    truth = np.array([0.7, 0.05, np.radians(4.0)])
    T_cam = _cam_transform(_body_T(*truth), T_bc)
    nees = []
    for _ in range(200):
        ul, ur, ub = _pair(rng, T_rl, T_cam)
        idx = np.arange(len(ul))
        frame = sr.stereo_frame(ul, ur, np.c_[idx, idx], K, T_rl)
        z, B, n, why = sr.register(frame, ub, np.c_[idx, idx], rig, np.eye(3), np.eye(3))
        assert why == 'ok' and n >= 6
        e = z - truth
        e[2] = (e[2] + np.pi) % (2 * np.pi) - np.pi
        nees.append(e @ np.linalg.solve(B, e))
    assert abs(np.mean(nees) - 3.0) < 0.5, np.mean(nees)


def test_register_reports_why_it_failed(mods):
    vo, sr = mods
    T_bc = vo.se3(vo.rpy_matrix(*LEFT[1]), np.array(LEFT[0]))
    rig, T_rl = _rig(vo)
    rng = np.random.default_rng(1)
    T_cam = _cam_transform(_body_T(0.7, 0.05, np.radians(4.0)), T_bc)
    ul, ur, ub = _pair(rng, T_rl, T_cam)
    idx = np.arange(len(ul))
    both = np.c_[idx, idx]
    frame = sr.stereo_frame(ul, ur, both, K, T_rl)
    I3 = np.eye(3)
    assert sr.register(None, ub, both, rig, I3, I3) == (None, None, 0, 'no_stereo')
    assert sr.register(frame, ub, both[:0], rig, I3, I3) == (None, None, 0, 'no_match')
    assert sr.register(frame, ub, both[:5], rig, I3, I3) == (None, None, 0, 'too_few')
    assert sr.stereo_frame(ul[:5], ur[:5], both[:5], K, T_rl) is None


def test_stereo_frame_drops_the_pairs_whose_rows_disagree(mods):
    vo, sr = mods
    rig, T_rl = _rig(vo)
    rng = np.random.default_rng(2)
    T_bc = vo.se3(vo.rpy_matrix(*LEFT[1]), np.array(LEFT[0]))
    ul, ur, _ = _pair(rng, T_rl, _cam_transform(_body_T(0.7, 0.05, 0.07), T_bc))
    bad = np.arange(len(ul)) % 5 == 0
    ur = ur.copy()
    ur[bad, 1] += 60.0                          # a mismatch pairs two unrelated rows
    idx = np.arange(len(ul))
    f = sr.stereo_frame(ul, ur, np.c_[idx, idx], K, T_rl)
    kept = np.zeros(len(ul), bool)
    kept[f['idx']] = True
    assert (kept & bad).sum() < 0.05 * bad.sum() and (kept & ~bad).sum() > 0.95 * (~bad).sum()
    assert f['sigma'] == pytest.approx(0.5, rel=0.2) and f['T_rl'] is T_rl
    np.testing.assert_array_equal(f['uvl'], ul[f['idx']])


# ------------------------------------------------------------------ U3
def test_level_increment_without_roll_and_pitch_is_the_body_increment(mods):
    vo, sr = mods
    T_bc = vo.se3(vo.rpy_matrix(*LEFT[1]), np.array(LEFT[0]))
    T_cam = _cam_transform(_body_T(0.8, -0.1, np.radians(7.0)), T_bc)
    np.testing.assert_allclose(sr.level_increment(T_bc, T_cam[:3, :3], T_cam[:3, 3], np.eye(3), np.eye(3)),
                               vo.body_increment(T_cam, T_bc), atol=1e-12)


def test_level_increment_is_read_in_the_level_frames_of_the_two_instants(mods):
    """Body A rolled and pitched one way, body B another, both planar motions (x, y, yaw) in the level
    plane and 0.2 m of heave: the level increment gives back exactly (x, y, yaw)."""
    vo, sr = mods
    T_bc = vo.se3(vo.rpy_matrix(*LEFT[1]), np.array(LEFT[0]))
    Ra, Rb = _R_lb(0.05, -0.08), _R_lb(-0.03, 0.06)
    x, y, psi = 0.7, 0.05, 0.07
    c, s = np.cos(psi), np.sin(psi)
    Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    T_body = vo.se3(Ra.T @ Rz @ Rb, Ra.T @ np.array([x, y, 0.2]))      # body B in body A
    T_cam = _cam_transform(T_body, T_bc)
    out = sr.level_increment(T_bc, T_cam[:3, :3], T_cam[:3, 3], Ra, Rb)
    np.testing.assert_allclose(out, (x, y, psi), atol=1e-12)
    # the body-frame increment of the same motion is not that: roll and pitch leak into it
    assert np.abs(vo.body_increment(T_cam, T_bc) - out).max() > 1e-3


def test_level_cov_without_roll_and_pitch_is_the_tangent_propagation(mods):
    vo, sr = mods
    T_bc = vo.se3(vo.rpy_matrix(*LEFT[1]), np.array(LEFT[0]))
    T_cam = _cam_transform(_body_T(0.8, -0.1, np.radians(7.0)), T_bc)
    A = np.random.default_rng(3).normal(size=(6, 6)) * 1e-2
    cov6 = A @ A.T
    f0, cov = sr.level_cov(T_bc, T_cam[:3, :3], T_cam[:3, 3], cov6, np.eye(3), np.eye(3))
    g0, cov_g = vo.propagate_tangent_cov(T_cam[:3, :3], T_cam[:3, 3], cov6, T_bc)
    np.testing.assert_allclose(f0, g0, atol=1e-12)
    np.testing.assert_allclose(cov, cov_g, rtol=1e-9, atol=1e-15)
