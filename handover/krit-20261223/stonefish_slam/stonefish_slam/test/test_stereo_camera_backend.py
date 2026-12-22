"""core/stereo_camera_backend.py — U4 and U5 of tracks/stereo-loop-module-design.md, with a fake feature front end
on a synthetic stereo scene (no learned model, no GPU, no ROS).
"""
from types import SimpleNamespace

import numpy as np
import pytest

gtsam = pytest.importorskip('gtsam')
pytest.importorskip('cv2')

K = np.array([[417.03, 0, 320.0], [0, 417.03, 240.0], [0, 0, 1.0]])
LEFT = ((0.30, -0.06, 0.0), (1.0472, 0.0, 1.571))
RIGHT = ((0.30, 0.06, 0.0), (1.0472, 0.0, 1.571))


@pytest.fixture
def mods(load_module):
    vo = load_module('stonefish_slam/core/visual_odometry.py', 'stonefish_slam.core.visual_odometry')
    sr = load_module('stonefish_slam/core/stereo_registration.py', 'stonefish_slam.core.stereo_registration')
    cpr = load_module('stonefish_slam/core/camera_place_recognition.py', 'camera_place_recognition_under_test')
    be = load_module('stonefish_slam/core/stereo_camera_backend.py', 'stereo_camera_backend_under_test')
    return vo, sr, cpr, be


class FakeFront:
    """Keypoints and ids come with the 'image' (a dict); two keypoints match when their ids are equal."""

    def __init__(self):
        self.extracted = 0

    def extract(self, img):
        self.extracted += 1
        return SimpleNamespace(kp=np.asarray(img['kp'], np.float64), desc=np.asarray(img['ids']))

    def match(self, fa, fb):
        ids, ia, ib = np.intersect1d(fa.desc, fb.desc, return_indices=True)
        return np.c_[ia, ib].astype(np.int32), np.ones(len(ids), np.float32)

    def conditions(self):
        return dict(detector='fake', weights='w0')


def _scene(rng, n=250):
    u = rng.uniform(20, 620, n)
    v = rng.uniform(150, 470, n)
    z = rng.uniform(4.0, 20.0, n)
    return np.stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z], 1)


def _project(P, T=np.eye(4)):
    Q = P @ T[:3, :3].T + T[:3, 3]
    uv = Q[:, :2] / Q[:, 2:3]
    return uv * [K[0, 0], K[1, 1]] + [K[0, 2], K[1, 2]], Q[:, 2]


def _setup(mods, sigma_cov=21.36):
    vo, sr, cpr, be = mods
    rig = vo.CameraRig(K, 640, 480, [LEFT[0], RIGHT[0]], [LEFT[1], RIGHT[1]])
    T_rl = vo.se3(np.eye(3), np.array([-rig.baseline, 0.0, 0.0]))
    T_bc = rig.T_bc[0]
    truth = np.array([0.7, 0.05, np.radians(4.0)])
    c, s = np.cos(truth[2]), np.sin(truth[2])
    T_body = np.eye(4)
    T_body[:2, :2] = [[c, -s], [s, c]]
    T_body[:2, 3] = truth[:2]
    T_cam = np.linalg.inv(np.linalg.inv(T_bc) @ T_body @ T_bc)                      # p_B = R p_A + t
    rng = np.random.default_rng(0)
    P = _scene(rng)
    ul, _ = _project(P)
    ur, _ = _project(P, T_rl)
    ub, zb = _project(P, T_cam)
    ok = (ub[:, 0] > 0) & (ub[:, 0] < 640) & (ub[:, 1] > 0) & (ub[:, 1] < 480) & (zb > 0)
    ul, ur, ub = (a[ok] + rng.normal(0, 0.5, a[ok].shape) for a in (ul, ur, ub))
    ids = np.arange(len(ul))
    backend = be.StereoRegistration(FakeFront(), sigma_cov)
    backend.set_rig(rig)
    return dict(vo=vo, sr=sr, cpr=cpr, be=be, rig=rig, T_rl=T_rl, truth=truth, ul=ul, ur=ur, ub=ub, ids=ids,
                backend=backend)


def _inputs(S, D, with_right=True):
    """The 'stereo' input of keyframe j (left, right) and of keyframe i (left only)."""
    left_j = dict(kp=S['ul'], ids=S['ids'])
    right_j = dict(kp=S['ur'], ids=S['ids']) if with_right else None
    return (dict(left=left_j, right=right_j, T_rl=S['T_rl'], R_lb=np.eye(3), D=D))


def test_the_backend_registers_the_pair_it_was_given_and_scales_the_covariance(mods):
    """U4: the pose and covariance are stereo_registration.register's on the same points; the measurement
    covariance is stereo_cov_scale x Ad B Ad^T, Ad of the later keyframe's D."""
    S = _setup(mods)
    backend, sr = S['backend'], S['sr']
    Dj, Di = gtsam.Pose2(0.2, 0.1, 0.02), gtsam.Pose2(-0.1, 0.05, -0.01)
    ej = backend.entry(None, _inputs(S, Dj))
    ei = backend.entry(None, dict(left=dict(kp=S['ub'], ids=S['ids']), right=None, T_rl=None, R_lb=np.eye(3), D=Di))
    z, n, fit = backend.register(ei, ej)
    frame = sr.stereo_frame(S['ul'], S['ur'], np.c_[S['ids'], S['ids']], K, S['T_rl'])
    z0, B0, n0, why = sr.register(frame, S['ub'], np.c_[S['ids'], S['ids']], S['rig'], np.eye(3), np.eye(3))
    assert why == 'ok' and n == n0 and np.array_equal(z, z0) and np.array_equal(fit['B'], B0)
    np.testing.assert_allclose(z, S['truth'], atol=0.15)
    Ad = Di.AdjointMap()
    assert np.array_equal(backend.covariance(fit, Ad), 21.36 * (Ad @ B0 @ Ad.T))
    assert backend.carry(ei) is Di and backend.carry(ej) is Dj


def test_a_failed_pair_is_no_registration_and_the_reason_is_counted(mods):
    S = _setup(mods)
    backend = S['backend']
    Dj = gtsam.Pose2()
    no_right = backend.entry(None, _inputs(S, Dj, with_right=False))
    full = backend.entry(None, _inputs(S, Dj))
    nothing = backend.entry(None, None)
    assert nothing == dict(reg=None) and no_right['reg']['frame'] is None and full['reg']['frame'] is not None
    for a, b in ((full, no_right), (full, nothing), (nothing, full)):
        assert backend.register(a, b) == (None, None, None)       # not attempted: no stereo frame on A or no entry
    assert backend.count['no_right_image'] == 1 and backend.count['no_stereo_image'] == 1
    assert backend.count['no_stereo'] == 3
    # too few common keypoints: the pair fails with the registration's own reason
    few = backend.entry(None, dict(left=dict(kp=S['ub'][:4], ids=S['ids'][:4]), right=None, T_rl=None,
                                   R_lb=np.eye(3), D=Dj))
    assert backend.register(few, full) == (None, 0, None) and backend.count['too_few'] == 1


def test_through_the_recognition_the_stereo_image_d_carries_and_the_item_d_covers(mods):
    """U4 end to end: keyframes added with a stereo input; a failed pair draws 0 inliers into the null; the
    measurement is Dj z Di^-1 with the stereo images' D's and its covariance s Ad B Ad^T + d_covariance from the
    item images' D's and covariances."""
    S = _setup(mods)
    cpr, backend = S['cpr'], S['backend']
    rec = cpr.CameraPlaceRecognition(cpr.Vocabulary(np.zeros((4, 32), np.uint8), np.ones(4)), 0.5, 1.0, backend=backend)
    pts = np.random.default_rng(1).uniform(2, 10, (30, 2)).astype(np.float32)
    rec.ground = SimpleNamespace(features=lambda gray, alt, R: (pts, None))
    gray = np.random.default_rng(2).integers(0, 255, (48, 64), dtype=np.uint8)
    D_item_j, D_item_i = gtsam.Pose2(0.9, 0.0, 0.1), gtsam.Pose2(-0.8, 0.1, -0.1)
    Dj, Di = gtsam.Pose2(0.2, 0.1, 0.02), gtsam.Pose2(-0.1, 0.05, -0.01)
    cov_j, cov_i = np.diag([1e-4, 1e-4, 1e-5]), np.diag([3e-4, 3e-4, 3e-5])
    assert rec.add(0, gray, 4.0, np.eye(3), D_item_j, cov_j, stereo=_inputs(S, Dj))
    assert rec.add(1, gray, 4.0, np.eye(3), D_item_i, cov_i,
                   stereo=dict(left=dict(kp=S['ub'], ids=S['ids']), right=None, T_rl=None, R_lb=np.eye(3), D=Di))
    assert rec.add(2, gray, 4.0, np.eye(3), D_item_i, cov_i)                    # no stereo input: A and B of no pair
    m = rec.measure(1, 0)
    z, B, n, _ = S['sr'].register(rec.entries[0]['reg']['frame'], S['ub'], np.c_[S['ids'], S['ids']], S['rig'],
                                  np.eye(3), np.eye(3))
    zk = Dj.compose(gtsam.Pose2(*z)).compose(Di.inverse())
    assert m is not None and m[2] == n
    np.testing.assert_allclose([m[0].x(), m[0].y(), m[0].theta()], [zk.x(), zk.y(), zk.theta()], atol=1e-12)
    expected = 21.36 * (Di.AdjointMap() @ B @ Di.AdjointMap().T) + rec.d_covariance(1, 0, zk)
    np.testing.assert_allclose(m[1], 0.5 * (expected + expected.T), rtol=1e-12, atol=1e-15)
    # d_covariance reads the item images' D's (a different pair of D's from the carrying ones)
    Aj, Ai = zk.inverse().compose(D_item_j).AdjointMap(), D_item_i.AdjointMap()
    np.testing.assert_allclose(rec.d_covariance(1, 0, zk), 0.5 * ((Aj @ cov_j @ Aj.T + Ai @ cov_i @ Ai.T)
                                                                  + (Aj @ cov_j @ Aj.T + Ai @ cov_i @ Ai.T).T))
    assert rec.measure(2, 0) is None


def test_the_null_counts_a_registration_that_failed_as_0_and_skips_a_pair_never_attempted(mods):
    """B1 (quality review): a keyframe without a stereo frame (no stereo image, no right image, no navigation pose,
    too few left-right pairs) is not attempted — no draw, nothing in the pool or in ``drawn``. An attempt that
    failed (too few matched points: 0 inliers) is a draw of 0, as in the experiment (failed = 0, missing = skipped)."""
    S = _setup(mods)
    cpr, backend = S['cpr'], S['backend']
    rec = cpr.CameraPlaceRecognition(cpr.Vocabulary(np.zeros((4, 32), np.uint8), np.ones(4)), 0.5, 1.0, backend=backend)
    pts = np.random.default_rng(1).uniform(2, 10, (30, 2)).astype(np.float32)
    rec.ground = SimpleNamespace(features=lambda gray, alt, R: (pts, None))
    gray = np.zeros((48, 64), np.uint8)
    D = gtsam.Pose2()
    left_only = lambda kp, ids: dict(left=dict(kp=kp, ids=ids), right=None, T_rl=None, R_lb=np.eye(3), D=D)  # noqa: E731
    assert rec.add(0, gray, 4.0, np.eye(3), D, stereo=_inputs(S, D))                        # a stereo frame
    assert rec.add(1, gray, 4.0, np.eye(3), D, stereo=_inputs(S, D, with_right=False))      # no right image
    assert rec.add(2, gray, 4.0, np.eye(3), D)                                              # no stereo input at all
    assert rec.add(3, gray, 4.0, np.eye(3), D, stereo=left_only(S['ub'][:4], S['ids'][:4]))  # 4 matched points
    assert rec.add(4, gray, 4.0, np.eye(3), D, stereo=left_only(S['ub'], S['ids']))         # registers
    # A = j must carry the stereo frame: keyframes 1 (no right image) and 2 (no input) have none — not attempted
    assert rec.add_null(0, [1, 2]) == 0 and list(rec.null) == [] and rec.drawn == set()
    assert rec.add_null(4, [1, 2]) == 0 and list(rec.null) == [] and rec.drawn == set()
    assert backend.count['no_stereo'] == 4
    # tried and failed (4 matches, 6 needed): a draw of 0 inliers
    assert rec.add_null(3, [0]) == 1 and list(rec.null) == [0] and rec.drawn == {(3, 0)}
    assert backend.count['too_few'] == 1
    # tried and registered: its inlier count
    assert rec.add_null(4, [0]) == 1 and len(rec.null) == 2 and rec.null[1] > 0 and rec.drawn == {(3, 0), (4, 0)}
    # a pair not attempted is not remembered as drawn: it counts if the keyframe later has what it needs
    rec.entries[1] = dict(rec.entries[1], reg=rec.backend.entry(None, _inputs(S, D))['reg'])
    assert rec.add_null(4, [1]) == 1 and len(rec.null) == 3 and (4, 1) in rec.drawn


def test_a_right_image_without_a_relative_pose_is_no_stereo_frame_not_a_synchronous_pair(mods):
    """Spec review S3: T_rl None with a right image present must not be read as a synchronous rectified pair."""
    S = _setup(mods)
    backend = S['backend']
    e = backend.entry(None, dict(_inputs(S, gtsam.Pose2()), T_rl=None))
    assert e['reg']['frame'] is None and backend.count['no_relative_pose'] == 1
    full = backend.entry(None, _inputs(S, gtsam.Pose2()))
    assert backend.register(full, e) == (None, None, None)                # A = without a frame: not attempted
def test_the_ground_only_u_f_parts_are_an_explicit_error_for_the_stereo_backend_not_a_key_error(mods):
    """measure_parts (the calibration's U, F) is the ground method's; a stereo fit (dict(B=...)) has none — a
    ValueError that says so, where it used to be KeyError('f')."""
    S = _setup(mods)
    cpr = S['cpr']
    rec = cpr.CameraPlaceRecognition(cpr.Vocabulary(np.zeros((4, 32), np.uint8), np.ones(4)), 0.5, 1.0,
                                     backend=S['backend'])
    pts = np.random.default_rng(1).uniform(2, 10, (30, 2)).astype(np.float32)
    rec.ground = SimpleNamespace(features=lambda gray, alt, R: (pts, None))
    gray = np.zeros((48, 64), np.uint8)
    assert rec.add(0, gray, 4.0, np.eye(3), gtsam.Pose2(), stereo=_inputs(S, gtsam.Pose2()))
    assert rec.add(1, gray, 4.0, np.eye(3), gtsam.Pose2(),
                   stereo=dict(left=dict(kp=S['ub'], ids=S['ids']), right=None, T_rl=None, R_lb=np.eye(3),
                               D=gtsam.Pose2()))
    assert rec.measure(1, 0) is not None                                   # registers: the stereo covariance works
    with pytest.raises(ValueError, match='ground method only'):
        rec.measure_parts(1, 0)
    assert rec.measure_parts(0, 5) is None                                 # no such keyframe: still None
    with pytest.raises(ValueError, match='ground method only'):
        cpr.ground_parts(dict(B=np.eye(3)), np.eye(3))


def test_the_stereo_null_conditions_are_not_the_ground_ones(mods, tmp_path):
    """U5: the pool carries the method and the front end's conditions; a ground pool (no method) is refused and
    one drawn with other weights is too."""
    S = _setup(mods)
    cpr = S['cpr']
    voc = cpr.Vocabulary(np.zeros((4, 32), np.uint8), np.ones(4))
    stereo = cpr.CameraPlaceRecognition(voc, 0.5, 1.0, backend=S['backend'])
    ground = cpr.CameraPlaceRecognition(voc, 0.5, 1.0, mount=[0.3, -0.06, 0.0, 1.0472, 0.0, 1.571])
    cond = stereo.null_conditions()
    assert cond['method'] == 'stereo' and cond['detector'] == 'fake' and cond['weights'] == 'w0'
    assert 'gate' not in cond and 'ground_grid' not in cond
    paths = {k: str(tmp_path / (k + '.npz')) for k in ('stereo', 'ground', 'weights')}
    cpr.save_null_prior(paths['stereo'], np.arange(600), cond)
    cpr.save_null_prior(paths['ground'], np.arange(600), ground.null_conditions())
    cpr.save_null_prior(paths['weights'], np.arange(600), dict(cond, weights='w1'))
    assert cpr.load_null_prior(paths['stereo'], stereo)[1] == ''
    assert cpr.load_null_prior(paths['ground'], stereo)[0] is None
    assert 'weights' in cpr.load_null_prior(paths['weights'], stereo)[1]
    assert cpr.load_null_prior(paths['stereo'], ground)[0] is None


@pytest.mark.parametrize('yaw', [0.0, 0.006])
def test_stereo_sector_comes_from_measured_points_and_image_pose(mods, yaw):
    """Depth varies within the scene. No floor, altitude or item-time pose is used."""
    S = _setup(mods)
    cpr, rig = S['cpr'], S['rig']
    rec = cpr.CameraPlaceRecognition(cpr.Vocabulary(np.zeros((4, 32), np.uint8), np.ones(4)),
                                     0.5, 1.0, backend=S['backend'])
    rng = np.random.default_rng(314)
    p = _scene(rng)
    c, s = np.cos(yaw), np.sin(yaw)
    S['T_rl'][:3, :3] = [[c, 0, s], [0, 1, 0], [-s, 0, c]]
    S['T_rl'][2, 3] = yaw / 2
    S['ul'], _ = _project(p)
    S['ur'], _ = _project(p, S['T_rl'])
    S['ids'] = np.arange(len(p))
    D = gtsam.Pose2(0.12, -0.03, 0.16)
    stereo = _inputs(S, D)
    a = 0.23
    stereo['R_lb'] = np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
    T = rig.T_bc[0]
    level = stereo['R_lb'] @ (T[:3, :3] @ p.T + T[:3, 3:4])
    expected = cpr.footprint_sector(level[:2].T, D)
    gray = rng.integers(0, 255, (48, 64), dtype=np.uint8)
    for k, altitude in enumerate((None, 1., 50.)):
        assert rec.add(k, gray, altitude, np.eye(3), gtsam.Pose2(), stereo=stereo)
        np.testing.assert_allclose(rec.sector(k), expected, rtol=1e-10, atol=1e-10)
    for k, missing in enumerate((dict(stereo, right=None), dict(stereo, T_rl=None), None), start=3):
        rec.add(k, gray, 4., np.eye(3), D, stereo=missing)
        assert rec.sector(k) is None


def test_sector_has_no_infinite_or_negative_depth(mods):
    S = _setup(mods)
    S['ur'] = S['ul'].copy()
    S['ur'][::2, 0] += 1.0
    args = _inputs(S, gtsam.Pose2())
    data = S['backend'].entry(None, args)
    assert S['backend'].footprint(data) is None
