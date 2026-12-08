"""core/camera_place_recognition.py — retrieval, bird's-eye registration, the inlier-count null,
the covariance and the ground-truth-free calibration pieces.

Images are rendered: a textured level floor seen by the left camera of the BlueROV2 mount, so the
expected relative poses are exact.
"""
import numpy as np
import pytest

gtsam = pytest.importorskip('gtsam')
cv2 = pytest.importorskip('cv2')

REL = 'stonefish_slam/core/camera_place_recognition.py'
K = np.array([[417.0, 0.0, 320.0], [0.0, 417.0, 240.0], [0.0, 0.0, 1.0]])
WIDTH, HEIGHT = 640, 480


@pytest.fixture
def cpr(load_module):
    vo = load_module('stonefish_slam/core/visual_odometry.py', 'stonefish_slam.core.visual_odometry')
    m = load_module(REL, 'camera_place_recognition_under_test')
    m.T_bc = vo.CameraRig(K, WIDTH, HEIGHT, [(0.30, -0.06, 0.0)], [(1.0472, 0.0, 1.571)]).T_bc[0]
    return m


def _texture(seed, size=2400, px=0.02):
    t = np.random.default_rng(seed).uniform(0, 255, (size, size)).astype(np.float32)
    t = cv2.normalize(cv2.GaussianBlur(t, (0, 0), 2.5), None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
    return t, px, size * px / 2.0


def _R_lb(roll, pitch):
    cr, sr, cp, sp = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch)
    return np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]) @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])


def _render(tex, T_bc, pose, h, R_lb):
    """Grey image of a textured level floor h below the body origin, body at pose (x, y, yaw), attitude R_lb."""
    t, px, half = tex
    u, v = np.meshgrid(np.arange(WIDTH), np.arange(HEIGHT))
    d_c = np.stack([u, v, np.ones_like(u)], -1).astype(float) @ np.linalg.inv(K).T
    d_l = d_c @ (R_lb @ T_bc[:3, :3]).T
    o_l = R_lb @ T_bc[:3, 3]
    with np.errstate(divide='ignore', invalid='ignore'):
        s = np.where(d_l[..., 2] > 1e-6, (h - o_l[2]) / d_l[..., 2], np.nan)
    P = o_l[:2] + s[..., None] * d_l[..., :2]
    c, sn = np.cos(pose[2]), np.sin(pose[2])
    wx = pose[0] + c * P[..., 0] - sn * P[..., 1]
    wy = pose[1] + sn * P[..., 0] + c * P[..., 1]
    mx = np.nan_to_num((wy + half) / px, nan=-1.0).astype(np.float32)
    my = np.nan_to_num((wx + half) / px, nan=-1.0).astype(np.float32)
    return cv2.remap(t, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=0)


def _vocabulary(cpr):
    """Words from a different floor (texture seed 1), as the node's come from another recording."""
    tex = _texture(1)
    orb = cv2.ORB_create(2000)
    docs = [cpr.image_descriptors(_render(tex, cpr.T_bc, (3.0 * k, 0.5 * k, 0.2 * k), 4.0, np.eye(3)), orb)
            for k in range(6)]
    return cpr.train_vocabulary(docs, k=64, iters=4)


def test_birds_eye_registration_recovers_the_relative_pose(cpr):
    tex, h = _texture(0), 4.0
    g = cpr.GroundImage(K, cpr.T_bc)
    A, B = (0.0, 0.0, 0.0), (1.0, 0.4, 0.15)
    Ra, Rb = _R_lb(0.0, 0.0), _R_lb(np.radians(2.0), np.radians(-3.0))
    fa = g.features(_render(tex, cpr.T_bc, A, h, Ra), h, Ra)
    img_b = _render(tex, cpr.T_bc, B, h, Rb)
    fb = g.features(img_b, h, Rb)
    z, n, inl = cpr.register(fb, fa, gate=0.1)
    e = gtsam.Pose2(*A).between(gtsam.Pose2(*B)).between(gtsam.Pose2(*z))
    assert n > 100 and abs(len(inl) - n) <= 0.05 * n   # a rigid pair: the rigid refit keeps the RANSAC set
    assert np.hypot(e.x(), e.y()) < 0.05 and abs(e.theta()) < np.radians(0.5), (z, n)
    # the floor points lie where the camera sees the floor (the module's measured footprint)
    assert 1.5 < np.percentile(fb[0][:, 0], 5) and np.percentile(fb[0][:, 0], 95) < 14.5
    # roll and pitch ignored: the same image gives fewer inliers at the same gate
    _, n0, _ = cpr.register(g.features(img_b, h, np.eye(3)), fa, gate=0.1)
    assert n0 < n


def test_measure_carries_the_image_pose_to_the_keyframes(cpr):
    """Images taken at keyframe (+) D: the measurement is keyframe i in keyframe j, not image in image."""
    tex, h = _texture(0), 4.0
    rec = cpr.CameraPlaceRecognition(_vocabulary(cpr), ground_sigma=0.03, cov_scale=1.0, top_k=2)
    rec.set_camera(K, cpr.T_bc)
    kf = {0: gtsam.Pose2(0.0, 0.0, 0.0), 1: gtsam.Pose2(1.2, -0.3, -0.1)}
    D = {0: gtsam.Pose2(0.05, 0.0, 0.01), 1: gtsam.Pose2(-0.04, 0.02, -0.02)}
    for k in kf:
        p = kf[k].compose(D[k])
        assert rec.add(k, _render(tex, cpr.T_bc, (p.x(), p.y(), p.theta()), h, np.eye(3)), h, np.eye(3), D[k])
    z, cov, n = rec.measure(1, 0)
    e = kf[0].between(kf[1]).between(z)
    assert np.hypot(e.x(), e.y()) < 0.05 and abs(e.theta()) < np.radians(0.5)
    assert cov.shape == (3, 3) and np.all(np.linalg.eigvalsh(cov) > 0) and n > 100
    assert rec.sector(0)[0] < rec.sector(0)[1] and rec.sector(0)[2] < rec.sector(0)[3]
    assert rec.add(2, _render(tex, cpr.T_bc, (0, 0, 0), h, np.eye(3)), float('nan'), np.eye(3), D[0]) is False


def test_retrieval_finds_the_revisited_place(cpr):
    tex, h = _texture(0), 4.0
    rec = cpr.CameraPlaceRecognition(_vocabulary(cpr), ground_sigma=0.03, cov_scale=1.0, top_k=2)
    rec.set_camera(K, cpr.T_bc)
    poses = [(0.0, 0.0, 0.0), (6.0, 0.0, 0.0), (12.0, 0.0, 0.0), (12.0, 8.0, np.pi), (6.0, 8.0, np.pi),
             (0.0, 8.0, np.pi), (-1.0, 16.0, 0.0), (0.6, 0.3, 0.05)]
    for k, p in enumerate(poses):
        rec.add(k, _render(tex, cpr.T_bc, p, h, np.eye(3)), h, np.eye(3), gtsam.Pose2())
    top = rec.retrieve(7, list(range(7)))
    assert len(top) == 2 and top[0] == 0, top
    assert rec.retrieve(7, []) == [] and rec.retrieve(99, [0]) == []


def test_null_pool_arithmetic_and_draws(cpr):
    rec = cpr.CameraPlaceRecognition(cpr.Vocabulary(np.zeros((4, 32), np.uint8), np.ones(4)), ground_sigma=0.1,
                                     cov_scale=1.0, confidence=0.95, top_k=5)
    assert rec.alpha == pytest.approx(0.01) and rec.null_min == 99
    rec.null.extend(range(98))
    assert not rec.ready() and not rec.significant(10 ** 6) and rec.critical() == -1
    rec.null.append(98)                       # 99 values 0..98
    assert rec.ready()
    assert rec.p_value(98) == pytest.approx(2 / 100) and not rec.significant(98)
    assert rec.p_value(99) == pytest.approx(1 / 100) and rec.significant(99)
    assert rec.critical() == 99
    # draws: the keys given (the loop module passes the retrieved null-only ones), each (i, j) once
    rec2 = cpr.CameraPlaceRecognition(rec.vocabulary, 0.1, 1.0, confidence=0.95, top_k=5)
    rec2.entries = {k: dict(floor=None) for k in range(50)}
    assert rec2.add_null(49, [0, 1, 2]) == 3 and len(rec2.null) == 3
    assert rec2.add_null(49, [1, 2, 3]) == 1                        # (49, 1) and (49, 2) drawn already
    assert rec2.add_null(48, [1, 99]) == 1                          # 99 has no entry
    assert len(rec2.drawn) == len(rec2.null) == 5 and set(rec2.null) == {0}   # no floor: 0 inliers


def test_rigid_fit_covariance_matches_monte_carlo(cpr):
    """n = 200 floor points, target noise sigma: the fit's spread is sigma^2 (n J^T J / n)^-1."""
    rng = np.random.default_rng(3)
    n, sigma = 200, 0.05
    A = np.c_[rng.uniform(4, 13, n), rng.uniform(-4, 4, n)]
    des = rng.integers(0, 256, (n, 32), dtype=np.uint8)
    truth = np.array([0.8, -0.3, 0.12])
    c, s = np.cos(truth[2]), np.sin(truth[2])
    B0 = np.c_[truth[0] + c * A[:, 0] - s * A[:, 1], truth[1] + s * A[:, 0] + c * A[:, 1]]
    est = []
    for _ in range(300):
        z, k, inl = cpr.register((A, des), (B0 + rng.normal(scale=sigma, size=B0.shape), des), gate=5 * sigma)
        assert k >= 0.95 * n
        est.append(gtsam.Pose2.Logmap(gtsam.Pose2(*truth).between(gtsam.Pose2(*z))))
    emp = np.cov(np.array(est).T)
    pred = sigma ** 2 * np.linalg.inv(n * cpr.rigid_information(A))
    assert np.allclose(np.sqrt(np.diag(emp)), np.sqrt(np.diag(pred)), rtol=0.2)


def test_em_sigma_and_scale_fit_without_reference(cpr):
    rng = np.random.default_rng(4)
    r = np.r_[rng.normal(scale=0.3, size=(8000, 2)), rng.uniform(-5, 5, size=(2000, 2))]
    s, w = cpr.em_sigma(r)
    assert s == pytest.approx(0.3, rel=0.05) and w == pytest.approx(0.8, abs=0.03)
    # innovations nu ~ N(0, Sigma_pred + s* C): the median-NIS scale recovers s*
    recs = []
    for _ in range(3000):
        cp, cu = np.diag(rng.uniform(0.001, 0.01, 3)), np.diag(rng.uniform(0.01, 0.1, 3))
        recs.append((rng.multivariate_normal(np.zeros(3), cp + 0.7 * cu), cp, cu))
    s_fit, med, pred_only = cpr.fit_scale(recs)
    assert s_fit == pytest.approx(0.7, rel=0.1) and pred_only > med


def test_vocabulary_vectors_and_round_trip(cpr, tmp_path):
    rng = np.random.default_rng(5)
    docs = [rng.integers(0, 256, (40, 32), dtype=np.uint8) for _ in range(10)]   # words not in every image
    voc = cpr.train_vocabulary(docs, k=128, iters=3)
    v = voc.vector(docs[0])
    assert v.shape == (128,) and np.abs(v).sum() == pytest.approx(1.0)
    assert cpr.Vocabulary.score(v, v[None]) == pytest.approx([1.0])
    path = str(tmp_path / 'voc.npz')
    voc.save(path)
    back = cpr.Vocabulary.load(path)
    assert np.array_equal(back.words, voc.words) and np.allclose(back.vector(docs[0]), v)
    assert np.all(voc.vector(None) == 0)


def test_level_from_body_keeps_roll_and_pitch_only(cpr):
    R_lb = _R_lb(0.05, -0.08)
    yaw = 1.1
    Rz = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
    assert np.allclose(cpr.level_from_body(Rz @ R_lb), R_lb)


def test_the_ros_input_takes_the_nearest_image_its_pose_buffer_covers(load_module):
    """Live replay 12-08: the image and pose subscriptions lag during a keyframe, the newest image is
    often past the newest pose — then the nearest image the buffer does cover is used."""
    pytest.importorskip('nav_msgs')
    load_module('stonefish_slam/core/visual_odometry.py', 'stonefish_slam.core.visual_odometry')
    load_module(REL, 'stonefish_slam.core.camera_place_recognition')
    load_module('stonefish_slam/core/camera_vo_input.py', 'stonefish_slam.core.camera_vo_input')
    m = load_module('stonefish_slam/core/camera_loop_input.py', 'camera_loop_input_under_test')
    images = [(10.0 + 0.1 * k, f'img{k}') for k in range(10)]          # 10.0 .. 10.9

    def pose_at(t):                                                       # poses up to 10.55
        return None if t > 10.55 else np.eye(4) * t
    t, msg, T = m.nearest_covered(images, 10.8, pose_at)
    assert msg == 'img5' and t == pytest.approx(10.5) and T[0, 0] == pytest.approx(10.5)
    assert m.nearest_covered(images, 10.2, pose_at)[1] == 'img2'
    assert m.nearest_covered(images, 10.2, lambda t: None) is None


def test_the_navigation_pairing_answers_poses_inside_its_history(load_module):
    """SonarNavPairer.pose_at: the camera input's image attitude and D come from the same navigation
    samples the keyframes are paired with — interpolated inside the history, None outside."""
    m = load_module('stonefish_slam/core/lignav.py', 'lignav_under_test')
    pr = m.SonarNavPairer(lambda *a: None, max_gap_s=1.0, max_pending=10)
    assert pr.pose_at(0) is None
    pr.add_nav(0, gtsam.Pose3(gtsam.Rot3.Ypr(0.0, 0.02, 0.0), gtsam.Point3(0, 0, 0)))
    pr.add_nav(1_000_000_000, gtsam.Pose3(gtsam.Rot3.Ypr(0.2, 0.02, 0.0), gtsam.Point3(1, 2, 0)))
    p = pr.pose_at(500_000_000)
    assert np.allclose([p.x(), p.y()], [0.5, 1.0]) and p.rotation().yaw() == pytest.approx(0.1, abs=1e-9)
    assert p.rotation().pitch() == pytest.approx(0.02, abs=1e-9)
    assert pr.pose_at(1_500_000_000) is None and pr.pose_at(-1) is None



# ---------------------------------------------------------------- review 12-08 (camera loop)
def test_levels_derive_from_the_loop_confidence(cpr):
    """Review #5: alpha = (1 - confidence) / top_k (Bonferroni over one keyframe's tests) and the
    inlier gate at the loop module's chi-square level — no constants of their own."""
    from scipy.stats import chi2
    voc = cpr.Vocabulary(np.zeros((4, 32), np.uint8), np.ones(4))
    rec = cpr.CameraPlaceRecognition(voc, ground_sigma=0.5, cov_scale=1.0, confidence=0.99, top_k=5)
    assert rec.alpha == pytest.approx(0.002) and rec.null_min == 499
    assert rec.gate == pytest.approx(np.sqrt(chi2.ppf(0.99, 2)) * 0.5)


def test_covariance_points_are_the_rigid_fits_the_count_the_ransacs(cpr):
    """Review #5 (as written: the covariance's n from the rigid refit's inliers): floor points 3 %
    larger in one image fit a similarity well, a rigid transform not. The count — the significance
    statistic — stays the RANSAC inlier count; the points the pose and covariance use are those
    within the gate of a rigid fit (the refit on them moves the transform a little, so their residuals
    stay near the gate, not under it)."""
    rng = np.random.default_rng(6)
    n = 300
    A = np.c_[rng.uniform(4, 13, n), rng.uniform(-4, 4, n)]
    des = rng.integers(0, 256, (n, 32), dtype=np.uint8)
    B = 1.03 * A + [0.5, 0.2] + rng.normal(scale=0.01, size=A.shape)
    z, k, inl = cpr.register((A, des), (B, des), gate=0.1)
    assert z is not None and k >= 0.95 * n and 3 <= len(inl) < 0.8 * n
    c, s = np.cos(z[2]), np.sin(z[2])
    idx = [int(np.flatnonzero((A == p).all(1))[0]) for p in inl]
    res = np.hypot(*(B[idx] - np.c_[z[0] + c * inl[:, 0] - s * inl[:, 1], z[1] + s * inl[:, 0] + c * inl[:, 1]]).T)
    assert res.max() <= 1.1 * 0.1 and np.median(res) < 0.1


def test_footprint_sector_is_in_the_keyframe_frame(cpr):
    """Review #6: the floor points are seen at the image instant; the sector the loop module uses is
    the keyframe's — carried by D (here the image 1 m ahead of the keyframe)."""
    tex, h = _texture(0), 4.0
    rec = cpr.CameraPlaceRecognition(_vocabulary(cpr), ground_sigma=0.03, cov_scale=1.0, top_k=2)
    rec.set_camera(K, cpr.T_bc)
    img = _render(tex, cpr.T_bc, (0.0, 0.0, 0.0), h, np.eye(3))
    rec.add(0, img, h, np.eye(3), gtsam.Pose2())
    rec.add(1, img, h, np.eye(3), gtsam.Pose2(1.0, 0.0, 0.0))
    assert rec.sector(1)[0] == pytest.approx(rec.sector(0)[0] + 1.0, abs=0.1)
    assert rec.sector(1)[1] == pytest.approx(rec.sector(0)[1] + 1.0, abs=0.1)


class _Param:
    def __init__(self, value):
        self.value = value


class _FakeNode:
    """declare_parameter / get_parameter / create_subscription / get_logger, as the SLAM node."""

    def __init__(self, overrides):
        self.params = {'loop.confidence': 0.99}
        self.overrides = overrides
        self.subs, self.lines = [], []

    def declare_parameter(self, name, default):
        self.params[name] = self.overrides.get(name, default)

    def get_parameter(self, name):
        return _Param(self.params[name])

    def create_subscription(self, typ, topic, cb, qos):
        self.subs.append(topic)

    def get_logger(self):
        node = self

        class _Log:
            def info(self, m):
                node.lines.append(('info', m))

            def error(self, m):
                node.lines.append(('error', m))

            def warn(self, m):
                node.lines.append(('warn', m))
        return _Log()


def _input_module(load_module):
    pytest.importorskip('sensor_msgs')
    load_module('stonefish_slam/core/visual_odometry.py', 'stonefish_slam.core.visual_odometry')
    load_module(REL, 'stonefish_slam.core.camera_place_recognition')
    load_module('stonefish_slam/core/camera_vo_input.py', 'stonefish_slam.core.camera_vo_input')
    return load_module('stonefish_slam/core/camera_loop_input.py', 'camera_loop_input_under_test')


def test_empty_topic_or_unreadable_vocabulary_leave_the_sonar_alone(load_module, tmp_path):
    """Review #3: an empty loop.camera.image_topic means no camera source; a missing or corrupt
    vocabulary is an error in the log and no camera source — never a crash of the node."""
    m = _input_module(load_module)
    node = _FakeNode({'loop.camera.image_topic': ''})
    assert m.CameraLoopInput.create(node, None, lambda ns: None) is None and node.subs == []
    for bad in ('missing.npz', 'corrupt.npz'):
        path = tmp_path / bad
        if bad == 'corrupt.npz':
            path.write_bytes(b'not a zip')
        node = _FakeNode({'loop.camera.vocabulary': str(path)})
        assert m.CameraLoopInput.create(node, None, lambda ns: None) is None and node.subs == []
        assert [l for l in node.lines if l[0] == 'error'], node.lines
    good = tmp_path / 'voc.npz'
    rng = np.random.default_rng(1)
    voc = __import__('stonefish_slam.core.camera_place_recognition', fromlist=['x']).train_vocabulary(
        [rng.integers(0, 256, (40, 32), dtype=np.uint8) for _ in range(5)], k=32, iters=2)
    voc.save(str(good))
    node = _FakeNode({'loop.camera.vocabulary': str(good)})
    inp = m.CameraLoopInput.create(node, None, lambda ns: None)
    assert inp is not None and len(node.subs) == 2 and inp.recognition.alpha == pytest.approx(0.002)


def test_stale_or_pruned_images_are_not_used(load_module, tmp_path):
    """Review #6: an image farther from the keyframe than one image period (a gap in the stream) is
    stale; images older than the buffer are pruned at the keyframe too, not only on arrival."""
    m = _input_module(load_module)
    good = tmp_path / 'voc.npz'
    rng = np.random.default_rng(1)
    voc = __import__('stonefish_slam.core.camera_place_recognition', fromlist=['x']).train_vocabulary(
        [rng.integers(0, 256, (40, 32), dtype=np.uint8) for _ in range(5)], k=32, iters=2)
    voc.save(str(good))
    inp = m.CameraLoopInput.create(_FakeNode({'loop.camera.vocabulary': str(good)}), None,
                                   lambda ns: gtsam.Pose3())
    inp.recognition.set_camera(K, np.eye(4))
    inp.images.extend((10.0 + 0.1 * k, 'msg') for k in range(10))      # 10.0 .. 10.9, period 0.1 s
    assert m.image_period([t for t, _ in inp.images]) == pytest.approx(0.1)
    assert inp.keyframe(1, 11.5, 4.0, gtsam.Pose2()) is False and inp.count['stale'] == 1
    assert inp.recognition.last_dt_img == pytest.approx(-0.6)
    assert inp.keyframe(2, 20.0, 4.0, gtsam.Pose2()) is False and inp.count['no_image'] == 1
    assert len(inp.images) == 0 and inp.count['error'] == 0
