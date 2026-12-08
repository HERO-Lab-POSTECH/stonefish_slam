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
    z, n, fit = cpr.register(fb, fa, gate=0.1)
    e = gtsam.Pose2(*A).between(gtsam.Pose2(*B)).between(gtsam.Pose2(*z))
    assert n > 100 and abs(len(fit['points']) - n) <= 0.05 * n   # one floor height: the refit keeps the RANSAC set
    assert fit['scale'] == pytest.approx(1.0, abs=0.01)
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


def test_similarity_fit_covariance_matches_monte_carlo(cpr):
    """n = 200 floor points, target noise sigma: the pose's spread is sigma^2 / n x U, U the 4-parameter fit's
    (J^T J / n)^-1 mapped to the pose with the relative scale marginalised."""
    rng = np.random.default_rng(3)
    n, sigma, c = 200, 0.05, np.array([0.30, -0.06])
    A = np.c_[rng.uniform(4, 13, n), rng.uniform(-4, 4, n)]
    des = rng.integers(0, 256, (n, 32), dtype=np.uint8)
    s0, th0, tau0 = 1.04, 0.12, np.array([0.8, -0.3])
    B0 = c + s0 * (A - c) @ cpr._rot(th0).T + tau0
    truth = cpr.similarity_pose(s0, th0, tau0, c)
    est, U = [], None
    for _ in range(300):
        z, k, fit = cpr.register((A, des), (B0 + rng.normal(scale=sigma, size=B0.shape), des), gate=5 * sigma, c=c)
        assert k >= 0.95 * n and fit['scale'] == pytest.approx(s0, abs=0.01)
        est.append(gtsam.Pose2.Logmap(gtsam.Pose2(*truth).between(gtsam.Pose2(*z))))
        U = fit['U']
    emp = np.cov(np.array(est).T)
    assert np.allclose(np.sqrt(np.diag(emp)), np.sqrt(np.diag(sigma ** 2 / n * U)), rtol=0.2)


def _scaled_floor_pair(rng, n, c, k_i, k_j, z_true, noise, noise_i=None):
    """Floor points of one patch seen from i and j, each image's points scaled about the camera nadir c by
    its floor scale k (the floor in view at another height than the DVL altitude below the vehicle)."""
    noise_i = noise if noise_i is None else noise_i
    P = np.c_[rng.uniform(6, 10, n), rng.uniform(-3, 3, n)]
    R = np.array([[np.cos(z_true[2]), -np.sin(z_true[2])], [np.sin(z_true[2]), np.cos(z_true[2])]])
    Q = P @ R.T + z_true[:2]
    a = c + k_i * (P - c) + rng.normal(scale=noise_i, size=P.shape)
    b = c + k_j * (Q - c) + rng.normal(scale=noise, size=P.shape)
    des = rng.integers(0, 256, (n, 32), dtype=np.uint8)
    return (a, des), (b, des)


def test_a_floor_seen_at_another_height_is_a_scale_not_a_shift(cpr):
    """tracks/camera-loop.md §10.3 (H2): the patch in view lies 4 % below the DVL altitude in one image and
    4 % above in the other. A rigid fit takes the relative scale as a shift (about 8 % of the patch's
    8 m range); the similarity about the camera nadir recovers the pose, its count stays RANSAC's."""
    rng = np.random.default_rng(11)
    c = np.array([0.30, -0.06])
    truth = np.array([1.5, 0.4, 0.1])
    fi, fj = _scaled_floor_pair(rng, 300, c, np.exp(-0.04), np.exp(0.04), truth, 0.01)
    z, n, fit = cpr.register(fi, fj, gate=0.1, c=c)
    e = gtsam.Pose2(*truth).between(gtsam.Pose2(*z))
    assert n >= 0.95 * 300 and fit['scale'] == pytest.approx(np.exp(0.08), abs=0.005)
    assert np.hypot(e.x(), e.y()) < 0.05 and abs(e.theta()) < np.radians(0.3), (z, truth)


def test_the_covariance_holds_for_independent_floor_scales(cpr):
    """Floor scales log k ~ N(0, scale_sigma^2), independent per image, baselines up to 6 m: the NIS of
    measure() against the true pose is chi2_3 (median 2.37, 1 % above 11.34); without the even split's
    term (scale_sigma 0) the tail is far heavier — the term grows with the distance between the cameras."""
    rng = np.random.default_rng(12)
    c, n, noise, sk = np.array([0.30, -0.06]), 150, 0.05, 0.1
    voc = cpr.Vocabulary(np.zeros((4, 32), np.uint8), np.ones(4))
    out = {}
    for label, sk_model in (('split', sk), ('no split', 0.0)):
        rec = cpr.CameraPlaceRecognition(voc, ground_sigma=noise, cov_scale=1.0 / n, scale_sigma=sk_model)
        rec.nadir = c
        rng = np.random.default_rng(12)
        nis = []
        for _ in range(300):
            b_len, b_dir = rng.uniform(0, 6), rng.uniform(-np.pi, np.pi)
            truth = np.array([b_len * np.cos(b_dir), b_len * np.sin(b_dir), rng.uniform(-0.3, 0.3)])
            fi, fj = _scaled_floor_pair(rng, n, c, np.exp(rng.normal(0, sk)), np.exp(rng.normal(0, sk)), truth,
                                        noise, noise_i=0.0)   # target noise only, the covariance's model
            rec.entries = {0: dict(floor=fj, D=gtsam.Pose2()), 1: dict(floor=fi, D=gtsam.Pose2())}
            z, cov, k = rec.measure(1, 0)
            e = gtsam.Pose2.Logmap(gtsam.Pose2(*truth).between(z))
            nis.append(float(e @ np.linalg.solve(cov, e)))
        out[label] = (np.median(nis), np.mean(np.array(nis) > 11.34))
    assert 1.8 < out['split'][0] < 3.0 and out['split'][1] < 0.04, out
    assert out['no split'][1] > 0.15, out


def test_the_null_prior_tests_until_the_runs_own_pool_is_ready(cpr):
    """The calibration recordings' pool tests candidates from the first keyframe; once the run's own draws
    reach null_min the run's own pool decides, as before."""
    voc = cpr.Vocabulary(np.zeros((4, 32), np.uint8), np.ones(4))
    rec = cpr.CameraPlaceRecognition(voc, ground_sigma=0.1, cov_scale=1.0, confidence=0.95, top_k=5,
                                     null_prior=np.arange(99))
    assert rec.null_min == 99 and not rec.null and rec.ready()
    assert rec.significant(99) and not rec.significant(98) and rec.critical() == 99
    rec.null.extend([500] * 98)
    assert rec.significant(99) and rec.critical() == 99            # own pool short: still the prior
    rec.null.append(500)
    assert not rec.significant(99) and rec.critical() == 501        # own pool ready: the run's own
    bare = cpr.CameraPlaceRecognition(voc, ground_sigma=0.1, cov_scale=1.0, confidence=0.95, top_k=5)
    assert not bare.ready() and not bare.significant(10 ** 6)       # no prior: waits, as before


def test_precise_holds_a_registration_to_the_loop_tolerance(cpr):
    """P(|e_xy| > tolerance) <= 1 - confidence by exp(-tol^2 / (2 lambda_max)): exact when isotropic (the
    boundary variance tol^2 / (2 ln(1 / (1 - confidence)))), conservative otherwise."""
    tol, conf = 1.0, 0.99
    v0 = tol ** 2 / (2 * np.log(1 / (1 - conf)))
    assert cpr.meets_tolerance(0.999 * v0 * np.eye(2), tol, conf)
    assert not cpr.meets_tolerance(1.001 * v0 * np.eye(2), tol, conf)
    rng = np.random.default_rng(13)
    for _ in range(5):                                              # anisotropic, passing: true P below 1 %
        V = np.linalg.qr(rng.normal(size=(2, 2)))[0]
        C = V @ np.diag([v0 * rng.uniform(0.9, 1.0), v0 * rng.uniform(0.05, 0.9)]) @ V.T
        assert cpr.meets_tolerance(C, tol, conf)
        e = rng.multivariate_normal(np.zeros(2), C, 200000)
        assert np.mean(np.hypot(e[:, 0], e[:, 1]) > tol) <= 1 - conf
    voc = cpr.Vocabulary(np.zeros((4, 32), np.uint8), np.ones(4))
    rec = cpr.CameraPlaceRecognition(voc, ground_sigma=0.1, cov_scale=1.0, confidence=conf, tolerance=tol)
    assert rec.precise(np.diag([0.9 * v0, 0.5 * v0, 1.0])) and not rec.precise(np.diag([1.1 * v0, 0.01, 1e-6]))


def test_the_covariance_fit_recovers_the_split_and_the_scale_without_reference(cpr):
    """fit_camera_covariance: the split's shape from the candidates' log s (robust to wrong registrations'
    scales), the fit term from consecutive innovations, then the common size m on the candidates' own
    innovations (the population the covariance serves) — here the loop registrations' covariance is m = 2.5
    times what the consecutive keyframes say; records below the null's critical count are left out."""
    rng = np.random.default_rng(14)
    null = list(rng.integers(50, 150, 1500))                         # critical count 150 at alpha 0.002
    sk, k_true, m_true = 0.1, 0.7, 2.5

    def rec(size, inliers=200, scale=1.0):
        P, U = np.diag(rng.uniform(1e-4, 1e-3, 3)), np.diag(rng.uniform(0.01, 0.1, 3))
        f = np.r_[rng.normal(size=2), 0.0]
        F = np.outer(f, f)
        nu = rng.multivariate_normal(np.zeros(3), P + size * (k_true * U + 0.5 * sk ** 2 * F))
        return dict(nu=nu, cov_pred=P, cov_fit=U, cov_split=F, inliers=inliers, scale=scale)
    cons = [rec(1.0) for _ in range(2000)]
    cons += [dict(rec(1.0, inliers=100), nu=np.ones(3) * 50) for _ in range(500)]            # below the critical count
    cands = [rec(m_true, scale=float(np.exp(v))) for v in rng.normal(0, np.sqrt(2) * sk, 2000)]
    cands += [rec(m_true, scale=float(v)) for v in rng.uniform(0.02, 0.3, 100)]            # wrong registrations' scales
    cands += [dict(rec(1.0, inliers=100, scale=5.0), nu=np.ones(3) * 50) for _ in range(500)]   # below the count
    s_fit, k_fit, crit, steps = cpr.fit_camera_covariance(cons, cands, null, 0.002)
    assert crit == 150
    assert steps['scale_sigma_mad'] == pytest.approx(sk, rel=0.15)
    assert steps['cov_scale_consecutive'] == pytest.approx(k_true, rel=0.15)
    assert steps['size_on_candidates'] == pytest.approx(m_true, rel=0.15)
    assert s_fit == pytest.approx(np.sqrt(m_true) * sk, rel=0.2) and k_fit == pytest.approx(m_true * k_true, rel=0.2)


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

    def create_subscription(self, typ, topic, cb, qos, callback_group=None, event_callbacks=None):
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


def _voc_file(tmp_path):
    path = tmp_path / 'voc.npz'
    rng = np.random.default_rng(1)
    __import__('stonefish_slam.core.camera_place_recognition', fromlist=['x']).train_vocabulary(
        [rng.integers(0, 256, (40, 32), dtype=np.uint8) for _ in range(5)], k=32, iters=2).save(str(path))
    return str(path)


def _stamp(msg, t):
    msg.header.stamp.sec, msg.header.stamp.nanosec = int(t), int(round((t - int(t)) * 1e9))
    return msg


def test_a_keyframe_processed_late_still_gets_its_image(load_module, tmp_path):
    """Live replays 12-09 at server load ~40 (lawnmower r3/r4): once the images arrived on their own thread,
    a keyframe processed more than the buffer's 3 s behind the image stream found its own image gone —
    `no_pose` when every buffered image was newer than the navigation the pairing had drained, `stale` when
    only far images were left (72 and 44 % of keyframes with an image). Images now stay back to the last
    keyframe processed."""
    m = _input_module(load_module)
    from sensor_msgs.msg import Image
    nav_end = [11.0]          # the navigation the pairing has drained so far (s): its history ends there
    node = _FakeNode({'loop.camera.vocabulary': _voc_file(tmp_path)})
    inp = m.CameraLoopInput.create(node, None, lambda ns: gtsam.Pose3() if ns * 1e-9 <= nav_end[0] else None)
    inp.recognition.set_camera(K, np.eye(4))
    blank = bytes(3 * WIDTH * HEIGHT)

    def arrive(k0, k1):       # images at 10.0 + 0.1 k s (10 Hz)
        for k in range(k0, k1):
            inp._on_image(_stamp(Image(height=HEIGHT, width=WIDTH, encoding='bgr8', step=3 * WIDTH, data=blank),
                                 round(10.0 + 0.1 * k, 3)))

    arrive(0, 51)             # to 15.0 s: the keyframe at 10.5 s is processed 4.5 s behind the stream
    inp.keyframe(1, 10.5, 4.0, gtsam.Pose2())
    assert (inp.count['no_pose'], inp.count['stale'], inp.count['error']) == (0, 0, 0)
    assert inp.recognition.last_dt_img == pytest.approx(0.0, abs=1e-6)
    assert any(line.startswith('[CAMIN] key=1 ahead_s=4.50 ') for _, line in node.lines)
    nav_end[0] = 16.0         # navigation drained further; a 3 s buffer would hold only 15.0 .. 18.0 s now
    arrive(51, 81)            # to 18.0 s
    inp.keyframe(2, 12.5, 4.0, gtsam.Pose2())
    assert (inp.count['no_pose'], inp.count['stale'], inp.count['error']) == (0, 0, 0)
    assert inp.count['added'] + inp.count['no_floor'] == 2      # both keyframes used their own image
    assert min(t for t, _ in inp.images) >= 10.5                # pruned back to the last keyframe processed


def test_the_image_buffer_reaches_back_no_further_than_the_navigation_history(load_module, tmp_path):
    """The buffer's memory ceiling is the navigation pairing's history — an older image has no pose (the
    ponytail note at CameraLoopInput.HISTORY_S); it follows the pairer's own default."""
    import inspect
    from types import SimpleNamespace
    m = _input_module(load_module)
    from stonefish_slam.core.lignav import SonarNavPairer
    assert m.CameraLoopInput.HISTORY_S == inspect.signature(SonarNavPairer.__init__).parameters['buffer_s'].default
    inp = m.CameraLoopInput.create(_FakeNode({'loop.camera.vocabulary': _voc_file(tmp_path)}), None,
                                   lambda ns: gtsam.Pose3())
    for k in range(401):      # 40 s at 10 Hz and no keyframe processed
        inp._on_image(_stamp(SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0))),
                             round(100.0 + 0.1 * k, 3)))
    ts = [t for t, _ in inp.images]
    assert ts[-1] - ts[0] <= m.CameraLoopInput.HISTORY_S + 1e-6 and len(ts) >= 300
    assert inp.count['received'] == 401


def test_images_the_middleware_reports_lost_are_counted(load_module, tmp_path):
    """The arrival rate fell to 3.8-6.6 Hz at load ~40: images lost in transport (the middleware's
    message_lost event) are counted apart from the ones that reached the callback."""
    from types import SimpleNamespace
    m = _input_module(load_module)
    inp = m.CameraLoopInput.create(_FakeNode({'loop.camera.vocabulary': _voc_file(tmp_path)}), None,
                                   lambda ns: gtsam.Pose3())
    inp._on_lost(SimpleNamespace(total_count=7, total_count_change=3))
    assert inp.count['lost'] == 7 and inp.count['received'] == 0
