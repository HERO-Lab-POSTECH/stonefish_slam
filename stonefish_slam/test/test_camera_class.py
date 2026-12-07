"""core/camera_class.py — arc projection, pooling, class maps (T3 of tracks/cam-a.md).

Numpy-only module, path-loaded like test_semantic_labels.py.
"""
import numpy as np
import pytest

REL = "stonefish_slam/core/camera_class.py"
K = [417.0, 0.0, 320.0, 0.0, 417.0, 240.0, 0.0, 0.0, 1.0]
MOUNT_RPY = (np.radians(60.0), 0.0, np.pi / 2)   # 30 deg down, the .scn value


def _mod(load_module):
    return load_module(REL, "camera_class_under_test")


def _colocated(m, prior=(0.8, 0.2), n=21):
    clf = m.SonarCameraClassifier([0.0, 0.0, 0.0], 30.0, 20.0, prior, n)
    cam = m.CameraView(K, 640, 480, [0.0, 0.0, 0.0], MOUNT_RPY)
    return clf, cam


def test_forward_sensor_rotation_matches_scn_rpy(load_module):
    m = _mod(load_module)
    np.testing.assert_allclose(m.forward_sensor_rotation(30.0), m.rpy_matrix(*MOUNT_RPY), atol=1e-12)
    # boresight (optical +z) points forward and 30 deg down in FRD
    z = m.forward_sensor_rotation(30.0)[:, 2]
    np.testing.assert_allclose(z, [np.cos(np.radians(30)), 0.0, np.sin(np.radians(30))], atol=1e-12)


def test_arc_fraction_is_exact_for_a_half_image_class(load_module):
    """Co-located camera, class 1 on the image rows >= 236.

    For bearing 0 the arc sample at elevation v lands on row cy + fy tan v
    (v = -1 deg -> 232.7, v = 0 -> 240), so the samples with v >= 0 (11 of 21,
    the boresight included) are class 1: p(class 1) = 11/21 exactly, no blur.
    """
    m = _mod(load_module)
    clf, cam = _colocated(m)
    maps = np.zeros((2, 480, 640))
    maps[0, :236] = 1.0
    maps[1, 236:] = 1.0
    p = clf.point_probs([10.0], [0.0], [(cam, maps, 0.0)])
    np.testing.assert_allclose(p[0], [10 / 21, 11 / 21], atol=1e-12)


def test_point_outside_every_camera_keeps_the_prior(load_module):
    m = _mod(load_module)
    clf, cam = _colocated(m, prior=(0.7, 0.3))
    maps = np.zeros((2, 240, 320))
    maps[1] = 1.0
    # 60 deg bearing: inside the sonar fan (+-65), outside the camera (+-37.5)
    p = clf.point_probs([8.0], [np.radians(60.0)], [(cam, maps, 0.0)])
    np.testing.assert_allclose(p[0], [0.7, 0.3], atol=1e-12)
    # no camera at all
    p = clf.point_probs([8.0], [0.0], [])
    np.testing.assert_allclose(p[0], [0.7, 0.3], atol=1e-12)


def test_bearing_sign_left_points_hit_the_left_image_half(load_module):
    m = _mod(load_module)
    clf, cam = _colocated(m)
    maps = np.zeros((2, 480, 640))
    maps[1, :, :320] = 1.0          # class 1 on the left half
    maps[0, :, 320:] = 1.0
    p = clf.point_probs([10.0, 10.0], [np.radians(-20.0), np.radians(20.0)], [(cam, maps, 0.0)])
    assert p[0, 1] == pytest.approx(1.0)
    assert p[1, 1] == pytest.approx(0.0)


def test_two_identical_views_pool_to_one(load_module):
    m = _mod(load_module)
    clf, cam = _colocated(m)
    rng = np.random.default_rng(1)
    maps = rng.random((2, 120, 160))
    maps /= maps.sum(0, keepdims=True)
    r, b = rng.uniform(2, 30, 50), rng.uniform(-0.6, 0.6, 50)
    one = clf.point_probs(r, b, [(cam, maps, 2.0)])
    two = clf.point_probs(r, b, [(cam, maps, 2.0), (cam, maps, 2.0)])
    np.testing.assert_allclose(one, two, atol=1e-12)
    np.testing.assert_allclose(one.sum(1), 1.0, atol=1e-12)


def test_map_scale_does_not_change_the_answer(load_module):
    """A half-resolution map of the same scene gives the same probabilities."""
    m = _mod(load_module)
    clf, cam = _colocated(m)
    full = np.zeros((2, 480, 640))
    full[0] = 1.0
    full[:, 200:300, 100:400] = [[[0.0]], [[1.0]]]
    half = full[:, ::2, ::2]
    r, b = np.full(30, 12.0), np.linspace(-0.5, 0.5, 30)
    np.testing.assert_allclose(clf.point_probs(r, b, [(cam, full, 0.0)]),
                               clf.point_probs(r, b, [(cam, half, 0.0)]), atol=0.08)


def test_camera_offset_moves_the_projection(load_module):
    """A camera 1 m to the right sees a point straight ahead on its left side."""
    m = _mod(load_module)
    clf = m.SonarCameraClassifier([0.0, 0.0, 0.0], 30.0, 2.0, (0.5, 0.5), 3)
    cam = m.CameraView(K, 640, 480, [0.0, 1.0, 0.0], MOUNT_RPY)
    p_body = m.arc_points([10.0], [0.0], [0.0]) @ clf.R_bs.T
    u, v, front = cam.project(p_body)
    assert front.all() and u[0, 0] == pytest.approx(320.0 - 417.0 * 1.0 / 10.0, abs=1e-6)


def test_noisy_or_class_map(load_module):
    m = _mod(load_module)
    a = np.zeros((4, 4))
    a[:2] = 1.0
    b = np.zeros((4, 4))
    b[1:3] = 1.0
    out = m.class_map_from_instances(4, 4, 1, [(0, 0.5, a), (0, 0.5, b)])
    assert out[1, 1, 0] == pytest.approx(0.75)      # both: 1 - 0.5 * 0.5
    assert out[1, 0, 0] == pytest.approx(0.5)
    assert out[1, 3, 0] == pytest.approx(0.0)
    np.testing.assert_allclose(out.sum(0), 1.0)


def test_class_map_roundtrip(load_module):
    m = _mod(load_module)
    rng = np.random.default_rng(2)
    maps = rng.random((3, 5, 7))
    maps /= maps.sum(0, keepdims=True)
    back = m.decode_class_map(m.encode_class_map(maps), 5, 7, 3)
    np.testing.assert_allclose(back, maps, atol=3 / 255)


def test_projection_sigma_terms(load_module):
    m = _mod(load_module)
    step = np.radians(130.0) / 512
    assert m.projection_sigma_px(417.0, step, 0.0, 0.0) == pytest.approx(417.0 * step / np.sqrt(12))
    s = m.projection_sigma_px(417.0, 0.0, 0.2, 0.05, np.radians(0.5))
    assert s == pytest.approx(417.0 * np.hypot(0.01, np.radians(0.5)))


def test_platt_calibration(load_module):
    m = _mod(load_module)
    maps = np.zeros((2, 1, 3))
    maps[1] = [[0.0, 0.5, 0.9]]
    maps[0] = 1.0 - maps[1]
    near_identity = m.calibrate_class_map(maps, [1.0], [0.0])
    np.testing.assert_allclose(near_identity, maps, atol=1e-4)
    out = m.calibrate_class_map(maps, [0.5], [0.2])
    z = 0.5 * np.log(0.9 / 0.1) + 0.2
    assert out[1, 0, 2] == pytest.approx(1 / (1 + np.exp(-z)))
    assert out[1, 0, 1] == pytest.approx(1 / (1 + np.exp(-0.2)))
    np.testing.assert_allclose(out.sum(0), 1.0)
    with pytest.raises(ValueError):
        m.calibrate_class_map(maps, [1.0, 1.0], [0.0])


def test_labels_follow_the_keyframe_convention(load_module):
    m = _mod(load_module)
    p = np.array([[0.9, 0.1], [0.3, 0.7]])
    assert m.labels_from_probs(p).tolist() == [0, 1]
    assert m.labels_from_probs(np.zeros((0, 2))).dtype == np.uint8
