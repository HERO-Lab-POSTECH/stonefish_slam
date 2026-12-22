"""Independent motion and observability checks for sonar GNC."""
import numpy as np
import pytest


@pytest.fixture
def gnc(load_module):
    return load_module("stonefish_slam/core/sonar_gnc.py", "sonar_gnc")


def test_rigid_motion_and_schur_ratio(gnc):
    p = np.array([[1., 0], [0, 1], [-1, 0], [0, -1]]) + [3., 0.]
    q = p @ [[0., 1.], [-1., 0.]] + [2., -1.]
    pose, ratio, n = gnc.estimate_motion(p, q, .079)
    np.testing.assert_allclose(pose, [2., -1., np.pi/2], atol=1e-12)
    assert ratio == pytest.approx(.1)
    assert n == pytest.approx(4)


def test_bad_association(gnc):
    p = np.mgrid[0:8, 0:8].reshape(2, -1).T.astype(float)
    q = p + [.77, -.32]
    q[-1] = [-20., 13.]
    pose, ratio, n = gnc.estimate_motion(p, q, .079)
    np.testing.assert_allclose(pose, [.77, -.32, 0.], atol=1e-6)
    assert 0 < ratio < 1
    assert n == pytest.approx(63)


def test_no_geometry(gnc):
    p = np.zeros((3, 2))
    assert gnc.estimate_motion(p, p, .079)[0] is None
    assert gnc.sonar_features(None, 2., (.5, 40), 2., .5)[1] is None
    assert gnc.match_features((p, None), (p, None), .079)[0] is None


def test_descriptors_permutation_and_duplicate(gnc):
    p = np.array([[1., 2.], [2., 0], [0., 1], [1., 2.]])
    d = np.eye(4, dtype='f')
    q = p + [.42, -.5]
    pose, _, _, n = gnc.match_features((p, d), (q[::-1].copy(), d[::-1].copy()), .079)
    assert n == 3
    np.testing.assert_allclose(pose, [.42, -.5, 0.], atol=1e-12)
