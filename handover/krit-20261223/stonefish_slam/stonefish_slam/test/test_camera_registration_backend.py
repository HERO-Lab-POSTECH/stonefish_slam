"""core/camera_place_recognition.py — the registration backend of CameraPlaceRecognition (tracks/stereo-loop-module-
design.md T3, U4's body half and U5's null-condition half): the ground method keeps the arithmetic it had before
the split; the body asks any backend through entry / register / carry / covariance / conditions.
"""
from types import SimpleNamespace

import numpy as np
import pytest

gtsam = pytest.importorskip('gtsam')
pytest.importorskip('cv2')

REL = 'stonefish_slam/core/camera_place_recognition.py'


@pytest.fixture
def cpr(load_module):
    load_module('stonefish_slam/core/visual_odometry.py', 'stonefish_slam.core.visual_odometry')
    return load_module(REL, 'camera_place_recognition_under_test')


def _voc(cpr):
    return cpr.Vocabulary(np.zeros((4, 32), np.uint8), np.ones(4))


def _ground_rec(cpr, **kw):
    return cpr.CameraPlaceRecognition(_voc(cpr), ground_sigma=0.05, cov_scale=0.01, scale_sigma=0.12, **kw)


def _floor_entries(cpr, rec, rng):
    """Two keyframes seeing one floor (turn 0.4, scale 1.2, far nadir), their D's with covariances."""
    c, n = np.array([3.0, 2.0]), 150
    rec.nadir = c
    A = np.c_[rng.uniform(4, 13, n), rng.uniform(-4, 4, n)]
    des = rng.integers(0, 256, (n, 32), dtype=np.uint8)
    B = c + 1.2 * (A - c) @ cpr._rot(0.4).T + np.array([4.0, -2.5]) + rng.normal(scale=0.05, size=A.shape)
    rec.entries = {0: dict(floor=(B, des), D=gtsam.Pose2(0.2, -0.1, 0.03), D_cov=np.diag([1e-4, 2e-4, 3e-5])),
                   1: dict(floor=(A, des), D=gtsam.Pose2(-0.3, 0.05, -0.02), D_cov=np.diag([2e-4, 1e-4, 4e-5]))}


def test_the_ground_backend_measures_with_the_arithmetic_it_replaced(cpr):
    """U9, unit level: measure() is exactly cov_scale ground_sigma^2 U + scale_sigma^2 / 2 F + d_covariance, U and F
    from measure_parts — equal bit for bit, as before the registration became a backend."""
    rec = _ground_rec(cpr)
    _floor_entries(cpr, rec, np.random.default_rng(0))
    z, cov, n = rec.measure(1, 0)
    zk, U, F, n2, scale = rec.measure_parts(1, 0)
    assert n == n2 and n > 100 and scale == pytest.approx(1.2, abs=0.05)
    assert (z.x(), z.y(), z.theta()) == (zk.x(), zk.y(), zk.theta())
    expected = rec.cov_scale * rec.ground_sigma ** 2 * U + 0.5 * rec.scale_sigma ** 2 * F + rec.d_covariance(1, 0, zk)
    assert np.array_equal(cov, expected)
    assert rec.backend.method == 'ground'


def test_the_ground_null_conditions_are_the_ones_the_shipped_prior_was_drawn_under(cpr):
    rec = _ground_rec(cpr, mount=[0.3, -0.06, 0.0, 1.0472, 0.0, 1.571], top_k=5)
    g = rec.GROUND_GRID
    assert rec.null_conditions() == dict(gate=rec.gate, top_k=5, vocabulary=rec.vocabulary.digest(),
                                         n_features=rec.n_features, ground_grid=[g['res'], *g['fwd'], *g['lat']],
                                         mount=rec.mount)


class _FakeBackend:
    """A backend that registers by a table, carries its own D (not the entry's) and has its own conditions."""
    method = 'fake'

    def __init__(self, table):
        self.table, self.entered = table, []

    def bind(self, rec):
        self.rec = rec

    def entry(self, floor, stereo=None):
        self.entered.append(stereo)
        return dict(reg=dict(D=stereo['D']))

    def register(self, ei, ej):
        r = self.table.get((id(ei), id(ej)))
        return (None, 0, None) if r is None else r

    def carry(self, entry):
        return entry['reg']['D']

    def covariance(self, fit, Ad):
        return fit['B'] + np.diag([1e-3, 2e-3, 3e-3])

    def conditions(self):
        return dict(method='fake', weights='abc')


def test_the_body_carries_with_the_backends_d_and_adds_the_entrys_d_covariance(cpr):
    """U4 (body): a failed registration is no measurement and a null draw of 0 inliers; a measurement is the
    registration carried by the backend's D's, its covariance the backend's plus d_covariance from the entry's."""
    Di_reg, Dj_reg = gtsam.Pose2(0.1, 0.2, 0.05), gtsam.Pose2(-0.2, 0.1, -0.04)
    rec = cpr.CameraPlaceRecognition(_voc(cpr), 0.5, 1.0, backend=_FakeBackend({}))
    ei = dict(D=gtsam.Pose2(9.0, 9.0, 1.0), D_cov=np.diag([1e-4, 1e-4, 1e-5]), reg=dict(D=Di_reg))
    ej = dict(D=gtsam.Pose2(-9.0, 9.0, -1.0), D_cov=np.diag([2e-4, 2e-4, 2e-5]), reg=dict(D=Dj_reg))
    rec.entries = {1: ei, 0: ej}
    z, B = (1.0, -0.5, 0.2), np.diag([4e-3, 5e-3, 6e-3])
    rec.backend.table[(id(ei), id(ej))] = (z, 37, dict(B=B))
    m = rec.measure(1, 0)
    zk = Dj_reg.compose(gtsam.Pose2(*z)).compose(Di_reg.inverse())      # the backend's D's, not the entries'
    assert m is not None and m[2] == 37
    np.testing.assert_allclose([m[0].x(), m[0].y(), m[0].theta()], [zk.x(), zk.y(), zk.theta()], atol=1e-12)
    expected = B + np.diag([1e-3, 2e-3, 3e-3]) + rec.d_covariance(1, 0, zk)
    np.testing.assert_allclose(m[1], 0.5 * (expected + expected.T), rtol=1e-12, atol=1e-15)
    assert not np.allclose(rec.d_covariance(1, 0, zk), 0.0)               # the entries' D_cov count
    # a pair the backend cannot register: no measurement, and a draw of 0 inliers joins the null
    assert rec.measure(0, 1) is None
    assert rec.add_null(0, [1]) == 1 and list(rec.null) == [0]
    assert rec.measure(5, 0) is None                                      # no such keyframe


def test_a_pair_the_backend_did_not_attempt_is_no_null_draw_and_a_failed_one_is_a_draw_of_zero(cpr):
    """n None = not attempted (no pool entry, not in ``drawn``, retried later); n 0 = attempted and failed (a draw
    of 0 inliers)."""
    rec = cpr.CameraPlaceRecognition(_voc(cpr), 0.5, 1.0, backend=_FakeBackend({}))
    e0, e1, e2 = (dict(D=gtsam.Pose2(), reg=dict(D=gtsam.Pose2())) for _ in range(3))
    rec.entries = {0: e0, 1: e1, 2: e2}
    rec.backend.table[(id(e1), id(e0))] = (None, None, None)              # not attempted
    rec.backend.table[(id(e2), id(e0))] = (None, 0, None)                 # attempted, failed
    assert rec.add_null(1, [0]) == 0 and list(rec.null) == [] and rec.drawn == set()
    assert rec.add_null(2, [0]) == 1 and list(rec.null) == [0] and rec.drawn == {(2, 0)}
    rec.backend.table[(id(e1), id(e0))] = (None, 3, None)                 # later attempted: now a draw
    assert rec.add_null(1, [0]) == 1 and list(rec.null) == [0, 3]


def test_add_hands_the_backend_its_own_input_and_keeps_what_it_returns(cpr):
    """Exercise a backend with ground preparation and its own registration data."""
    backend = _FakeBackend({})
    backend.prepare = cpr.GroundRegistration.prepare.__get__(backend)
    rec = cpr.CameraPlaceRecognition(_voc(cpr), 0.5, 1.0, backend=backend)
    pts = np.random.default_rng(1).uniform(2, 10, (30, 2)).astype(np.float32)
    rec.ground = SimpleNamespace(features=lambda gray, alt, R: None if alt is None else (pts, None))
    gray = np.random.default_rng(2).integers(0, 255, (48, 64), dtype=np.uint8)
    D = gtsam.Pose2(0.5, 0.0, 0.0)
    stereo = dict(D=gtsam.Pose2(0.4, 0.0, 0.0))
    assert rec.add(3, gray, 4.0, np.eye(3), D, stereo=stereo) is True
    assert backend.entered == [stereo] and rec.entries[3]['reg']['D'] is stereo['D'] and rec.entries[3]['D'] is D
    assert rec.sector(3) == cpr.footprint_sector(pts, D)
    assert rec.add(4, gray, None, np.eye(3), D, stereo=stereo) is False and 4 not in rec.entries
    assert len(backend.entered) == 1                                      # no floor: the backend is not asked


def test_a_null_pool_drawn_by_one_method_is_refused_by_the_other(cpr, tmp_path):
    """U5 (conditions): the ground prior carries no method, a backend with its own conditions refuses it, and
    the pool of the other backend is refused by the ground one."""
    ground = _ground_rec(cpr, mount=[0.3, -0.06, 0.0, 1.0472, 0.0, 1.571])
    other = cpr.CameraPlaceRecognition(_voc(cpr), 0.5, 1.0, backend=_FakeBackend({}))
    cpr.save_null_prior(str(tmp_path / 'ground.npz'), np.arange(600), ground.null_conditions())
    cpr.save_null_prior(str(tmp_path / 'other.npz'), np.arange(600), other.null_conditions())
    assert cpr.load_null_prior(str(tmp_path / 'ground.npz'), ground)[1] == ''
    assert cpr.load_null_prior(str(tmp_path / 'other.npz'), other)[1] == ''
    null, why = cpr.load_null_prior(str(tmp_path / 'ground.npz'), other)
    assert null is None and 'method' in why
    null, why = cpr.load_null_prior(str(tmp_path / 'other.npz'), ground)
    assert null is None and 'other conditions' in why
