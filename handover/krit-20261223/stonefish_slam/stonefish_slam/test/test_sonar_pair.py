"""Mathematical checks for the two-scan registration experiment."""
import numpy as np
import pytest


@pytest.fixture
def register(load_module):
    return load_module("stonefish_slam/core/sonar_pair.py", "pair").register_pair


def grid():
    return np.mgrid[0:10, 0:8].reshape(2, -1).T.astype(float)


def test_exact_motion_despite_seed_and_partial_overlap(register):
    p = grid()
    yaw = 0.184
    c, s = np.cos(yaw), np.sin(yaw)
    q = p[:65] @ [[c, s], [-s, c]] + [0.95, -0.17]
    # Unrelated points cannot vote repeatedly for the same target.
    q = np.vstack([q, grid() + [100, 30]])
    for dx in (-.079, .079):
        result = register(p, q, (0.95 + dx, -.17, .18), .079, 50, 3., .5236)
        np.testing.assert_allclose(result, [.95, -.17, yaw], atol=1e-12)


def test_mutual_support_not_input_size(register):
    p = grid()
    assert register(p, np.repeat(p[:49], 3, axis=0), (0, 0, 0), .079, 50, 3., .5236) is None
    assert register(p, np.repeat(p[:50], 3, axis=0), (0, 0, 0), .079, 50, 3., .5236) is not None


def test_invalid_and_unobservable(register):
    p = grid()
    for q in (p[:0], np.zeros_like(p), p + np.nan, p+100):
        assert register(p, q, (0, 0, 0), .079, 50, 3., .5236) is None
    with pytest.raises(ValueError):
        register(p, p, (0, 0, 0), 0, 50, 3., .5236)


def test_yaw_wrap_and_existing_limits(register):
    p = grid()
    np.testing.assert_allclose(
        register(p, -p, (0., 0., -np.pi+.001), .079, 50, 3., .5236)[:2], 0, atol=1e-12)
    assert register(p, p+.1, (0, 0, 0), .079, 50, .05, .5236) is None
