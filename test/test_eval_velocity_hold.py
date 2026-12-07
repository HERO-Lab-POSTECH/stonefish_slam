"""velocity_hold_density (stonefish_slam/eval/noise_calibration.py): the acceleration density of
the held-velocity model, recovered from a dead-reckoning trajectory whose body velocity is a random
walk of known density (the generator's value is the expectation)."""
import numpy as np
import pytest

from stonefish_slam.eval.noise_calibration import velocity_hold_density


def test_recovers_the_random_walk_density_of_the_body_velocity():
    rng = np.random.default_rng(7)
    q, dt, n = 3.5e-3, 0.2, 200_000
    v = 0.375 + np.cumsum(rng.normal(0.0, np.sqrt(q * dt), (n, 2)), axis=0)   # m/s, per body axis
    t = np.arange(n + 1) * dt
    yaw = np.zeros(n + 1)
    xy = np.vstack([[0.0, 0.0], np.cumsum(v * dt, axis=0)])
    nav = np.column_stack([t, xy, np.zeros(n + 1), yaw])
    est = velocity_hold_density(nav)
    # the maximum over 8 lags x 2 axes of unbiased estimates sits a little above q
    assert q * 0.95 < est < q * 1.3
