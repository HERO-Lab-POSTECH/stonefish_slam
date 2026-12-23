# SPDX-FileCopyrightText: 2026 Seungmin Kim
#
# SPDX-License-Identifier: GPL-3.0-or-later
"""Depth-ray evidence judged with the map as it stands (camera_ism.ray_evidence_given_map).

Expected values are the model's own definition worked out another way (every occupancy configuration of a
ray's voxels summed by brute force) and what a surface seen many times must look like, not the code's output.
The module is path-loaded (conftest `load_module`), as in test_camera_sonar_map.py.
"""
import itertools

import numpy as np
import pytest

CAM = "stonefish_slam/core/camera_ism.py"
STEREO = "stonefish_slam/core/stereo_depth.py"
RES, PRIOR, RMAX = 0.3, 0.3 / 40.0, 120.0
DOWN = np.array([[0.0, 0.0, 1.0]])
ORIGIN = np.array([0.05, 0.05, 0.0])        # inside one voxel column: the ray stays in it


@pytest.fixture
def cam(load_module):
    return load_module(CAM, "camera_ism_given_map_under_test")


def column(q_by_k):
    def occupancy_of(centres):
        k = np.floor(centres[:, 2] / RES).astype(int)
        return np.array([q_by_k.get(int(i), PRIOR) for i in k])
    return occupancy_of


def one_ray(cam, r, sigma, eps, q_by_k):
    pts, ev, hits = cam.ray_evidence_given_map(ORIGIN, DOWN, [r], [sigma], [eps], RMAX, PRIOR, RES, column(q_by_k))
    order = np.argsort(pts[:, 2])
    assert np.all(hits == 1)
    return np.floor(pts[order, 2] / RES).astype(int), ev[order]


@pytest.mark.parametrize("r, sigma, eps", [(1.4, 0.25, 0.1), (1.0, 0.05, 0.01), (1.7, 0.6, 0.3)])
def test_evidence_is_the_likelihood_ratio_summed_over_every_map(cam, r, sigma, eps):
    q = np.random.RandomState(0).uniform(0.0, 1.0, 40)
    k, ev = one_ray(cam, r, sigma, eps, {i: q[i] for i in range(40)})
    K = len(k)
    assert K <= 13 and np.array_equal(k, np.arange(K))
    length = min(r + cam.TAIL_SIGMAS * sigma, RMAX)
    sampled = np.ceil(length / (0.5 * RES)) * 0.5 * RES
    a, b = np.arange(K) * RES, np.minimum((np.arange(K) + 1) * RES, sampled)
    cdf = lambda x: cam.first_surface_cdf(x, r, sigma, eps, RMAX)  # noqa: E731
    g = (cdf(b) - cdf(a)) / (b - a)
    tail = PRIOR / RES * (cdf(RMAX) - cdf(length)) + eps / RMAX
    for i in range(K):
        like = [0.0, 0.0]
        for m in itertools.product((0, 1), repeat=K):
            w = np.prod([q[j] if m[j] else 1.0 - q[j] for j in range(K) if j != i])
            first = next((n for n in range(K) if m[n]), None)
            like[m[i]] += w * (tail if first is None else g[first])
        assert ev[i] == pytest.approx(np.log(like[1] / like[0]), abs=1e-9)


def test_a_known_surface_explains_the_ray(cam):
    surface = 10                                   # voxel [3.0, 3.3) known occupied, the water in front known empty
    known = {k: 1e-4 for k in range(surface)}
    known[surface] = 0.999
    k, ev = one_ray(cam, 3.15, 0.3, 0.05, known)
    assert np.all(ev[k < surface - 4] < -3.0)       # passed through: cleared
    assert abs(ev[k == surface + 2][0]) < 1e-2      # hidden behind the surface: the ray says nothing
    k, ev = one_ray(cam, 3.15, 0.3, 0.05, {})
    assert ev[k == surface][0] > 2.0 and ev[k == 2][0] < -2.0     # unknown map: + at the range, - in front


def test_a_surface_seen_fifty_times_does_not_grow_towards_the_sensor(cam):
    truth, sigma, eps = 6.0, 0.5, 0.05              # range noise wider than a voxel
    surface = int(np.floor(truth / RES))
    front = {}
    for name in ("independent", "given_map"):
        rng = np.random.RandomState(1)
        stored = {}

        def occupancy_of(centres, stored=stored):
            k = np.floor(centres[:, 2] / RES).astype(int)
            odds = np.exp(np.array([stored.get(int(i), 0.0) for i in k])) * PRIOR / (1.0 - PRIOR)
            return odds / (1.0 + odds)
        for _ in range(50):
            r = truth + sigma * rng.randn()
            if name == "independent":
                pts, ev = cam.ray_evidence(ORIGIN, DOWN, [r], [sigma], [eps], RMAX, PRIOR, RES)
                k = np.floor(pts[:, 2] / RES).astype(int)
                cells = np.unique(k)
                ev = np.array([ev[k == c].mean() for c in cells])
            else:
                pts, ev, _ = cam.ray_evidence_given_map(ORIGIN, DOWN, [r], [sigma], [eps], RMAX, PRIOR, RES,
                                                        occupancy_of)
                cells = np.floor(pts[:, 2] / RES).astype(int)
            for c, v in zip(cells, ev):
                stored[int(c)] = stored.get(int(c), 0.0) + float(v)
        front[name] = surface - min(c for c, v in stored.items() if v > 0.0)
    assert front["given_map"] <= 1                  # the true surface lies on the edge of the surface voxel
    assert front["independent"] >= 3                # the slab the independent model builds (tracks/map-m1.md 9)


def test_running_noise_fits_what_the_whole_sample_fits(load_module):
    sd = load_module(STEREO, "stereo_depth_running_under_test")
    rng = np.random.RandomState(2)
    d = np.rint(np.r_[0.3 * rng.randn(40000), rng.uniform(-32, 32, 4000)] * 16) / 16      # the matcher's quantum
    centres = (np.arange(2 * 32 * 16 + 1) - 32 * 16) / 16
    counts = np.bincount(np.rint(d * 16).astype(int) + 32 * 16, minlength=len(centres))
    assert sd.fit_lr_noise(centres, 32, counts=counts) == pytest.approx(sd.fit_lr_noise(d, 32), rel=1e-9)
