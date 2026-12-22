# SPDX-FileCopyrightText: 2026 Seungmin Kim
#
# SPDX-License-Identifier: GPL-3.0-or-later
"""Camera and sonar map channels, their fusion and the map reference — synthetic scenes.

Expected values are geometry (where a plane is, how large a box is), not the
code's own output. Modules are path-loaded (conftest `load_module`) so the
package __init__ with its ROS imports stays out of the way.
"""
import numpy as np
import pytest
from scipy import ndimage

GRID = "stonefish_slam/core/evidence_grid.py"
CAM = "stonefish_slam/core/camera_ism.py"
SONAR = "stonefish_slam/core/sonar_ism.py"
STEREO = "stonefish_slam/core/stereo_depth.py"
REF = "stonefish_slam/eval/map_reference.py"


@pytest.fixture
def mods(load_module):
    return {name: load_module(path, f"{name}_under_test")
            for name, path in (("grid", GRID), ("cam", CAM), ("sonar", SONAR), ("ref", REF))}


# ----------------------------------------------------------------------------- evidence grid

def test_grid_alignment_matches_octomap_keys(mods):
    g = mods["grid"].EvidenceGrid((-1.0, -1.0, -1.0), (1.0, 1.0, 1.0), 0.5, 0.1)
    flat, inside = g.index(np.array([[0.0, 0.0, 0.0], [-0.01, 0.0, 0.0], [5.0, 0.0, 0.0]]))
    assert inside.tolist() == [True, True, False]
    # 0.0 lies in key 0 = [0, 0.5), -0.01 in key -1 = [-0.5, 0): different voxels
    assert flat[0] != flat[1]
    centers = g.centers(np.isin(np.arange(g.evidence.size), flat).reshape(g.shape))
    assert sorted(centers[:, 0].tolist()) == [-0.25, 0.25]


def test_add_frame_averages_within_a_voxel_and_counts_once(mods):
    g = mods["grid"].EvidenceGrid((0, 0, 0), (1, 1, 1), 1.0, 0.2)
    g.add_frame(np.array([[0.2, 0.2, 0.2], [0.8, 0.8, 0.8]]), np.array([2.0, -1.0]))
    assert g.evidence[0, 0, 0] == pytest.approx(0.5)
    assert g.updates[0, 0, 0] == 1


def test_fuse_adds_evidence_and_decides_at_one_half(mods):
    G = mods["grid"]
    a = G.EvidenceGrid((0, 0, 0), (2, 1, 1), 1.0, 0.2)
    b = G.EvidenceGrid.like(a)
    p = np.array([[0.5, 0.5, 0.5], [1.5, 0.5, 0.5]])
    a.add_frame(p, np.array([1.0, -3.0]))
    b.add_frame(p, np.array([1.0, 0.5]))
    f = G.fuse(a, b)
    assert f.evidence[:, 0, 0] == pytest.approx([2.0, -2.5])
    # logit(0.2) = -1.386: +2.0 crosses 0.5, a single +1.0 does not
    assert f.occupied()[:, 0, 0].tolist() == [True, False]
    assert not a.occupied()[0, 0, 0]


def test_top_surface_is_the_smallest_z_in_ned(mods):
    g = mods["grid"].EvidenceGrid((0, 0, 0), (1, 1, 4), 1.0, 0.2)
    g.add_frame(np.array([[0.5, 0.5, 1.5], [0.5, 0.5, 3.5]]), np.array([5.0, 5.0]))
    assert g.top_surface()[0, 0] == pytest.approx(1.5)


def test_prior_from_ranges(mods):
    assert mods["grid"].prior_from_ranges(0.3, [10.0, 12.0, 8.0, np.nan]) == pytest.approx(0.03)


# ----------------------------------------------------------------------------- camera ISM

def test_camera_ray_evidence_sign_follows_the_surface(mods):
    cam = mods["cam"]
    pts, ev = cam.ray_evidence(np.zeros(3), np.array([[0.0, 0.0, 1.0]]), [5.0], [0.05], [0.05],
                               50.0, 0.02, 0.2)
    z = pts[:, 2]
    assert ev[np.argmin(np.abs(z - 5.0))] > 0                 # at the surface: occupied evidence
    assert np.all(ev[z < 4.6] < 0)                            # in front: free
    assert np.all(np.abs(ev[z > 5.3]) < 0.05)                 # behind: next to nothing


def test_camera_frames_map_a_plane(mods):
    G, cam = mods["grid"], mods["cam"]
    g = G.EvidenceGrid((-6, -6, -1), (6, 6, 8), 0.25, 0.04)
    rng = np.random.RandomState(1)
    for x0 in np.linspace(-2, 2, 9):
        origin = np.array([x0, 0.0, 0.0])
        dirs = rng.normal(size=(400, 3))
        dirs[:, 2] = np.abs(dirs[:, 2]) + 1.0
        dirs /= np.linalg.norm(dirs, axis=1)[:, None]
        ranges = 5.0 / dirs[:, 2] + rng.normal(scale=0.05, size=400)     # plane z = 5 (NED, down)
        keep = cam.one_ray_per_voxel(origin + dirs * ranges[:, None], np.full(400, 0.05), 0.25)
        pts, ev = cam.ray_evidence(origin, dirs[keep], ranges[keep], np.full(len(keep), 0.05),
                                   np.full(len(keep), 0.05), 50.0, g.prior, g.resolution)
        g.add_frame(pts, ev)
    z = g.occupied_points()[:, 2]
    assert len(z) > 50
    assert np.mean(np.abs(z - 5.0) <= 0.25) > 0.9


# ----------------------------------------------------------------------------- sonar ISM

def _noise(rng, shape, sigma=1.5):
    return np.clip(np.rint(rng.normal(scale=sigma, size=shape)), 0, 255)


def test_echo_model_recovers_the_noise_of_a_mixture(mods):
    sonar = mods["sonar"]
    rng = np.random.RandomState(0)
    n = 200000
    noise = _noise(rng, int(0.8 * n))
    gam = np.clip(np.rint(rng.gamma(4.0, 20.0, size=int(0.17 * n))), 0, 255)
    uni = rng.randint(0, 256, size=int(0.03 * n))
    hist = np.bincount(np.concatenate([noise, gam, uni]).astype(int), minlength=256)
    m = sonar.EchoModel.fit(hist)
    assert m.sigma == pytest.approx(1.5, rel=0.1)
    assert m.weights[0] == pytest.approx(0.8, abs=0.02)
    assert m.log_echo[100] > m.log_noise[100]
    assert m.log_echo[0] < m.log_noise[0]


def test_pixel_evidence_free_before_echo_unknown_behind(mods):
    sonar = mods["sonar"]
    geom = sonar.FlsGeometry(60.0, 20.0, 4, 100, 0.5, 20.0, 30.0)
    rng = np.random.RandomState(0)
    hist = np.bincount(np.concatenate([_noise(rng, 50000), rng.randint(40, 200, 5000)]).astype(int),
                       minlength=256)
    echo = sonar.EchoModel.fit(hist)
    image = np.zeros((100, 4), np.uint8)
    image[50, :] = 150                         # echo at row 50 (row 0 = far)
    ev = sonar.pixel_evidence(image, echo, geom, 0.02, 0.3)
    assert np.all(ev[60:, 0] < 0)              # nearer than the echo, silent: free
    assert ev[50, 0] > 0                       # the echo: occupied evidence spread over its arc
    assert np.all(np.abs(ev[:45, 0]) < 0.05)   # farther, in its shadow: about nothing


def test_sonar_arc_is_shared_by_the_map_posterior(mods):
    G, sonar = mods["grid"], mods["sonar"]
    geom = sonar.FlsGeometry(60.0, 20.0, 4, 100, 0.5, 20.0, 30.0)
    rng = np.random.RandomState(0)
    hist = np.bincount(np.concatenate([_noise(rng, 50000), rng.randint(40, 200, 5000)]).astype(int),
                       minlength=256)
    echo = sonar.EchoModel.fit(hist)
    image = np.zeros((100, 4), np.uint8)
    image[50, :] = 150
    g = G.EvidenceGrid((-5, -15, -10), (25, 15, 10), 0.5, 0.02)
    T = np.eye(4)
    pts0, ev0 = sonar.image_evidence(image, T, echo, geom, g.prior, g.resolution, prior_map=g)
    _, ev_uniform = sonar.image_evidence(image, T, echo, geom, g.prior, g.resolution)
    # an empty map is the uniform prior: same verdicts
    assert np.all(ev0[ev_uniform < -0.5] < 0) and np.all(ev0[ev_uniform > 0.5] > 0)
    on_arc = np.abs(np.linalg.norm(pts0, axis=1) - geom.ranges[50]) < 1e-6
    marked = pts0[np.flatnonzero(on_arc)[len(np.flatnonzero(on_arc)) // 2]]
    g.add_frame(marked[None, :], np.array([8.0]))       # the map already holds one reflector on that arc
    pts1, ev1 = sonar.image_evidence(image, T, echo, geom, g.prior, g.resolution, prior_map=g)
    same_voxel = np.all(np.floor(pts1 / 0.5) == np.floor(marked / 0.5), axis=1)
    others = on_arc & ~same_voxel
    # the echo is explained by the known reflector: its neighbours on the arc gain less
    assert ev1[others].mean() < ev0[others].mean()


def test_sonar_frames_carve_down_to_the_floor(mods):
    G, sonar = mods["grid"], mods["sonar"]
    geom = sonar.FlsGeometry(60.0, 20.0, 64, 100, 0.5, 20.0, 30.0)
    floor = 6.0
    rng = np.random.RandomState(2)

    def render(x0):
        img = _noise(rng, (100, 64))
        for j, b in enumerate(geom.bearings):
            for e in np.linspace(-geom.vertical_fov / 2, geom.vertical_fov / 2, 41):
                d = geom.T_base_sonar[:3, :3] @ np.array([np.cos(e) * np.cos(b), np.cos(e) * np.sin(b), np.sin(e)])
                if d[2] <= 0:
                    continue
                r = floor / d[2]
                row = int(round((geom.range_max - r) / ((geom.range_max - geom.range_min) / geom.num_bins)))
                if 0 <= row < 100:
                    img[row, j] = min(255.0, 10.0 + rng.gamma(4.0, 25.0))     # echoes vary like real ones
        return img.astype(np.uint8)

    # Two parallel passes, a frame every half voxel: a floor voxel meets the
    # first-return arc a few times, a water voxel is carved by the nearer views.
    poses = [(x0, y0) for y0 in (0.0, 1.5) for x0 in np.arange(0.0, 12.0, 0.25)]
    images = [render(x0) for x0, _ in poses]           # flat floor: the image does not depend on y
    hist = sum(np.bincount(im.ravel(), minlength=256) for im in images)
    echo = sonar.EchoModel.fit(hist)
    g = G.EvidenceGrid((-2, -12, -2), (30, 12, 9), 0.5, 0.03)
    for (x0, y0), im in zip(poses, images):
        T = np.eye(4)
        T[:2, 3] = x0, y0
        pts, ev = sonar.image_evidence(im, T, echo, geom, g.prior, g.resolution, beam_stride=2)
        g.add_frame(pts, ev)
    z = g.occupied_points()[:, 2]
    assert len(z) > 50
    assert np.mean(np.abs(z - floor) <= 0.5) > 0.8


# ----------------------------------------------------------------------------- signed-distance map

def _down_camera(rng, position, plane_z, sigma, eps=0.05, f=60.0, size=(48, 40)):
    """A synthetic stereo frame (`StereoDepth.measure` layout) of the plane z = plane_z (NED),
    seen by a camera at `position` looking straight down (camera axes = world axes)."""
    w, h = size
    u, v = (a.ravel() for a in np.meshgrid(np.arange(w), np.arange(h)))
    d = np.stack([(u - w / 2) / f, (v - h / 2) / f, np.ones(len(u))], axis=1)
    d /= np.linalg.norm(d, axis=1)[:, None]
    T = np.eye(4)
    T[:3, 3] = position
    r = (plane_z - position[2]) / d[:, 2]
    m = {'directions': d, 'ranges': r + rng.normal(scale=sigma, size=len(r)), 'sigmas': np.full(len(r), sigma),
         'eps': np.full(len(r), eps), 'pixels': np.stack([u, v], axis=1), 'rect_rotation': np.eye(3),
         'rect_projection': (f, w / 2, h / 2), 'image_size': (w, h)}
    return T, m


def _add_camera_frame(cam, g, T, m, max_range=200.0):
    keep = cam.one_ray_per_voxel(T[:3, 3] + m['directions'] * m['ranges'][:, None], m['eps'], g.resolution)
    return g.add_votes(*cam.signed_distance_votes(g, m, T, max_range, keep))


def _render_floor(sonar, geom, rng, floor, T):
    """FLS image of a horizontal floor z = floor (NED) seen from pose T: noise, echoes at the floor."""
    img = _noise(rng, (geom.num_bins, geom.num_beams))
    step = (geom.range_max - geom.range_min) / geom.num_bins
    for j, b in enumerate(geom.bearings):
        for e in np.linspace(-geom.vertical_fov / 2, geom.vertical_fov / 2, 81):
            d = T[:3, :3] @ geom.T_base_sonar[:3, :3] @ np.array([np.cos(e) * np.cos(b), np.cos(e) * np.sin(b), np.sin(e)])
            if d[2] <= 0:
                continue
            row = int(round((geom.range_max - (floor - T[2, 3]) / d[2]) / step))
            if 0 <= row < geom.num_bins:
                img[row, j] = min(255.0, 10.0 + rng.gamma(4.0, 25.0))
    return img.astype(np.uint8)


def test_signed_distance_grid_counts_a_frame_once_and_needs_observed_neighbours(mods):
    G = mods["grid"]
    g = G.SignedDistanceGrid((0, 0, 0), (1, 1, 3), 1.0)
    # one frame, two votes on voxel z0: averaged, counted once
    g.add_votes([0, 0], [1.0, 0.5], [1.0, 0.5])
    assert g.weight[0, 0, 0] == pytest.approx(0.75) and g.weighted[0, 0, 0] == pytest.approx(0.625)
    g.add_votes([1], [-0.4], [1.0])                       # z1 behind the surface
    occ = g.occupied()[0, 0]
    assert occ.tolist() == [False, True, False]           # z1 is inside and borders the observed z0
    h = G.SignedDistanceGrid((0, 0, 0), (1, 1, 3), 1.0)
    h.add_votes([1], [-0.4], [1.0])                       # inside, but its neighbours are unknown
    assert not h.occupied().any() and h.inside()[0, 0, 1]
    f = G.fuse_signed_distance(g, h)
    assert f.weighted[0, 0, 1] == pytest.approx(-0.8) and f.occupied()[0, 0, 1]


def test_signed_distance_top_needs_an_observed_outside_voxel_directly_above(mods):
    """The surface is a + to - crossing seen from above (tracks/map-m1.md 12). A weak inside voxel under
    unknown space with water below (a mismatch at vehicle depth, A-r2 2026-12-08: the column's top 6.6 m too
    high) is a back face, not the top; a wall voxel that borders water only sideways is not a top either."""
    G = mods["grid"]
    g = G.SignedDistanceGrid((0, 0, 0), (1, 1, 6), 1.0)
    # z0-z1 unknown, z2 weakly inside, z3-z4 water, z5 inside: the real top
    g.add_votes([2, 3, 4, 5], [-0.05, 0.9, 0.9, -0.8], [1.0] * 4)
    assert g.occupied()[0, 0].tolist() == [False] * 5 + [True]
    h = G.SignedDistanceGrid((0, 0, 0), (2, 1, 4), 1.0)
    flat = lambda i, k: int(np.ravel_multi_index((i, 0, k), h.shape))
    # x0: a block from z1 down; x1: water down to z2, floor at z3
    h.add_votes([flat(0, 0), flat(0, 1), flat(0, 2), flat(0, 3), flat(1, 0), flat(1, 1), flat(1, 2), flat(1, 3)],
                [1, -1, -1, -1, 1, 1, 1, -1], [1.0] * 8)
    occ = h.occupied()[:, 0]
    assert occ[0].tolist() == [False, True, False, False]     # x0 z2: water beside it only, a wall
    assert occ[1].tolist() == [False, False, False, True]


def test_a_block_with_a_rare_disparity_keeps_its_top(mods):
    """A 2 m block on the floor, its top weakly textured (eps 0.3), seen by 20 frames: the top is mapped in
    the block's voxel. The per-row disparity prior of 2026-12-08 (c21d2c5), fitted on frames that saw only
    the floor, read the block's disparity as a mismatch and voted its top free (tracks/map-m1.md 13)."""
    G, cam = mods["grid"], mods["cam"]
    plane, top, half = 9.92, 7.85, 1.0                      # top voxel [7.8, 8.1): centre 7.95, 1 sigma behind
    g = G.SignedDistanceGrid((-6, -6, -1), (6, 6, 13), 0.3)
    rng = np.random.RandomState(9)
    for k in range(20):
        T, m = _down_camera(rng, (rng.uniform(-1, 1), rng.uniform(-1, 1), 0.0), plane, 0.1)
        t = top / m['directions'][:, 2]                       # camera at depth 0
        x, y = T[0, 3] + m['directions'][:, 0] * t, T[1, 3] + m['directions'][:, 1] * t
        on = (np.abs(x) < half) & (np.abs(y) < half)
        m['ranges'][on] = t[on] + rng.normal(scale=0.1, size=on.sum())
        m['eps'][on] = 0.3
        _add_camera_frame(cam, g, T, m)
    xs, ys = g.column_centers()
    block = (np.abs(xs[:, None]) < half - 0.3) & (np.abs(ys[None, :]) < half - 0.3)
    assert block.sum() == 16
    assert np.all(np.isclose(g.top_surface()[block], 7.95))


def test_signed_distance_puts_the_top_on_a_plane_seen_with_noise_wider_than_a_voxel(mods):
    """Range noise sigma 0.5 m over voxels of 0.3 m: the surface must sit in the plane's voxel and
    cover the plane. The log-odds camera model turns a slab around the plane occupied and lifts the
    top (checked here on the same rays); the once-per-voxel posterior of 2026-12-08 (bebb704) kept
    the top but lost the coverage, because no voxel's surface probability passed 0.5."""
    G, cam = mods["grid"], mods["cam"]
    plane, sigma = 9.92, 0.5                                  # plane voxel [9.9, 10.2), centre 10.05 behind it
    g = G.SignedDistanceGrid((-6, -6, -1), (6, 6, 13), 0.3)
    old = G.EvidenceGrid((-6, -6, -1), (6, 6, 13), 0.3, 0.03)
    rng = np.random.RandomState(4)
    for k in range(100):
        T, m = _down_camera(rng, (rng.uniform(-1, 1), rng.uniform(-1, 1), 0.0), plane, sigma)
        _add_camera_frame(cam, g, T, m)
        keep = cam.one_ray_per_voxel(T[:3, 3] + m['directions'] * m['ranges'][:, None], m['eps'], 0.3)
        old.add_frame(*cam.ray_evidence(T[:3, 3], m['directions'][keep], m['ranges'][keep], m['sigmas'][keep],
                                        m['eps'][keep], 200.0, old.prior, old.resolution))
    centre = (slice(12, 28), slice(12, 28))                   # the central 4.8 m x 4.8 m
    top = g.top_surface()[centre]
    assert np.isfinite(top).mean() > 0.95                     # coverage kept
    assert np.mean(np.isclose(top, 10.05)) > 0.95             # the top is the plane's voxel
    assert np.nanmedian(old.top_surface()[centre]) <= 10.05 - 0.3   # the log-odds slab: a voxel or more high


@pytest.mark.parametrize("plane", [9.92, 10.08])    # 10.08: the next voxel centre (10.05) is past a 3 sigma ray end
@pytest.mark.parametrize("sigma", [0.02, 0.05])
def test_signed_distance_covers_the_plane_when_three_sigma_is_narrower_than_a_voxel(mods, sigma, plane):
    """Range noise so small that 3 sigma < the 0.3 m voxel: the voxel just behind the surface has its centre
    farther than 3 sigma behind the measured range, so a null region of 3 sigma alone gives it no vote and the
    column has no zero crossing. The vote region reaches at least one voxel behind the surface (the grid's own
    spacing, not a tuned value), so every observed column keeps its surface."""
    G, cam = mods["grid"], mods["cam"]
    g = G.SignedDistanceGrid((-6, -6, -1), (6, 6, 13), 0.3)
    rng = np.random.RandomState(7)
    for k in range(30):
        T, m = _down_camera(rng, (rng.uniform(-1, 1), rng.uniform(-1, 1), 0.0), plane, sigma)
        _add_camera_frame(cam, g, T, m)
    centre = (slice(12, 28), slice(12, 28))
    assert np.isfinite(g.top_surface()[centre]).mean() > 0.99


def test_sonar_free_votes_spare_a_voxel_whose_centre_is_inside(mods):
    """Arc samples in front of the first return fall into the water part of the voxels the floor
    passes through, so a sample-based free update carves voxels whose centre is under the floor
    (the trimmed round tops of route B). Votes read at the centre never do."""
    G, sonar = mods["grid"], mods["sonar"]
    geom = sonar.FlsGeometry(60.0, 20.0, 64, 200, 0.5, 20.0, 30.0)
    floor, res = 6.05, 0.5                                    # floor voxel [6.0, 6.5), centre 6.25 under it
    rng = np.random.RandomState(5)
    img = _render_floor(sonar, geom, rng, floor, np.eye(4))
    echo = sonar.EchoModel.fit(np.bincount(img.ravel(), minlength=256))
    g = G.SignedDistanceGrid((-2, -12, -2), (30, 12, 9), res)
    flat, value, weight = sonar.free_space_votes(img, np.eye(4), echo, geom, 0.03, res, g)
    z = g.flat_centers(flat)[:, 2]
    assert np.all(value == 1.0) and len(z) > 100
    assert not np.any(z > floor)                              # no free vote on a centre under the floor
    assert np.sum((z == 5.75) & (weight > 0.5)) > 20          # the water layer right above is voted free
    # the arcs of the same free pixels do reach into the floor voxels' water part
    p_reflect, unshadowed, _, _ = sonar._reflect_and_shadow(img, echo, geom, 0.03, res)
    rows, cols = np.nonzero(unshadowed * (1 - p_reflect) > 0.5)
    pts, _ = sonar._arc_samples(rows, cols, geom, geom.bearings, res, np.eye(4))
    in_floor_voxel = (np.floor(pts[:, 2] / res) * res == 6.0) & (pts[:, 2] < floor)
    assert in_floor_voxel.sum() > 0


def test_fused_signed_distance_keeps_the_camera_surface_and_drops_a_false_one(mods):
    """Sonar free space must not erase the camera's surface (2026-12-08 evening, 0aa3729: the camera
    surface counted once against sonar free evidence summed per frame), and must erase a surface
    the camera put in open water (close-range mismatch, seen by one frame only)."""
    G, cam, sonar = mods["grid"], mods["cam"], mods["sonar"]
    plane, res = 9.92, 0.3
    rng = np.random.RandomState(6)
    camera = G.SignedDistanceGrid((-6, -6, -1), (12, 6, 13), res)
    for k in range(20):
        _add_camera_frame(cam, camera, *_down_camera(rng, (rng.uniform(-1, 1), rng.uniform(-1, 1), 0.0), plane, 0.1))
    T, m = _down_camera(rng, (8.0, 0.0, 0.0), plane, 0.1)    # one frame alone over x = 8 ...
    patch = (np.abs(m['pixels'][:, 0] - 24) < 4) & (np.abs(m['pixels'][:, 1] - 20) < 4)
    m['ranges'][patch] = 7.0 / m['directions'][patch, 2]     # ... sees a false surface at z = 7
    _add_camera_frame(cam, camera, T, m)
    geom = sonar.FlsGeometry(60.0, 20.0, 64, 300, 0.5, 30.0, 30.0)
    poses = []
    for x0 in list(np.arange(-20.0, -11.0, 1.0)) + [-5.0, -4.0, -3.0]:
        P = np.eye(4)
        P[0, 3] = x0
        poses.append(P)
    images = [_render_floor(sonar, geom, rng, plane, P) for P in poses]
    echo = sonar.EchoModel.fit(sum(np.bincount(im.ravel(), minlength=256) for im in images))
    free = G.SignedDistanceGrid.like(camera)
    for P, im in zip(poses, images):
        free.add_votes(*sonar.free_space_votes(im, P, echo, geom, 0.03, res, free))
    fused = G.fuse_signed_distance(camera, free)
    false = lambda grid: grid.centers(grid.occupied())
    near_false = lambda p: np.sum((p[:, 2] < 9.0) & (np.abs(p[:, 0] - 8.0) < 1.5) & (np.abs(p[:, 1]) < 1.5))
    assert near_false(false(camera)) > 0                      # the camera alone keeps the false surface
    assert near_false(false(fused)) == 0                      # the sonar's free space removes it
    centre = (slice(12, 28), slice(12, 28))                   # x, y in [-2.4, 2.4]: camera and sonar both see it
    assert free.observed()[centre].any()
    top_cam, top_fused = camera.top_surface()[centre], fused.top_surface()[centre]
    assert np.isfinite(top_cam).mean() > 0.95
    assert np.array_equal(np.isfinite(top_fused), np.isfinite(top_cam))
    assert np.allclose(top_fused[np.isfinite(top_fused)], 10.05)


def test_fls_mounting_read_from_the_scene_origin(load_module):
    sonar = load_module(SONAR, "sonar_under_test")
    st = load_module(STEREO, "stereo_under_test")
    # bluerov2.scn: a camera-type sensor looks along +Z; roll 60 deg from nadir, yaw 90 deg -> 30 deg below level
    T30 = st.transform((0.1, 0.0, 0.2), (np.radians(60.0), 0.0, np.pi / 2))
    g = sonar.FlsGeometry.from_mounting(130.0, 20.0, 512, 500, 0.5, 40.0, T30)
    assert g.depression_deg == pytest.approx(30.0, abs=1e-9)
    tilted = sonar.FlsGeometry(130.0, 20.0, 512, 500, 0.5, 40.0, 30.0, (0.1, 0.0, 0.2))
    np.testing.assert_allclose(g.T_base_sonar, tilted.T_base_sonar, atol=1e-12)
    # the v2.7 robot file's roll 80 deg puts the boresight only 10 deg below level
    T10 = st.transform((0.0, 0.0, 0.0), (np.radians(80.0), 0.0, np.pi / 2))
    g10 = sonar.FlsGeometry.from_mounting(130.0, 20.0, 512, 500, 0.5, 40.0, T10)
    assert g10.depression_deg == pytest.approx(10.0, abs=1e-9)


# ----------------------------------------------------------------------------- stereo

def test_lr_noise_fit_recovers_sigma_and_mismatch(load_module):
    pytest.importorskip("cv2")
    st = load_module(STEREO, "stereo_under_test")
    rng = np.random.RandomState(0)
    good = rng.normal(scale=np.sqrt(2) * 0.4, size=90000)
    bad = rng.uniform(-48, 48, size=10000)
    sigma_d, eps = st.fit_lr_noise(np.concatenate([good, bad]), 48)
    assert sigma_d == pytest.approx(0.4, rel=0.05)
    assert eps == pytest.approx(0.1, abs=0.01)


def test_stereo_depth_of_a_fronto_parallel_plane(load_module):
    cv2 = pytest.importorskip("cv2")
    st = load_module(STEREO, "stereo_under_test")
    K = np.array([[417.0, 0, 320], [0, 417.0, 240], [0, 0, 1]])
    T_l = st.transform((0.30, -0.06, 0.0), (1.0472, 0.0, 1.571))
    T_r = st.transform((0.30, 0.06, 0.0), (1.0472, 0.0, 1.571))
    depth = st.StereoDepth(K, (640, 480), T_l, T_r, min_range=2.0)
    assert depth.baseline == pytest.approx(0.12)
    rel = depth.relative_pose()
    assert rel[:3, 3] == pytest.approx([-0.12, 0.0, 0.0], abs=1e-3)   # right camera at +x of the left one
    rng = np.random.RandomState(0)
    texture = cv2.GaussianBlur(rng.uniform(0, 255, size=(480, 800)).astype(np.float32), (0, 0), 1.5)
    d = 10                                       # disparity of a plane at Z = f B / d = 5.0 m
    left = np.clip(texture[:, 40:680] + rng.normal(0, 1, (480, 640)), 0, 255).astype(np.uint8)
    right = np.clip(texture[:, 40 + d:680 + d] + rng.normal(0, 1, (480, 640)), 0, 255).astype(np.uint8)
    depth.calibrate([(left, right, None)])
    m = depth.measure(left, right)
    centre = (np.abs(m["pixels"][:, 0] - 320) < 100) & (np.abs(m["pixels"][:, 1] - 240) < 100)
    z = m["ranges"][centre] * m["directions"][centre, 2]
    assert np.median(z) == pytest.approx(417.0 * 0.12 / d, rel=0.03)
    assert np.median(m["eps"][centre]) < 0.5


def test_stereo_matcher_smoothness_penalty_is_off(load_module):
    pytest.importorskip("cv2")
    st = load_module(STEREO, "stereo_under_test")
    K = np.array([[417.0, 0, 320], [0, 417.0, 240], [0, 0, 1]])
    T_l = st.transform((0.30, -0.06, 0.0), (1.0472, 0.0, 1.571))
    T_r = st.transform((0.30, 0.06, 0.0), (1.0472, 0.0, 1.571))
    depth = st.StereoDepth(K, (640, 480), T_l, T_r, min_range=2.0)
    assert (depth.matcher.getP1(), depth.matcher.getP2()) == (1, 2)


def test_temporal_calibration_sees_motion_errors(load_module):
    cv2 = pytest.importorskip("cv2")
    st = load_module(STEREO, "stereo_temporal_under_test")
    K = np.array([[417.0, 0, 320], [0, 417.0, 240], [0, 0, 1]])
    T_l = st.transform((0.30, -0.06, 0.0), (1.0472, 0.0, 1.571))
    T_r = st.transform((0.30, 0.06, 0.0), (1.0472, 0.0, 1.571))
    depth = st.StereoDepth(K, (640, 480), T_l, T_r, min_range=2.0)
    rng = np.random.RandomState(0)
    texture = cv2.GaussianBlur(rng.uniform(0, 255, size=(480, 800)).astype(np.float32), (0, 0), 1.5)
    left = np.clip(texture[:, 40:680], 0, 255).astype(np.uint8)
    right = np.clip(texture[:, 50:690], 0, 255).astype(np.uint8)       # plane at Z = f B / 10
    depth.calibrate([(left, right, None)])
    pair = (left, right, None)
    still, _ = depth.calibrate_temporal([(pair, pair, np.eye(4))])
    moved = np.eye(4)
    moved[2, 3] = 0.5            # claim B is 0.5 m closer although the images say otherwise
    wrong, _ = depth.calibrate_temporal([(pair, pair, moved)])
    assert still < 0.2
    assert wrong > 2 * still


# ----------------------------------------------------------------------------- map reference

def test_box_on_flat_seabed_volume_and_split(mods):
    ref = mods["ref"]
    res = 0.25
    top = np.full((40, 40), 10.0)                # NED: seabed at z = 10
    top[10:18, 20:28] = 9.0                      # a 2 m x 2 m box, 1 m tall
    seabed = ref.seabed_from_top(top, 7.5, res)
    box = np.zeros((40, 40), bool)
    box[10:18, 20:28] = True
    assert np.max(np.abs(seabed[~box] - 10.0)) < 1e-9
    # under the box the ball rises at most its sagitta over the 1 m to the nearest seabed cell
    sagitta = 7.5 - np.sqrt(7.5 ** 2 - 1.0 ** 2)
    assert 0.0 < np.max(10.0 - seabed[box]) <= sagitta + 1e-9
    labels, count, _ = ref.structures(top, seabed, 0.5)
    assert count == 1
    truth = ref.true_volumes(top, seabed, labels, count, res)
    assert 4.0 - 4.0 * sagitta <= truth[0] < 4.0
    est = ref.height_volumes(top, seabed, labels, count, res)
    acc, mean = ref.volume_accuracy(est, truth)
    assert mean == pytest.approx(1.0)
    # PLAN's literal M1: occupied voxels above the seabed; a shell-only map undercounts
    occ = np.zeros((40, 40, 50), bool)           # z voxels of 0.25 m from z = 0
    occ[10:18, 20:28, 36] = True                 # only the top face, z in [9.0, 9.25)
    vox = ref.voxel_volumes(occ, np.array([0, 0, 0]), res, labels, count, seabed)
    assert vox[0] == pytest.approx(64 * res ** 3)


def _rot(yaw, roll=0.0):
    cy, sy, cr, sr = np.cos(yaw), np.sin(yaw), np.cos(roll), np.sin(roll)
    return np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1.0]]) @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])


def test_perfect_map_on_undulating_seabed_scores_the_column_fill_ceiling(mods):
    """Regression guard of the M1b scorer: a perfect voxel map (true tops snapped to voxel
    centres) on a seabed that undulates like the evaluation world (0.9 m over ~30 m) must score
    close to what the exact seabed gives — the 2.5D column-fill ceiling. The flat-disk opening
    used before 2026-12-08 sank under such a seabed and fails this by a wide margin
    (evaluation world: perfect map 0.64 vs ceiling 0.88; ball 0.82)."""
    ref = mods["ref"]
    res, radius = 0.3, 7.5
    sea = lambda x, y: 10.0 + 0.45 * np.sin(2 * np.pi * x / 30.0) * np.cos(2 * np.pi * y / 26.0)
    g = np.arange(-12.0, 12.0 + 1e-9, 0.2)
    X, Y = np.meshgrid(g, g, indexing='ij')
    V = np.c_[X.ravel(), Y.ravel(), sea(X, Y).ravel()]
    idx = np.arange(len(g) ** 2).reshape(len(g), len(g))
    a, b, c, d = idx[:-1, :-1].ravel(), idx[1:, :-1].ravel(), idx[1:, 1:].ravel(), idx[:-1, 1:].ravel()
    terrain = V[np.r_[np.c_[a, b, c], np.c_[a, c, d]]]
    objects, truths = [], []
    for (v, f), R, xy, half_height, volume in (
            (ref.box_mesh((2.0, 1.0, 1.0)), _rot(0.35), (-6.0, -6.0), 0.5, 2.0),
            (ref.box_mesh((1.2, 1.2, 0.6)), _rot(0.0), (-3.75, 0.0), 0.3, 0.864),
            (ref.sphere_mesh(0.6), _rot(0.0), (3.75, 6.5), 0.6, 4 / 3 * np.pi * 0.6 ** 3),
            (ref.cylinder_mesh(0.3, 3.0), _rot(0.6, np.pi / 2), (0.0, -4.0), 0.3, np.pi * 0.09 * 3.0),
            (ref.cylinder_mesh(0.5, 1.5), _rot(0.0), (6.0, -3.0), 0.75, np.pi * 0.25 * 1.5)):
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = (xy[0], xy[1], sea(*xy) - half_height)          # resting on the seabed
        objects.append(ref.place_mesh(v, f, 1.0, T))
        truths.append(volume)
    key_min, shape = np.array([-40, -40]), (80, 80)
    top = ref.column_top(ref.sample_surface(np.concatenate([terrain] + objects), 100.0), key_min, shape, res)
    top = (np.floor(top / res) + 0.5) * res                          # a perfect voxel map
    exact_bed = ref.column_top(ref.sample_surface(terrain, 100.0), key_min, shape, res)
    labels = ref.footprint_labels(objects, key_min, shape, res)

    def m1b(seabed):
        return ref.volume_accuracy(ref.height_volumes(top, seabed, labels, len(objects), res), truths)

    ceiling_acc, ceiling = m1b(exact_bed)
    _, ball = m1b(ref.seabed_from_top(top, radius, res))
    r = int(np.ceil(radius / res))
    yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
    disk = xx * xx + yy * yy <= (radius / res) ** 2
    eroded = ndimage.minimum_filter(np.where(np.isnan(top), np.inf, -top), footprint=disk, mode='constant',
                                    cval=np.inf)
    eroded = np.where(np.isinf(eroded), -np.inf, eroded)
    flat_bed = -ndimage.maximum_filter(eroded, footprint=disk, mode='constant', cval=-np.inf)
    _, flat = m1b(flat_bed)
    assert 0.80 < ceiling < 0.90                  # the 2.5D ceiling of this scene (0.85)
    assert ball >= ceiling - 0.07                 # the scorer's own seabed costs little (0.81)
    assert flat <= ceiling - 0.15                 # the bug this guards against (0.63)
    # 2.5D caveat: the sphere and the lying pipe are overstated even with the exact seabed
    est = ref.height_volumes(top, exact_bed, labels, len(objects), res)
    assert est[2] > 1.05 * truths[2] and est[3] > 1.05 * truths[3]


def test_m1b_terms_split_coverage_height_and_seabed(mods):
    ref = mods["ref"]
    res = 0.25
    gt_top = np.full((40, 40), 10.0)
    gt_top[10:18, 20:28] = 9.0                                  # 2 m x 2 m x 1 m box: 4 m^3
    gt_bed = np.full((40, 40), 10.0)
    labels = np.zeros((40, 40), int)
    labels[10:18, 20:28] = 1
    map_top = gt_top.copy()
    map_top[10:14, 20:28] = np.nan                              # half the footprint never seen
    map_top[14:18, 20:28] = 8.5                                 # the seen half 0.5 m too high
    map_bed = np.full((40, 40), 10.2)                           # the map's seabed 0.2 m too deep
    t = ref.height_volume_terms(map_top, map_bed, gt_top, gt_bed, labels, 1, res)
    assert t['truth_hf'][0] == pytest.approx(4.0)
    assert t['coverage_loss'][0] == pytest.approx(2.0)
    assert t['height_error'][0] == pytest.approx(0.5 * 2.0)
    assert t['seabed_error'][0] == pytest.approx(0.2 * 2.0)
    assert t['observed_fraction'][0] == pytest.approx(0.5)
    est = ref.height_volumes(map_top, map_bed, labels, 1, res)[0]
    assert est == pytest.approx(t['estimate'][0])
    assert est - t['truth_hf'][0] == pytest.approx(t['seabed_error'][0] + t['height_error'][0] - t['coverage_loss'][0])


def _box_triangles(lo, hi):
    (x0, y0, z0), (x1, y1, z1) = lo, hi
    v = np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)], dtype=float)
    quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    return v[np.array([t for a, b, c, d in quads for t in ((a, b, c), (a, c, d))])]


def test_known_object_footprints_label_their_columns(mods):
    ref = mods["ref"]
    res = 0.25
    a = _box_triangles((0.05, 0.05, 9.0), (0.95, 0.95, 10.0))     # 1 m x 1 m -> 4 x 4 cells
    b = _box_triangles((2.05, 1.05, 9.5), (2.45, 1.95, 10.0))     # 0.5 m x 1 m -> 2 x 4 cells
    c = _box_triangles((2.6, 3.1, 9.0), (3.1, 3.35, 10.0))      # covers parts of 3 x 2 cells, 2 centres
    labels = ref.footprint_labels([a, b, c], np.array([0, 0]), (20, 20), res)
    assert (labels == 1).sum() == 16 and (labels == 2).sum() == 8
    assert labels[0, 0] == 1 and labels[8, 4] == 2 and labels[5, 5] == 0
    assert (labels == 3).sum() == 2 and labels[10, 12] == 3 and labels[11, 12] == 3 and labels[12, 12] == 0


def test_primitive_meshes_enclose_their_volume(mods):
    ref = mods["ref"]
    v, f = ref.box_mesh((2.0, 1.0, 0.5))
    assert ref.closed_volume(v, f) == (pytest.approx(1.0), True)
    v, f = ref.cylinder_mesh(0.5, 1.5)
    vol, closed = ref.closed_volume(v, f)
    assert closed and vol == pytest.approx(np.pi * 0.25 * 1.5, rel=2e-3)     # 64-gon: 0.16 % short
    v, f = ref.sphere_mesh(0.6)
    vol, closed = ref.closed_volume(v, f)
    assert closed and vol == pytest.approx(4 / 3 * np.pi * 0.6 ** 3, rel=1e-2)
    # an open surface is flagged, not trusted
    assert ref.closed_volume(v, f[:-5])[1] is False


def test_mask_scores(mods):
    ref = mods["ref"]
    a = np.zeros((4, 4), bool)
    a[:2] = True
    b = np.zeros((4, 4), bool)
    b[1:3] = True
    s = ref.mask_scores(a, b)
    assert s["precision"] == pytest.approx(0.5) and s["recall"] == pytest.approx(0.5)
    assert s["iou"] == pytest.approx(1 / 3) and s["area_accuracy"] == pytest.approx(1.0)


def test_seabed_obstacle_mask_scores_a_perfect_map_one_where_the_ball_fold_overflows(mods):
    """2D_structure_seabed (tracks/map-m1.md 15.27): a perfect map — the column tops of the same terrain and object
    samples the truth is made of — scores F1 = area accuracy = 1 against the cells the objects touch, on a seabed whose
    relief is short enough that the rolling-ball fold of 2D_structure counts it as structure (as on the evaluation
    world, where a perfect map overflows that mask 2.67x)."""
    ref = mods["ref"]
    res = 0.3
    sea = lambda x, y: 10.0 + 0.45 * np.sin(2 * np.pi * x / 6.0) * np.cos(2 * np.pi * y / 5.0)
    g = np.arange(-12.0, 12.0 + 1e-9, 0.2)
    X, Y = np.meshgrid(g, g, indexing='ij')
    V = np.c_[X.ravel(), Y.ravel(), sea(X, Y).ravel()]
    idx = np.arange(len(g) ** 2).reshape(len(g), len(g))
    a, b, c, d = idx[:-1, :-1].ravel(), idx[1:, :-1].ravel(), idx[1:, 1:].ravel(), idx[:-1, 1:].ravel()
    terrain = V[np.r_[np.c_[a, b, c], np.c_[a, c, d]]]
    objects = []
    for dims, xy in (((2.0, 1.0, 1.0), (-6.0, -6.0)), ((1.2, 1.2, 1.5), (-1.0, 2.0)), ((0.5, 0.5, 2.0), (5.0, 4.0))):
        v, f = ref.box_mesh(dims)
        T = np.eye(4)
        T[:3, :3] = _rot(0.35)
        T[:3, 3] = (xy[0], xy[1], sea(*xy) - dims[2] / 2)          # resting on the seabed at its centre
        objects.append(ref.place_mesh(v, f, 1.0, T))
    key_min, shape = np.array([-40, -40]), (80, 80)
    terrain_samples = ref.sample_surface(terrain, 100.0)
    gt_seabed = ref.column_top(terrain_samples, key_min, shape, res)
    object_top = ref.object_column_top(objects, key_min, shape, res, 100.0)
    perfect = ref.column_top(np.concatenate([terrain_samples, ref.sample_surface(np.concatenate(objects), 100.0)]),
                             key_min, shape, res)
    centres = (np.arange(80) - 40 + 0.5) * res
    region = (np.abs(centres)[:, None] <= 10.0) & (np.abs(centres)[None, :] <= 10.0)
    new = ref.seabed_structure_scores(perfect, gt_seabed, object_top, res, region)
    assert new["dh0"] == pytest.approx(res)                       # sigma_n of a perfect map is far below a voxel
    assert new["cells_below_dh0"] == 0
    assert new["f1"] == pytest.approx(1.0) and new["area_accuracy"] == pytest.approx(1.0)
    labels = ref.footprint_labels(objects, key_min, shape, res)
    stand = np.nan_to_num(ref.seabed_from_top(perfect, 7.5, res) - perfect, nan=0.0)
    old = ref.mask_scores((stand > 0.6) & region, labels > 0)
    assert old["f1"] < new["f1"] and old["area_accuracy"] < new["area_accuracy"]   # relief and partial cells


def _signed_distance_map(grid_mod, top, lower, upper, res, linear):
    """A perfect signed-distance map of a NED top field: W = 1, F = clip(distance / res) or its sign (outside at or
    above the surface)."""
    g = grid_mod.SignedDistanceGrid(lower, upper, res)
    zc = (np.arange(g.shape[2]) + g.key_min[2] + 0.5) * res
    fin = np.isfinite(top)
    g.weight[fin] = 1.0
    zs = np.where(fin, top, 0.0)[:, :, None]
    F = np.clip((zs - zc) / res, -1.0, 1.0) if linear else np.where(zc <= zs, 1.0, -1.0)
    g.weighted[...] = F * g.weight
    return g


def test_m1b_prime_scores_a_perfect_map_one_and_falls_with_every_top_error(mods):
    """M1b' (tracks/map-m1.md 15.33): on the true seabed, read at the zero crossing, a perfect signed-distance map
    scores 1 on every object, and moving its tops by +delta, -delta or a random +-delta per column lowers every object
    strictly with delta. The old M1b sums the columns before comparing, so random column errors cancel in it (and on the
    evaluation world a lower top offsets the 2.5D overfill of shapes with water under them, 15.30)."""
    ref, grid = mods["ref"], mods["grid"]
    res = 0.3
    lower, upper = (-12.0, -12.0, 7.5), (12.0, 12.0, 11.1)
    sea = lambda x, y: 10.0 + 0.45 * np.sin(2 * np.pi * x / 30.0) * np.cos(2 * np.pi * y / 26.0)
    g = np.arange(-12.0, 12.0 + 1e-9, 0.2)
    X, Y = np.meshgrid(g, g, indexing='ij')
    V = np.c_[X.ravel(), Y.ravel(), sea(X, Y).ravel()]
    idx = np.arange(len(g) ** 2).reshape(len(g), len(g))
    a, b, c, d = idx[:-1, :-1].ravel(), idx[1:, :-1].ravel(), idx[1:, 1:].ravel(), idx[:-1, 1:].ravel()
    terrain = V[np.r_[np.c_[a, b, c], np.c_[a, c, d]]]
    objects, listed = [], []
    for (v, f), R, xy, half_height, volume in (
            (ref.box_mesh((2.0, 1.0, 1.0)), _rot(0.35), (-6.0, -6.0), 0.5, 2.0),
            (ref.sphere_mesh(0.6), _rot(0.0), (3.75, 6.5), 0.6, 4 / 3 * np.pi * 0.6 ** 3),
            (ref.cylinder_mesh(0.3, 3.0), _rot(0.6, np.pi / 2), (0.0, -4.0), 0.3, np.pi * 0.09 * 3.0)):
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = (xy[0], xy[1], sea(*xy) - half_height)
        objects.append(ref.place_mesh(v, f, 1.0, T))
        listed.append(volume)
    tris = np.concatenate([terrain] + objects)
    probe = grid.SignedDistanceGrid(lower, upper, res)
    key_min, shape = probe.key_min, probe.shape
    gt_top = ref.column_top(ref.sample_surface(tris, 100.0), key_min[:2], shape[:2], res)
    gt_seabed = ref.column_top(ref.sample_surface(terrain, 100.0), key_min[:2], shape[:2], res)
    labels = ref.footprint_labels(objects, key_min[:2], shape[:2], res)
    fp = labels > 0
    true_top = ref.column_centre_top(tris, fp, key_min[:2], res)
    assert np.isfinite(true_top[fp]).all()
    field = np.where(fp, true_top, gt_top)

    def new(shift):
        top = ref.zero_crossing_top(_signed_distance_map(grid, np.where(fp, field + shift, field), lower, upper, res,
                                                         True))
        return ref.height_field_scores(top, true_top, gt_seabed, labels, 3, res, listed)

    def old(shift):
        occ = _signed_distance_map(grid, np.where(fp, field + shift, field), lower, upper, res, False).occupied()
        top = np.where(occ.any(axis=2), (np.argmax(occ, axis=2) + key_min[2] + 0.5) * res, np.nan)
        return ref.volume_accuracy(ref.height_volumes(top, ref.seabed_from_top(top, 7.5, res), labels, 3, res),
                                   listed)[0]

    perfect = new(0.0)
    assert perfect["objects"] == pytest.approx([1.0, 1.0, 1.0], abs=1e-9)
    signs = np.where(np.random.default_rng(0).random(shape[:2]) < 0.5, -1.0, 1.0)
    for shift in (lambda e: -e, lambda e: e, lambda e: e * signs):          # NED: up, down, +- per column
        runs = [new(shift(e))["objects"] for e in (0.0, 0.1, 0.2, 0.3)]
        assert np.all(np.diff(np.array(runs), axis=0) < 0)
    # the old M1b lets column errors cancel: a whole voxel up or down at random moves it far less than M1b' falls
    assert np.all(np.abs(old(0.3 * signs) - old(0.0)) < 1.0 - np.array(new(0.3 * signs)["objects"]))


def test_m1b_prime_leaves_an_object_without_true_volume_unscored(mods):
    """An object with no footprint column (or a listed volume of 0) has nothing to score: NaN, not a crash and not a
    filled 0 or 1, and the other objects and the mean are what they are without it."""
    ref = mods["ref"]
    res = 0.25
    seabed = np.full((4, 4), 10.0)
    true_top = np.full((4, 4), 10.0)
    true_top[1:3, 1:3] = 9.0
    map_top = true_top.copy()
    map_top[1, 1] = 9.2
    labels = np.zeros((4, 4), int)
    labels[1:3, 1:3] = 1
    one = ref.height_field_scores(map_top, true_top, seabed, labels, 1, res, [1.0])
    two = ref.height_field_scores(map_top, true_top, seabed, labels, 2, res, [1.0, 1.0])     # object 2: no column
    assert np.isnan(two["objects"][1]) and np.isnan(two["bias"][1])
    assert two["objects"][0] == one["objects"][0] == pytest.approx(0.95)
    assert two["M1b_prime"] == one["M1b_prime"]
    assert np.isnan(ref.height_field_scores(map_top, true_top, seabed, labels, 1, res, [0.0])["hollow"][0])


def test_false_obstacles_count_zero_on_a_perfect_map_and_one_per_floating_voxel(mods):
    """false_obstacles (tracks/map-m1.md 15.33): map tops more than dh0 above the true scene top. A perfect map has
    none; one floating 'inside' voxel between observed outside voxels (15.32: a false stereo match at the vehicle's
    depth) adds exactly one, in the region only when it lies in the region."""
    ref, grid = mods["ref"], mods["grid"]
    res = 0.3
    lower, upper = (-6.0, -6.0, 0.0), (6.0, 6.0, 11.1)
    probe = grid.SignedDistanceGrid(lower, upper, res)
    key_min, shape = probe.key_min, probe.shape
    xs, ys = probe.column_centers()
    gt_top = 10.0 + 0.2 * np.sin(xs[:, None] / 2.0) * np.cos(ys[None, :] / 3.0)
    gt_top[15:22, 18:25] -= 1.2                                              # a box standing 1.2 m
    region = (np.abs(xs)[:, None] <= 3.0) & (np.abs(ys)[None, :] <= 3.0)

    def scores(floater=None):
        g = _signed_distance_map(grid, gt_top, lower, upper, res, False)
        if floater is not None:
            i, j = floater
            k = int(np.floor((gt_top[i, j] - 5.0) / res)) - key_min[2]
            g.weighted[i, j, k] = -1.0
        occ = g.occupied()
        top = np.where(occ.any(axis=2), (np.argmax(occ, axis=2) + key_min[2] + 0.5) * res, np.nan)
        s = ref.false_obstacle_scores(top, gt_top, res, region)
        return s["region"]["count"], s["grid"]["count"]

    assert scores() == (0, 0)
    assert scores((20, 20)) == (1, 1)                                       # inside the region
    assert scores((2, 2)) == (0, 1)                                         # outside it


# ----------------------------------------------------------------------------- default representation


def _load_map_script(monkeypatch):
    """scripts/camera_sonar_map.py loaded without ROS: the package modules it imports (core, and eval for
    `evaluate`) are path-loaded in its place."""
    import importlib.util
    import sys
    import types
    from pathlib import Path
    root = Path(__file__).parents[2]
    pkg = types.ModuleType("stonefish_slam")
    pkg.__path__ = []
    monkeypatch.setitem(sys.modules, "stonefish_slam", pkg)
    for sub, names in (("core", ("evidence_grid", "camera_ism", "sonar_ism", "stereo_depth")),
                       ("eval", ("map_reference", "mapping"))):
        parent = types.ModuleType(f"stonefish_slam.{sub}")
        parent.__path__ = []
        monkeypatch.setitem(sys.modules, f"stonefish_slam.{sub}", parent)
        for name in names:
            full = f"stonefish_slam.{sub}.{name}"
            spec = importlib.util.spec_from_file_location(full, root / "stonefish_slam" / sub / f"{name}.py")
            mod = importlib.util.module_from_spec(spec)
            monkeypatch.setitem(sys.modules, full, mod)
            spec.loader.exec_module(mod)
            setattr(parent, name, mod)
    spec = importlib.util.spec_from_file_location("camera_sonar_map_under_test", root / "scripts" / "camera_sonar_map.py")
    tool = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(tool)
    return tool


@pytest.fixture
def map_tool(monkeypatch, tmp_path):
    """The map script without ROS, `build` replaced by a recorder, so `main()` runs for real up to the channel
    choice."""
    tool = _load_map_script(monkeypatch)
    seen = []
    tool.build = lambda args: seen.append(args.channels)
    base = ["build", "--data", "d", "--scn", "s", "--slam-yaml", "y", "--method-yaml", "m", "--poses", "gt",
            "--out", str(tmp_path)]
    return lambda *extra: (tool.main(base + list(extra)), seen[-1])[1]


def test_map_tool_defaults_to_signed_distance_and_keeps_log_odds_selectable(map_tool):
    """`build` without --channels maps the signed-distance channels; log-odds is one flag away; --channels wins."""
    assert map_tool() == {"camera_sdf", "sonar_sdf", "deployed"}
    assert map_tool("--representation", "tsdf") == {"camera_sdf", "sonar_sdf", "deployed"}
    assert map_tool("--representation", "logodds") == {"camera", "sonar", "deployed", "sonar_seq", "fused_seq"}
    assert map_tool("--channels", "camera") == {"camera"}
    assert map_tool("--channels", "camera_sdf", "--representation", "logodds") == {"camera_sdf"}


def test_evaluate_on_one_mesh_keeps_the_old_metrics_without_the_known_object_ones(monkeypatch, tmp_path):
    """`evaluate --mesh` (no listed objects; structures split from the height field) scores the old metrics and
    false_obstacles, and skips M1b' (tracks/map-m1.md 15.33): its truth is cast per footprint column only for known
    objects, so a whole-structure footprint of a large mesh never reaches that ray cast."""
    import json
    tool = _load_map_script(monkeypatch)
    obj = tmp_path / "scene.obj"
    plane = [(-3, -3, 10), (3, -3, 10), (3, 3, 10), (-3, 3, 10)]
    box = [(x, y, z) for x in (-0.5, 0.5) for y in (-0.5, 0.5) for z in (9.0, 10.0)]
    quads = [(5, 7, 11, 9), (5, 6, 8, 7), (9, 11, 12, 10), (5, 9, 10, 6), (7, 8, 12, 11)]  # box top (z 9), sides
    obj.write_text("".join(f"v {x} {y} {z}\n" for x, y, z in plane + box) + "f 1 2 3\nf 1 3 4\n"
                   + "".join(f"f {a} {b} {c} {d}\n" for a, b, c, d in quads))
    lower, upper, res = (-3.0, -3.0, 8.0), (3.0, 3.0, 11.0), 0.25
    xs = (np.arange(24) - 12 + 0.5) * res
    top = np.where((np.abs(xs)[:, None] < 0.5) & (np.abs(xs)[None, :] < 0.5), 9.0, 10.0)
    folder = tmp_path / "maps" / "gt"
    folder.mkdir(parents=True)
    _signed_distance_map(tool, top, lower, upper, res, False).save(str(folder / "camera_sdf.npz"))
    tool.SignedDistanceGrid(lower, upper, res).save(str(folder / "sonar_sdf.npz"))
    tool.main(["evaluate", "--maps", str(tmp_path / "maps"), "--poses-list", "gt", "--mesh", str(obj),
               "--region", "-2.5", "-2.5", "2.5", "2.5", "--seabed-radius", "2.0", "--min-height", "0.5",
               "--out", str(tmp_path / "out")])
    m = json.loads((tmp_path / "out" / "metrics.json").read_text())
    entry = m["maps"]["gt/fused_sdf"]
    assert m["objects"]["count"] == 1
    assert {"M1b", "M1a", "T1_vol", "2D_structure", "false_obstacles"} <= set(entry)
    assert "M1b_prime" not in entry and "2D_structure_seabed" not in entry
    assert entry["false_obstacles"]["region"]["count"] == 0
