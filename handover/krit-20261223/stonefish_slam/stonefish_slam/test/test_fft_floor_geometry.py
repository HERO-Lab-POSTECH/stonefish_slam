# SPDX-FileCopyrightText: 2025 Seungmin Kim
#
# SPDX-License-Identifier: GPL-3.0-or-later

"""The FFT seed puts both sonar images on the flat seafloor with the tilted-sonar geometry.

A down-tilted forward-looking sonar measures the bearing in its own tilted frame: the beams fan
about the sonar's up axis (Stonefish `OpenGLFLS` turns its views about the camera y axis). A yaw
of the vehicle about the vertical then moves a point's bearing by
(cos tau + sin tau tan e cos beta) times the yaw (e = elevation) — at tilt 30 deg the polar
column shift reads about 0.90 of the yaw, and the old constant 1/cos(tau) conversion
(`rotation_tilt_compensation`) left the elevation part and overshot (krit
tracks/sonar-tilt-geometry.md 2.2, 6.2). On the floor-polar grid (horizontal range, horizontal
azimuth) a yaw is one uniform column shift, which `FFTLocalizer.estimate_rotation` now reads.

The images here come from an independent renderer: rays of the tilted sonar (bearing in the
sensor frame, elevation inside the vertical aperture) intersected with a textured floor by
bisection, with rotation matrices for the mount — none of the closed forms under test.
Checks:
  1. `beam_bearing` is the bearing of that ray model, and `floor_azimuth` /
     `feature_extraction._beam_azimuths` invert it (one sonar model for the FFT and the points).
  2. A pure yaw over the synthetic floor gives a rotation slope 1 +- 0.01 with the floor geometry
     (and visibly less without it, so the check separates the two paths).
  3. `polar_to_cartesian` puts a floor spot where it is; `polar_warp` undoes a yaw.
"""
import sys
import types

import numpy as np
import pytest

# Imported before any fixture takes its sys.modules snapshot: the fixtures drop every module
# loaded during a test, and numpy / scipy extension modules cannot be loaded twice per process.
cv2 = pytest.importorskip("cv2")
import numpy.fft  # noqa: E402,F401
import scipy.fft  # noqa: E402,F401
import scipy.interpolate  # noqa: E402,F401
import scipy.ndimage  # noqa: E402,F401

REL = "stonefish_slam/core/localization_fft.py"
REL_FE = "stonefish_slam/core/feature_extraction.py"
TAU = np.radians(30.0)
H = 5.0
ROWS, COLS = 500, 512
RMAX = 40.0
FOV = np.radians(130.0)
VFOV = np.radians(20.0)


def _oculus(projection="altitude", altitude=H):
    return types.SimpleNamespace(
        range_max=RMAX, range_resolution=RMAX / ROWS, num_ranges=ROWS,
        horizontal_fov=FOV, vertical_fov=VFOV, num_beams=COLS, angular_resolution=FOV / COLS,
        tilt_angle_rad=TAU, tilt_angle_deg=30.0, projection=projection, altitude_m=altitude)


@pytest.fixture
def fft_module(load_module):
    preexisting = set(sys.modules)
    for name in ("stonefish_slam", "stonefish_slam.utils", "stonefish_slam.utils.sonar"):
        if name not in sys.modules:
            sys.modules[name] = types.ModuleType(name)
    sys.modules["stonefish_slam.utils.sonar"].OculusProperty = object
    try:
        yield load_module(REL, "localization_fft_floor")
    finally:
        for name in set(sys.modules) - preexisting:
            del sys.modules[name]


def _localizer(module, floor=True, candidates=1, **oc):
    return module.FFTLocalizer(oculus=_oculus(**oc), rotation_candidates=candidates, floor_geometry=floor)


# ─────────────────── independent ray model of the tilted FLS (FRD body: x fwd, y stbd, z down) ───────────────────

_B = np.array([np.cos(TAU), 0.0, np.sin(TAU)])     # boresight, tilted down
_L = np.array([0.0, 1.0, 0.0])                     # across the fan, starboard
_U = np.array([np.sin(TAU), 0.0, -np.cos(TAU)])    # the sensor's up axis (the fan turns about it)


def _ray(r, beta, e):
    """Point at slant range r on the ray of bearing beta, elevation e (sensor frame) — body FRD."""
    d = (np.cos(e) * np.cos(beta))[..., None] * _B + (np.cos(e) * np.sin(beta))[..., None] * _L \
        + np.sin(e)[..., None] * _U
    return r[..., None] * d


def _floor_hit(r, beta, h=H):
    """Elevation (rad) at which the ray of slant range r, bearing beta meets the floor z = h, by bisection
    over |e| <= 30 deg (depth falls with e there); NaN where no root or outside the vertical aperture."""
    r = np.broadcast_to(r, np.broadcast(r, beta).shape).astype(float)
    beta = np.broadcast_to(beta, r.shape).astype(float)
    lo = np.full(r.shape, -np.radians(30.0))
    hi = np.full(r.shape, np.radians(30.0))
    depth = lambda e: _ray(r, beta, e)[..., 2] - h  # noqa: E731
    ok = (depth(lo) >= 0) & (depth(hi) <= 0)
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        above = depth(mid) > 0
        lo = np.where(above, mid, lo)
        hi = np.where(above, hi, mid)
    e = 0.5 * (lo + hi)
    return np.where(ok & (np.abs(e) <= VFOV / 2), e, np.nan)


def _texture(seed=0, res=0.05, half=45.0):
    from scipy.ndimage import gaussian_filter
    rng = np.random.default_rng(seed)
    n = int(2 * half / res)
    t = gaussian_filter(rng.random((n, n)), 3.0)
    t = (t - t.min()) / (t.max() - t.min())
    return t, res, half


def _smoothstep(a, b, x):
    t = np.clip((x - a) / (b - a), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def _render(yaw, tex, seed=1):
    """Polar image (row 0 far, polar_to_cartesian's range step) of the floor seen after a yaw `yaw` (rad)
    about the sonar from the reference pose: a world point p is at R(yaw)^T p in the new body frame.

    Intensity = floor texture x the vertical-lobe weighting of the Stonefish sonar output shader
    (`sonarOutput.comp`: smoothstep(0, 0.2, f) (1 - smoothstep(0.8, 1, f)), f = position across the
    vertical aperture) + additive noise. The lobe matters: with a hard-edged band the band itself — fixed
    to the sensor — wins the correlation at zero shift on both grids, which the real images do not show."""
    from scipy.ndimage import map_coordinates
    t, res, half = tex
    r = (RMAX - np.arange(ROWS) * (RMAX / ROWS))[:, None]
    beta = np.linspace(-FOV / 2, FOV / 2, COLS)[None, :]
    e = _floor_hit(r, beta)
    p = _ray(np.broadcast_to(r, e.shape), np.broadcast_to(beta, e.shape), np.nan_to_num(e))
    c, s = np.cos(yaw), np.sin(yaw)
    xw, yw = c * p[..., 0] - s * p[..., 1], s * p[..., 0] + c * p[..., 1]
    v = map_coordinates(t, [(xw + half) / res, (yw + half) / res], order=1, mode='constant')
    f = (np.nan_to_num(e) + VFOV / 2) / VFOV
    lobe = _smoothstep(0.0, 0.2, f) * (1.0 - _smoothstep(0.8, 1.0, f))
    img = np.where(np.isnan(e), 0.0, 200.0 * v * lobe)
    img = img + 5.0 * np.random.default_rng(seed).standard_normal(img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)


# ─────────────────── 1. one sonar model ───────────────────

def test_beam_bearing_is_the_ray_model(fft_module):
    f = _localizer(fft_module)
    r = np.linspace(7.5, 30.0, 40)[:, None]
    beta = np.radians(np.linspace(-64.0, 64.0, 33))[None, :]
    e = _floor_hit(r, beta)
    p = _ray(np.broadcast_to(r, e.shape), np.broadcast_to(beta, e.shape), np.nan_to_num(e))
    seen = ~np.isnan(e)
    assert seen.sum() > 300
    rho, phi = np.hypot(p[..., 0], p[..., 1]), np.arctan2(p[..., 1], p[..., 0])
    got = f.beam_bearing(rho, phi, H)
    np.testing.assert_allclose(got[seen], np.broadcast_to(beta, e.shape)[seen], atol=1e-9)
    np.testing.assert_allclose(f.floor_azimuth(got, rho, H)[seen], phi[seen], atol=1e-9)


def test_floor_azimuth_is_the_points_inverse(fft_module, load_module):
    """The FFT and the ICP points share one model: `_beam_azimuths` inverts `beam_bearing`."""
    preexisting = set(sys.modules)
    stubs = {"cv2": {}, "cv_bridge": {"CvBridge": object}, "sensor_msgs": {},
             "sensor_msgs.msg": {"CompressedImage": type("CompressedImage", (), {})},
             "stonefish_slam.core": {}, "stonefish_slam.core.cfar": {"CFAR": object}}
    for name, attrs in stubs.items():
        if name not in sys.modules:
            mod = types.ModuleType(name)
            for k, v in attrs.items():
                setattr(mod, k, v)
            sys.modules[name] = mod
    try:
        fe_mod = load_module(REL_FE, "feature_extraction_floor_geometry")
        fe = fe_mod.FeatureExtraction.__new__(fe_mod.FeatureExtraction)
        fe.projection, fe.sonar_tilt_rad = "altitude", TAU
        fe.node = types.SimpleNamespace(altitude_m=H)
        f = _localizer(fft_module)
        rho, phi = np.meshgrid(np.linspace(1.0, 39.0, 50), np.radians(np.linspace(-85.0, 85.0, 61)))
        beta = f.beam_bearing(rho, phi, H)
        np.testing.assert_allclose(fe._beam_azimuths(beta.ravel(), rho.ravel()), phi.ravel(), atol=1e-9)
    finally:
        for name in set(sys.modules) - preexisting:
            del sys.modules[name]


# ─────────────────── 2. a yaw over a flat floor ───────────────────

YAWS = np.radians([-12.0, -8.0, -4.0, 4.0, 8.0, 12.0])


@pytest.fixture(scope="module")
def yaw_images():
    tex = _texture()
    return _render(0.0, tex, seed=0), [_render(y, tex, seed=k + 1) for k, y in enumerate(YAWS)]


def _slope(m, t):
    return float(np.sum(m * t) / np.sum(t * t))


def test_rotation_slope_is_one_on_the_floor_grid(fft_module, yaw_images):
    img0, imgs = yaw_images
    floor, beam = _localizer(fft_module, True), _localizer(fft_module, False)
    got_floor = np.array([floor.estimate_rotation(img0.astype(float), im.astype(float))['rotation'] for im in imgs])
    got_beam = np.array([beam.estimate_rotation(img0.astype(float), im.astype(float))['rotation'] for im in imgs])
    true = np.degrees(YAWS)
    assert _slope(got_floor, true) == pytest.approx(1.0, abs=0.01), got_floor
    # the old path reads the beam-bearing shift — about cos(tau) plus the elevation part
    assert _slope(got_beam, true) < 0.95, got_beam


@pytest.mark.parametrize("candidates", [1, 9])
def test_estimate_transform_returns_the_yaw(fft_module, yaw_images, candidates):
    img0, imgs = yaw_images
    f = _localizer(fft_module, True, candidates=candidates)
    got = np.array([f.estimate_transform(img0, im)['rotation'] for im in imgs])
    assert _slope(got, np.degrees(YAWS)) == pytest.approx(1.0, abs=0.01), got


def test_floor_geometry_needs_the_altitude_projection(fft_module):
    """Like the points: another projection or no altimeter value keeps the beam bearing."""
    assert _localizer(fft_module, True)._floor_altitude() == pytest.approx(H)
    assert _localizer(fft_module, True, projection="inv_cos_tilt")._floor_altitude() is None
    assert _localizer(fft_module, True, altitude=None)._floor_altitude() is None
    assert _localizer(fft_module, False)._floor_altitude() is None


# ─────────────────── 3. Cartesian image and the warp ───────────────────

def test_polar_to_cartesian_puts_a_floor_spot_where_it_is(fft_module):
    x, y = 9.0, 6.0                                            # a spot well off the centre line
    tex = np.zeros((1800, 1800))
    res, half = 0.05, 45.0
    i, j = int((x + half) / res), int((y + half) / res)
    tex[i - 6:i + 7, j - 6:j + 7] = 1.0
    img = _render(0.0, (tex, res, half)).astype(float)
    img = np.where(img > 60, img, 0.0)

    def spot(f):
        c = f.polar_to_cartesian(img)
        m = c > 0.5 * c.max()
        yy, xx = np.nonzero(m)
        rr = f.cart_range_resolution
        hmax = np.sqrt(RMAX ** 2 - H ** 2)
        return hmax - rr * yy.mean(), rr * (-c.shape[1] / 2.0 + xx.mean() + 0.5)

    fx, fy = spot(_localizer(fft_module, True))
    bx, by = spot(_localizer(fft_module, False))
    # range step: the FFT's own row convention (range_max / rows), as the renderer uses — the
    # +-1 % scale of that convention (ANALYSIS H1) is a separate question; the azimuth is tested here.
    assert np.degrees(abs(np.arctan2(fy, fx) - np.arctan2(y, x))) < 0.5
    assert np.degrees(abs(np.arctan2(by, bx) - np.arctan2(y, x))) > 2.0


def test_polar_warp_undoes_a_yaw(fft_module, yaw_images):
    img0, imgs = yaw_images
    k = 4                                                      # +8 deg
    yaw_deg = float(np.degrees(YAWS[k]))

    floor, beam = _localizer(fft_module, True), _localizer(fft_module, False)
    # what rotation is left between the reference image and the warped one (read on the floor grid)
    left_floor = floor.estimate_rotation(img0.astype(float), floor.polar_warp(imgs[k].astype(np.float32), 0.0, 0.0, yaw_deg))
    left_beam = floor.estimate_rotation(img0.astype(float), beam.polar_warp(imgs[k].astype(np.float32), 0.0, 0.0, yaw_deg))
    assert abs(left_floor['rotation']) < 0.25, left_floor['rotation']
    # the old warp turns the bearing by the full yaw while the image moved about 0.9 of it
    assert abs(left_beam['rotation']) > 0.5, left_beam['rotation']
