# SPDX-FileCopyrightText: 2025 Seungmin Kim
#
# SPDX-License-Identifier: GPL-3.0-or-later

"""The floor drop from the sonar's own first bottom return (core/sonar_floor.py).

The images come from an independent renderer — rays of the tilted sonar (bearing in the sensor frame,
elevation inside the vertical aperture), rotated by the vehicle's roll and pitch with scipy's rotations,
intersected with a flat floor by bisection; the Stonefish vertical lobe (`sonarOutput.comp`:
smoothstep(0, 0.2, f) (1 - smoothstep(0.8, 1, f))) and additive noise — none of the closed forms under test.

Checks:
  1. Over a flat floor the drop is the floor's, level or rolled and pitched (with the attitude given),
     and ignoring a 2 deg pitch moves it the way the edge ray says.
  2. A structure under the vehicle, outside the sonar's aperture, makes an altimeter-like value (the
     shortest drop under the vehicle, as the simulator's DVL) short; the first-return drop stays the
     floor's, and the FFT seed's floor grid built with it reads a yaw at slope 1 where the short value
     reads less (krit tracks/sonar-tilt-geometry.md 10).
  3. No floor in range, or the floor inside the first leading window: no drop (the node keeps the
     altimeter).
  4. The attitude read from the navigation quaternion; the node puts one drop under the points and the
     FFT seed.
"""
import ast
import pathlib
import sys
import types

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
import numpy.fft  # noqa: E402,F401
import scipy.fft  # noqa: E402,F401
import scipy.interpolate  # noqa: E402,F401
import scipy.ndimage  # noqa: E402,F401
from scipy.spatial.transform import Rotation  # noqa: E402

REL = "stonefish_slam/core/sonar_floor.py"
REL_FFT = "stonefish_slam/core/localization_fft.py"
TAU = np.radians(30.0)
VFOV = np.radians(20.0)
FOV = np.radians(130.0)
ROWS, COLS = 500, 512
RMIN, RMAX = 0.5, 40.0
H = 5.0
NTC = 20                                   # slam.yaml CFAR.Ntc


@pytest.fixture
def sf(load_module):
    return load_module(REL, "sonar_floor_under_test")


def _drop(sf):
    return sf.FirstReturnDrop(ROWS, COLS, RMIN, RMAX, FOV, VFOV, TAU, NTC)


# ─────────────────── independent renderer (FRD body: x fwd, y stbd, z down; world NED) ───────────────────

_B = np.array([np.cos(TAU), 0.0, np.sin(TAU)])     # boresight, tilted down
_L = np.array([0.0, 1.0, 0.0])
_U = np.array([np.sin(TAU), 0.0, -np.cos(TAU)])    # the sensor's up axis


def _world_dir(beta, e, roll, pitch):
    d = (np.cos(e) * np.cos(beta))[..., None] * _B + (np.cos(e) * np.sin(beta))[..., None] * _L \
        + np.sin(e)[..., None] * _U
    R = Rotation.from_euler('ZYX', [0.0, pitch, roll]).as_matrix()    # world <- body, yaw dropped
    return d @ R.T


def _smoothstep(a, b, x):
    t = np.clip((x - a) / (b - a), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def _render(roll=0.0, pitch=0.0, h=H, seed=0, yaw=0.0, tex=None):
    """Polar image of a flat floor h below the sonar, row 0 far, in the feature_extraction row convention
    (range_min .. range_max): each cell holds the return of the elevation whose ray meets the floor at
    that slant range (bisection over the aperture; none -> water column or beyond the footprint)."""
    r = np.broadcast_to((RMAX - np.arange(ROWS) / (ROWS - 1) * (RMAX - RMIN))[:, None], (ROWS, COLS))
    beta = np.broadcast_to(np.linspace(-FOV / 2, FOV / 2, COLS)[None, :], (ROWS, COLS))
    depth = lambda e: r * _world_dir(beta, e, roll, pitch)[..., 2] - h  # noqa: E731  (falls as e rises)
    lo = np.full(r.shape, -VFOV / 2)
    hi = np.full(r.shape, VFOV / 2)
    seen = (depth(lo) >= 0) & (depth(hi) <= 0)
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        below = depth(mid) > 0
        lo = np.where(below, mid, lo)
        hi = np.where(below, hi, mid)
    e = np.where(seen, 0.5 * (lo + hi), np.nan)
    f = (np.nan_to_num(e) + VFOV / 2) / VFOV
    lobe = _smoothstep(0.0, 0.2, f) * (1.0 - _smoothstep(0.8, 1.0, f))
    bright = 150.0 if tex is None else tex(r, beta, np.nan_to_num(e), roll, pitch, yaw)
    img = np.where(seen, bright * lobe, 0.0)
    img = img + 3.0 * np.random.default_rng(seed).standard_normal(img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)


# The drop can only be read between the lower edge ray (the model) and the ray where the lobe reaches
# full weight (the shader's 0.2 of the aperture): the first cell above the water-column noise lies on
# the lobe's rising flank, and that flank's ray is read as the edge ray.
_FLANK = np.sin(TAU + VFOV / 2) / np.sin(TAU + VFOV / 2 - 0.2 * VFOV)
_STEP = (RMAX - RMIN) / (ROWS - 1)


# ─────────────────── 1. flat floor ───────────────────

@pytest.mark.parametrize("roll, pitch", [(0.0, 0.0), (np.radians(1.5), np.radians(-2.0)),
                                         (np.radians(-1.0), np.radians(2.5))])
def test_the_drop_over_a_flat_floor(sf, roll, pitch):
    h, beams = _drop(sf).estimate(_render(roll, pitch), roll, pitch)
    assert beams > COLS // 2
    assert H - _STEP <= h <= H * _FLANK, (h, H, H * _FLANK)
    assert h == pytest.approx(H, rel=0.03), h


def test_ignoring_the_pitch_moves_the_drop_as_the_edge_ray_does(sf):
    """Nose down 2 deg: the edge ray points 2 deg steeper, so read as level the same edge range gives
    a drop smaller by about sin(40 deg) / sin(42 deg) (exactly so on the centre beam)."""
    pitch = np.radians(-2.0)
    img = _render(0.0, pitch)
    est = _drop(sf)
    with_att, _ = est.estimate(img, 0.0, pitch)
    level, _ = est.estimate(img, 0.0, 0.0)
    want = np.sin(TAU + VFOV / 2) / np.sin(TAU + VFOV / 2 - pitch)
    assert level / with_att == pytest.approx(want, abs=0.01), (level / with_att, want)


# ─────────────────── 2. a structure under the vehicle ───────────────────

BOX_HALF, BOX_TOP = 1.5, 3.0               # 3 m x 3 m under the vehicle, its top 3 m below the sonar


def _dvl_like():
    """The simulator's DVL altitude is the shortest of its four beams (Stonefish DVL.cpp); over the box
    every beam lands on its top."""
    return BOX_TOP


def test_the_box_is_outside_the_sonar_aperture():
    """The steepest ray of the aperture (40 deg down, plus 2.5 deg of pitch) reaches the box top's
    depth beyond the box — the sonar images only the floor, the altimeter only the box."""
    steepest = TAU + VFOV / 2 + np.radians(2.5)
    assert BOX_TOP / np.tan(steepest) > BOX_HALF


def test_a_structure_under_the_vehicle_shortens_the_altimeter_not_the_first_return(sf):
    h, _ = _drop(sf).estimate(_render())
    assert _dvl_like() < 0.7 * H
    assert h == pytest.approx(H, rel=0.03), h


def _floor_tex(seed=0, res=0.05, half=45.0):
    from scipy.ndimage import gaussian_filter, map_coordinates
    rng = np.random.default_rng(seed)
    n = int(2 * half / res)
    t = gaussian_filter(rng.random((n, n)), 3.0)
    t = (t - t.min()) / (t.max() - t.min())

    def bright(r, beta, e, roll, pitch, yaw):
        p = r[..., None] * _world_dir(beta, e, roll, pitch)
        c, s = np.cos(yaw), np.sin(yaw)
        xw, yw = c * p[..., 0] - s * p[..., 1], s * p[..., 0] + c * p[..., 1]
        return 60.0 + 160.0 * map_coordinates(t, [(xw + half) / res, (yw + half) / res], order=1, mode='constant')
    return bright


def test_the_fft_seed_reads_the_yaw_with_the_first_return_drop(sf, load_module):
    """The same yaw images, the FFT floor grid built with the first-return drop against the altimeter-like
    value of the structure: slope 1 against visibly less (the 1b residual, tracks/sonar-tilt-geometry.md 10)."""
    preexisting = set(sys.modules)
    for name in ("stonefish_slam", "stonefish_slam.utils", "stonefish_slam.utils.sonar"):
        if name not in sys.modules:
            sys.modules[name] = types.ModuleType(name)
    sys.modules["stonefish_slam.utils.sonar"].OculusProperty = object
    try:
        fft = load_module(REL_FFT, "localization_fft_first_return")
        tex = _floor_tex()
        yaws = np.radians([-10.0, -6.0, 6.0, 10.0])
        img0 = _render(tex=tex, seed=1)
        imgs = [_render(tex=tex, seed=k + 2, yaw=y) for k, y in enumerate(yaws)]
        h, _ = _drop(sf).estimate(img0)

        def slope(alt):
            o = types.SimpleNamespace(range_max=RMAX, range_resolution=RMAX / ROWS, num_ranges=ROWS,
                                      horizontal_fov=FOV, vertical_fov=VFOV, num_beams=COLS,
                                      angular_resolution=FOV / COLS, tilt_angle_rad=TAU, tilt_angle_deg=30.0,
                                      projection="altitude", altitude_m=alt)
            f = fft.FFTLocalizer(oculus=o, rotation_candidates=1, floor_geometry=True)
            got = np.array([f.estimate_rotation(img0.astype(float), im.astype(float))['rotation'] for im in imgs])
            t = np.degrees(yaws)
            return float(np.sum(got * t) / np.sum(t * t))

        s_edge, s_dvl = slope(h), slope(_dvl_like())
        assert s_edge == pytest.approx(1.0, abs=0.02), (s_edge, h)
        assert s_dvl < s_edge - 0.02, (s_dvl, s_edge)
    finally:
        for name in set(sys.modules) - preexisting:
            del sys.modules[name]


# ─────────────────── 3. no edge ───────────────────

def test_no_floor_in_range_gives_no_drop(sf):
    noise = np.clip(3.0 * np.random.default_rng(3).standard_normal((ROWS, COLS)), 0, 255).astype(np.uint8)
    h, beams = _drop(sf).estimate(noise)
    assert h is None and beams < COLS // 2


def test_a_floor_inside_the_first_leading_window_gives_no_drop(sf):
    """The water column must fill the first window (range_min + 20 cells = 2.1 m): a floor 0.8 m below
    the sonar returns from 1.2 m on the centre beam, inside it."""
    h, _ = _drop(sf).estimate(_render(h=0.8))
    assert h is None


# ─────────────────── 4. attitude and wiring ───────────────────

@pytest.mark.parametrize("roll, pitch, yaw", [(0.02, -0.03, 1.2), (-0.05, 0.04, -2.8), (0.0, 0.0, 0.3)])
def test_roll_pitch_from_the_navigation_quaternion(sf, roll, pitch, yaw):
    x, y, z, w = Rotation.from_euler('ZYX', [yaw, pitch, roll]).as_quat()
    got = sf.roll_pitch_ned(types.SimpleNamespace(x=x, y=y, z=z, w=w))
    assert got == pytest.approx((roll, pitch), abs=1e-9)


def test_the_node_projects_points_and_seed_with_one_drop():
    """The selection path sets altitude_m from the first return BEFORE feature extraction reads it,
    and the keyframe carries that value (frame.altitude: the FFT seed, the loop footprint).
    (_take_keyframe: the part of slam_callback_integrated below the keyframe choice, moved there
    unchanged when the choice became core/keyframe_source.py, 12-23.)"""
    src = (pathlib.Path(__file__).resolve().parents[2] / "stonefish_slam/core/slam.py").read_text()
    fn = next(n for n in ast.walk(ast.parse(src))
              if isinstance(n, ast.FunctionDef) and n.name == "_take_keyframe")
    code = ast.unparse(fn)
    i_alt = code.index("self.altitude_m = self._altitude_at(")
    i_drop = code.index("self._first_return_drop(sonar_msg, odom_msg)")
    i_set = code.index("self.altitude_m = drop[0]")
    i_feat = code.index("self.feature_extractor.extract_features")
    i_frame = code.index("frame.altitude = self.altitude_m")
    assert i_alt < i_drop < i_set < i_feat < i_frame
