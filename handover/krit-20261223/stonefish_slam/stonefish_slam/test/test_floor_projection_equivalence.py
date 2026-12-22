"""`sonar.projection: altitude` == 김민종's `slant_correction: floor` — why there is one implementation.

김민종's colcon_ws2 (08-26~27 work, received 2026-12-07) added a second slant
correction to the ICP point path: back-project each echo onto the floor plane by
solving the elevation e from ``sin(t)·r·cos(e)·cos(b) + cos(t)·r·sin(e) = H``.
main already had `altitude` (ρ = sqrt(r² − h²) plus the tilted-frame azimuth,
6155510 / 9ba6958, validated on the tilt30 bags). The port kept main's and did not
add his, on the strength of the comparison below. If main's projection changes,
this file says whether it still is the floor back-projection.

The reference is his `_project_to_2d` floor branch, copied verbatim. Expected
values are also checked against the forward model (CONVENTIONS §2.8).

Where the two are *not* the same code, by design (not compared here): r <= h
(main drops the point), no altimeter yet (main falls back to r / cos τ), and no
floor solution at all (h > R).
"""
import sys
import types

import numpy as np
import pytest

REL = "stonefish_slam/core/feature_extraction.py"

_STUBS = {
    "cv2": {},
    "cv_bridge": {"CvBridge": object},
    "stonefish_slam": {},
    "stonefish_slam.core": {},
    "stonefish_slam.core.cfar": {"CFAR": object},
}


def kim_floor_projection(range_m, bearing_rad, altitude, tilt_rad):
    """김민종 FeatureExtraction._project_to_2d, `slant_correction == 'floor'` branch, verbatim."""
    t = tilt_rad
    ct, st = np.cos(t), np.sin(t)
    A = st * range_m * np.cos(bearing_rad)
    B = ct * range_m
    R = np.hypot(A, B)
    val = np.clip(altitude / np.maximum(R, 1e-9), -1.0, 1.0)
    delta, ca = np.arctan2(B, A), np.arccos(val)
    cand = np.stack([delta - ca, delta + ca])
    e = cand[np.argmin(np.abs(cand), axis=0), np.arange(len(range_m))]
    xs = range_m * np.cos(e) * np.cos(bearing_rad)
    zs = range_m * np.sin(e)
    x = ct * xs - st * zs
    y = range_m * np.cos(e) * np.sin(bearing_rad)
    return np.stack([x, y], axis=1)


@pytest.fixture
def main_projection(load_module):
    """(r, b, h, tilt) -> (x, y) through main's _project_range + _beam_azimuth, or None."""
    preexisting = set(sys.modules)
    for name, attrs in _STUBS.items():
        if name not in sys.modules:
            mod = types.ModuleType(name)
            for k, v in attrs.items():
                setattr(mod, k, v)
            sys.modules[name] = mod
    try:
        module = load_module(REL, "feature_extraction_floor_equivalence")

        def project(r, b, h, tilt):
            fe = module.FeatureExtraction.__new__(module.FeatureExtraction)
            fe.projection = "altitude"
            fe.sonar_tilt_rad = tilt
            fe._inv_cos_tilt = 1.0 / np.cos(tilt)
            fe.proj_dropped = fe.proj_alt_missing = 0
            fe.node = types.SimpleNamespace(altitude_m=h)
            rho = fe._project_range(r)
            if rho is None:
                return None
            phi = fe._beam_azimuth(b, rho)
            return rho * np.cos(phi), rho * np.sin(phi)

        yield project
    finally:
        for name in set(sys.modules) - preexisting:
            del sys.modules[name]


def test_same_floor_point_over_the_solvable_grid(main_projection):
    worst, n = 0.0, 0
    for tilt_deg in (0.0, 10.0, 20.0, 30.0, 45.0, 60.0):
        tilt = np.radians(tilt_deg)
        for h in (0.5, 2.0, 4.6, 10.0, 20.0):
            for r in np.linspace(0.5, 40.0, 25):
                for b in np.radians(np.linspace(-65.0, 65.0, 21)):
                    reach = r * np.hypot(np.sin(tilt) * np.cos(b), np.cos(tilt))
                    if r <= h or h > reach:      # no floor point with this (r, b)
                        continue
                    m = main_projection(r, b, h, tilt)
                    k = kim_floor_projection(np.array([r]), np.array([b]), h, tilt)[0]
                    worst = max(worst, abs(m[0] - k[0]), abs(m[1] - k[1]))
                    n += 1
    assert n > 10000, "grid too sparse to mean anything"
    assert worst < 1e-9, f"main's altitude projection left the floor back-projection by {worst:.3e} m"


def test_both_recover_floor_points_inside_the_vertical_aperture(main_projection):
    """Forward model: floor point (X, Y) at depth h, sonar pitched down by tilt."""
    rng = np.random.default_rng(7)
    checked = 0
    for tilt_deg in (10.0, 30.0, 45.0):
        tilt = np.radians(tilt_deg)
        for h in (2.0, 4.6, 10.0):
            X, Y = rng.uniform(0.5, 40.0, 400), rng.uniform(-40.0, 40.0, 400)
            xs = np.cos(tilt) * X + np.sin(tilt) * h
            zs = -np.sin(tilt) * X + np.cos(tilt) * h
            r = np.sqrt(xs ** 2 + Y ** 2 + zs ** 2)
            b = np.arctan2(Y, xs)
            elev = np.arctan2(zs, np.hypot(xs, Y))
            seen = (np.abs(elev) <= np.radians(10.0)) & (np.abs(b) <= np.radians(65.0)) & (r <= 40.0)
            k = kim_floor_projection(r[seen], b[seen], h, tilt)
            for i, (Xi, Yi) in enumerate(zip(X[seen], Y[seen])):
                m = main_projection(r[seen][i], b[seen][i], h, tilt)
                assert m == pytest.approx((Xi, Yi), abs=1e-9)
                assert k[i] == pytest.approx((Xi, Yi), abs=1e-9)
                checked += 1
    assert checked > 200
