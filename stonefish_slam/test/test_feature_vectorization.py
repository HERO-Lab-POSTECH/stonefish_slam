"""The vectorised peak → point conversion equals the per-peak loop it replaced.

`extract_features_with_pixels` used to walk `for row, col in peak_locs` and call
the scalar `_project_range` / `_beam_azimuth` per peak. 김민종's colcon_ws2
(08-26~27 work, received 2026-12-07) vectorised that loop; the port does the same
on main's projection. The reference below is the old loop and the old scalar
methods **copied verbatim** from main @ 371b1b8, so it does not share code with
what it checks. Random peaks, every projection mode, altitude present and missing,
and near rows that the altitude projection drops (r <= h).
"""
import sys
import types

import numpy as np
import pytest

REL = "stonefish_slam/core/feature_extraction.py"
NUM_BINS, NUM_BEAMS = 500, 512

_STUBS = {
    "cv2": {},
    "cv_bridge": {"CvBridge": object},
    "sensor_msgs": {},
    "sensor_msgs.msg": {"CompressedImage": type("CompressedImage", (), {})},
    "stonefish_slam": {},
    "stonefish_slam.core": {},
    "stonefish_slam.core.cfar": {"CFAR": object},
}


# ---- reference: main @ 371b1b8, verbatim (self -> fe) -------------------------
def _ref_beam_azimuth(fe, bearing_rad, proj_m):
    if fe.projection != 'altitude':
        return bearing_rad
    h = getattr(fe.node, 'altitude_m', None)
    if not h or h <= 0.0 or proj_m <= 0.0:
        return bearing_rad
    t = np.tan(bearing_rad)
    b = t * np.cos(fe.sonar_tilt_rad)
    c = t * float(h) * np.sin(fe.sonar_tilt_rad) / proj_m
    return float(np.arcsin(np.clip(c / np.hypot(1.0, b), -1.0, 1.0)) + np.arctan(b))


def _ref_project_range(fe, range_m, counters):
    if fe.projection == 'altitude':
        h = getattr(fe.node, 'altitude_m', None)
        if h is None or h <= 0.0:
            counters['alt_missing'] += 1
            return range_m * fe._inv_cos_tilt
        if range_m <= h:
            counters['dropped'] += 1
            return None
        return float(np.sqrt(range_m * range_m - h * h))
    if fe.projection == 'inv_cos_tilt':
        return range_m * fe._inv_cos_tilt
    return range_m


def _ref_points(fe, peak_locs):
    counters = {'alt_missing': 0, 'dropped': 0}
    points_cartesian = []
    for row, col in peak_locs:
        range_m = fe.range_max - (row / (fe.num_bins - 1)) * (fe.range_max - fe.range_min)
        bearing_rad = np.radians(-fe.horizontal_fov / 2.0 +
                                 (col / (fe.num_beams - 1)) * fe.horizontal_fov)
        proj_m = _ref_project_range(fe, range_m, counters)
        if proj_m is None:
            continue
        azimuth_rad = _ref_beam_azimuth(fe, bearing_rad, proj_m)
        points_cartesian.append([proj_m * np.cos(azimuth_rad), proj_m * np.sin(azimuth_rad)])
    return np.array(points_cartesian), counters
# --------------------------------------------------------------------------------


@pytest.fixture
def make_extractor(load_module):
    preexisting = set(sys.modules)
    for name, attrs in _STUBS.items():
        if name not in sys.modules:
            mod = types.ModuleType(name)
            for k, v in attrs.items():
                setattr(mod, k, v)
            sys.modules[name] = mod
    try:
        module = load_module(REL, "feature_extraction_vectorization")

        def make(peaks, projection, altitude, tilt_deg=30.0):
            fe = module.FeatureExtraction.__new__(module.FeatureExtraction)
            fe.frame_count, fe.skip, fe.threshold, fe.alg = 0, 1, 0, "SOCA"
            fe.range_min, fe.range_max = 0.5, 40.0
            fe.num_bins, fe.num_beams, fe.horizontal_fov = NUM_BINS, NUM_BEAMS, 130.0
            fe.projection = projection
            fe.sonar_tilt_rad = float(np.radians(tilt_deg))
            fe._inv_cos_tilt = 1.0 / float(np.cos(fe.sonar_tilt_rad))
            fe.proj_dropped = fe.proj_alt_missing = 0
            fe.node = types.SimpleNamespace(
                altitude_m=altitude,
                get_logger=lambda: types.SimpleNamespace(debug=lambda *a, **k: None))
            polar = peaks.astype(np.uint8) * 255
            fe.BridgeInstance = types.SimpleNamespace(
                imgmsg_to_cv2=lambda msg, desired_encoding=None: polar)
            fe.detector = types.SimpleNamespace(detect=lambda img, alg: peaks)
            return fe

        yield make
    finally:
        for name in set(sys.modules) - preexisting:
            del sys.modules[name]


@pytest.mark.parametrize("projection,altitude", [
    ("legacy", 6.4), ("inv_cos_tilt", 6.4), ("altitude", 6.4), ("altitude", 25.0),
    ("altitude", None),
])
@pytest.mark.parametrize("seed", [0, 1, 2])
def test_vectorised_points_equal_the_loop(make_extractor, projection, altitude, seed):
    rng = np.random.default_rng(seed)
    peaks = np.zeros((NUM_BINS, NUM_BEAMS), dtype=bool)
    peaks[rng.integers(0, NUM_BINS, 600), rng.integers(0, NUM_BEAMS, 600)] = True
    peaks[NUM_BINS - 20:, :8] = True        # near rows: dropped when altitude is 6.4 or 25 m

    fe = make_extractor(peaks, projection, altitude)
    points, peak_locs = fe.extract_features_with_pixels(object())
    ref_points, counters = _ref_points(fe, np.argwhere(peaks))

    assert peak_locs.tolist() == np.argwhere(peaks).tolist()
    assert points.shape == ref_points.shape
    assert np.allclose(points, ref_points, rtol=0.0, atol=1e-12)
    assert fe.proj_dropped == counters['dropped']
    assert fe.proj_alt_missing == counters['alt_missing']
    if projection == "altitude" and altitude:
        assert counters['dropped'] > 0, "test premise: some peaks are dropped"
