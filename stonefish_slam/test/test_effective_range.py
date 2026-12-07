"""`sonar.effective_range_max` — cut the far band off every polar image, consistently.

The SLAM node shrinks `sonar.num_bins`/`sonar.range_max` and crops the far rows
of each image. FeatureExtraction maps a row to a range with
``range_max - row / (num_bins - 1) * (range_max - range_min)``, and the contract
pinned here is for that model: **a kept row must decode to the same range it had
before the cut.** If the shrunk geometry and the crop disagree by even one row,
every point shifts by one range bin (~8 cm) — silently.

Not every consumer uses that model: the 2D/3D mappers step by
``(range_max - range_min) / num_bins`` and FFT by ``range_max / num_bins``
(core/localization_fft.py polar_to_cartesian), so under the crop their row step
moves slightly — FFT +3.3 % at a 10 m effective range, +0.35 % at 30 m. That is
recorded in P4_FLAGS.md and left to the sensor-model unification.

utils/sonar.py is numpy-only (load_module). FeatureExtraction is driven end to end
with its CFAR detector replaced by `img > 0`, so the crop is visible in the peaks.
"""
import sys
import types
from pathlib import Path

import numpy as np
import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
RMIN, RMAX, NBINS = 0.5, 40.0, 500


@pytest.fixture
def sonar(load_module):
    return load_module("stonefish_slam/utils/sonar.py", "sonar_effective_range")


def _row_range(row, range_min, range_max, num_bins):
    return range_max - row / (num_bins - 1) * (range_max - range_min)


@pytest.mark.parametrize("effective", [0.0, None, RMAX, RMAX + 5.0, RMIN, 0.3, 0.51,
                                       RMAX - 0.01])   # rounds to 0 cropped rows
def test_off_or_out_of_range_limits_change_nothing(sonar, effective):
    assert sonar.effective_range_geometry(RMIN, RMAX, NBINS, effective) is None


@pytest.mark.parametrize("effective", [30.0, 25.0, 12.3, 39.9])
def test_kept_rows_decode_to_their_original_ranges(sonar, effective):
    new_bins, new_rmax, crop = sonar.effective_range_geometry(RMIN, RMAX, NBINS, effective)
    assert new_bins == NBINS - crop
    step = (RMAX - RMIN) / (NBINS - 1)
    assert abs(new_rmax - effective) <= 0.5 * step + 1e-9, "the cut lands on the nearest row"
    for kept_row in (0, 1, new_bins // 2, new_bins - 1):
        assert _row_range(kept_row, RMIN, new_rmax, new_bins) == pytest.approx(
            _row_range(kept_row + crop, RMIN, RMAX, NBINS), abs=1e-9)


def test_crop_keeps_the_near_rows(sonar):
    img = np.arange(10 * 3).reshape(10, 3)
    kept = sonar.crop_far_rows(img, 4)
    assert kept.shape == (4, 3)
    assert np.array_equal(kept, img[6:]), "rows are FAR-first: the last rows are the near ones"
    assert sonar.crop_far_rows(img, 10) is img
    assert sonar.crop_far_rows(img, 12) is img


# --- FeatureExtraction end to end -------------------------------------------------

@pytest.fixture
def extractor(sonar):
    """A FeatureExtraction whose node carries the shrunk geometry, as SLAMNode sets it."""
    preexisting = set(sys.modules)
    stubs = {
        "cv2": {},
        "cv_bridge": {"CvBridge": object},
        "sensor_msgs": {},
        "sensor_msgs.msg": {"CompressedImage": type("CompressedImage", (), {})},
        "stonefish_slam.core.cfar": {"CFAR": object},
    }
    # Real (namespace) packages, so the lazy `from stonefish_slam.utils.sonar
    # import crop_far_rows` inside extract_features_with_pixels resolves to the file.
    for pkg in ("stonefish_slam", "stonefish_slam.core", "stonefish_slam.utils"):
        if pkg not in sys.modules:
            m = types.ModuleType(pkg)
            m.__path__ = [str(REPO_ROOT / pkg.replace(".", "/"))]
            sys.modules[pkg] = m
    for name, attrs in stubs.items():
        if name not in sys.modules:
            mod = types.ModuleType(name)
            for k, v in attrs.items():
                setattr(mod, k, v)
            sys.modules[name] = mod
    try:
        import importlib.util
        spec = importlib.util.spec_from_file_location(
            "fe_effective_range", str(REPO_ROOT / "stonefish_slam/core/feature_extraction.py"))
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)

        def make(polar, effective):
            new_bins, new_rmax, crop = sonar.effective_range_geometry(RMIN, RMAX, NBINS, effective)
            fe = module.FeatureExtraction.__new__(module.FeatureExtraction)
            fe.frame_count, fe.skip, fe.threshold, fe.alg = 0, 1, 0, "SOCA"
            fe.range_min, fe.range_max, fe.num_bins = RMIN, new_rmax, new_bins
            fe.num_beams, fe.horizontal_fov = polar.shape[1], 130.0
            fe.projection = "legacy"          # norm of a point = decoded range
            fe.sonar_tilt_rad, fe._inv_cos_tilt = 0.0, 1.0
            fe.proj_dropped = fe.proj_alt_missing = 0
            fe.node = types.SimpleNamespace(
                sonar_crop_num_bins=new_bins,
                get_logger=lambda: types.SimpleNamespace(debug=lambda *a, **k: None))
            fe.BridgeInstance = types.SimpleNamespace(
                imgmsg_to_cv2=lambda msg, desired_encoding=None: polar)
            fe.detector = types.SimpleNamespace(detect=lambda img, alg: img > 0)
            return fe, crop

        yield make
    finally:
        for name in set(sys.modules) - preexisting:
            del sys.modules[name]


def test_feature_points_keep_their_recorded_range(extractor):
    polar = np.zeros((NBINS, 64), np.uint8)
    row_full = 300
    polar[row_full, 32] = 255
    fe, crop = extractor(polar, effective=30.0)
    points, peak_locs = fe.extract_features_with_pixels(object())

    assert peak_locs.tolist() == [[row_full - crop, 32]], "the far rows were not cropped"
    assert float(np.hypot(*points[0])) == pytest.approx(
        _row_range(row_full, RMIN, RMAX, NBINS), abs=1e-9), \
        "a cropped image decoded with the shrunk geometry moved the point"


def test_targets_in_the_cut_band_disappear(extractor):
    polar = np.zeros((NBINS, 64), np.uint8)
    polar[10, 20] = 255                     # ~39 m: beyond a 30 m effective range
    fe, _ = extractor(polar, effective=30.0)
    points, peak_locs = fe.extract_features_with_pixels(object())
    assert len(points) == 0 and len(peak_locs) == 0
