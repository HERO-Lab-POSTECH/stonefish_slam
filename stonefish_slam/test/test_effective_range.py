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

The SLAM node's own two pieces — `_apply_effective_range` (shrinks sonar.num_bins /
sonar.range_max with set_parameters) and the crop in `slam_callback_integrated` — are
run from slam.py's source: slam.py cannot be imported without rclpy, so the method
and the callback's `if` block are lifted out of its AST and executed against a fake
node, which is the real code and not a copy of it.
"""
import ast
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


# --- the SLAM node's side: geometry shrink and the callback crop ---------------------

class _FakeNode:
    """What `_apply_effective_range` touches of a rclpy Node."""

    def __init__(self, effective, accept=True):
        self.params = {'sonar.effective_range_max': effective, 'sonar.range_min': RMIN,
                       'sonar.range_max': RMAX, 'sonar.num_bins': NBINS}
        self.accept, self.set_calls, self.warnings, self.infos = accept, [], [], []

    def get_parameter(self, name):
        return types.SimpleNamespace(value=self.params[name])

    def set_parameters(self, parameters):
        self.set_calls.append({p.name: p.value for p in parameters})
        if self.accept:
            self.params.update(self.set_calls[-1])
        return [types.SimpleNamespace(successful=self.accept, reason="rejected") for _ in parameters]

    def get_logger(self):
        return types.SimpleNamespace(warn=self.warnings.append, info=self.infos.append)


def _slam_source():
    path = REPO_ROOT / "stonefish_slam/core/slam.py"
    return ast.parse(path.read_text(encoding="utf-8"), filename=str(path))


def _lift(tree, function_name, namespace):
    """Execute a function of slam.py (its real source) in `namespace`; return it."""
    node = next(n for n in ast.walk(tree)
                if isinstance(n, ast.FunctionDef) and n.name == function_name)
    module = ast.fix_missing_locations(ast.Module(body=[node], type_ignores=[]))
    exec(compile(module, "slam.py", "exec"), namespace)
    return namespace[function_name]


@pytest.fixture
def apply_effective_range(sonar):
    parameter = lambda name, value=None: types.SimpleNamespace(name=name, value=value)  # noqa: E731
    return _lift(_slam_source(), "_apply_effective_range", {
        "effective_range_geometry": sonar.effective_range_geometry, "Parameter": parameter})


def test_node_shrinks_the_declared_geometry_to_what_the_crop_will_leave(sonar, apply_effective_range):
    node = _FakeNode(30.0)
    kept_rows = apply_effective_range(node)
    new_bins, new_rmax, crop = sonar.effective_range_geometry(RMIN, RMAX, NBINS, 30.0)
    assert kept_rows == new_bins == NBINS - crop
    assert node.set_calls == [{'sonar.num_bins': new_bins, 'sonar.range_max': new_rmax}]
    assert node.params['sonar.num_bins'] == kept_rows, \
        "the mappers read num_bins: it must equal the rows the callback leaves"
    assert node.params['sonar.range_min'] == RMIN and not node.warnings


@pytest.mark.parametrize("effective", [0.0, RMAX, RMAX + 5.0, 0.3])
def test_node_leaves_the_geometry_alone_when_the_limit_is_off_or_out_of_range(apply_effective_range,
                                                                           effective):
    node = _FakeNode(effective)
    assert apply_effective_range(node) is None
    assert node.set_calls == [], "the parameters must stay as declared"
    assert bool(node.warnings) == bool(effective), "a non-zero limit that was ignored must say so"


def test_node_refuses_to_run_when_the_geometry_update_is_rejected(apply_effective_range):
    """set_parameters reports a rejection instead of raising; going on would crop blind."""
    with pytest.raises(RuntimeError, match="sonar geometry not updated"):
        apply_effective_range(_FakeNode(30.0, accept=False))


def _crop_block():
    """The callback's own `if self.sonar_crop_num_bins is not None:` block, as a runnable module."""
    callback = next(n for n in ast.walk(_slam_source())
                    if isinstance(n, ast.FunctionDef) and n.name == "slam_callback_integrated")
    block = next(n for n in callback.body if isinstance(n, ast.If)
                 and "sonar_crop_num_bins" in ast.dump(n.test))
    return compile(ast.fix_missing_locations(ast.Module(body=[block], type_ignores=[])),
                   "slam.py", "exec")


def _run_crop(sonar, crop_num_bins, sonar_image, polar_sonar):
    ns = {"self": types.SimpleNamespace(sonar_crop_num_bins=crop_num_bins),
          "crop_far_rows": sonar.crop_far_rows, "sonar_image": sonar_image, "polar_sonar": polar_sonar}
    exec(_crop_block(), ns)
    return ns["sonar_image"], ns["polar_sonar"]


def test_callback_crops_both_images_to_the_rows_the_node_declared(sonar, apply_effective_range):
    node = _FakeNode(30.0)
    kept = apply_effective_range(node)
    rows = np.repeat(np.arange(NBINS, dtype=np.uint8)[:, None], 8, axis=1)    # row r holds r % 256
    image, polar = _run_crop(sonar, kept, rows.copy(), rows.copy())
    for out in (image, polar):
        assert out.shape == (node.params['sonar.num_bins'], 8)
        assert np.array_equal(out, rows[NBINS - kept:]), "the NEAR rows are the last ones"


def test_callback_copies_the_mapping_image(sonar):
    """Keyframes keep `sonar_image`: a view would pin the whole decoded buffer for their life."""
    big = np.zeros((NBINS, 8), np.uint8)
    image, _ = _run_crop(sonar, 400, big, big)
    assert image.shape[0] == 400 and not np.shares_memory(image, big)


def test_callback_does_nothing_when_the_limit_is_off(sonar):
    img = np.zeros((NBINS, 8), np.uint8)
    image, polar = _run_crop(sonar, None, img, None)
    assert image is img and polar is None


def test_the_geometry_is_shrunk_before_anything_reads_it():
    """`_apply_effective_range` runs in __init__ ahead of init_node (which builds FeatureExtraction)."""
    init = next(n for n in ast.walk(_slam_source())
                if isinstance(n, ast.FunctionDef) and n.name == "__init__")
    lines = {}
    for n in ast.walk(init):
        if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr in (
                "_apply_effective_range", "init_node"):
            lines[n.func.attr] = n.lineno
    assert lines["_apply_effective_range"] < lines["init_node"]
