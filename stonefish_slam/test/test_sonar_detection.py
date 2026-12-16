"""Sonar object detector: geometry, pre/post-processing, inference settings, node and launch wiring.

Layers (none needs a GPU):
  - pure functions of `core/sonar_detection.py` on a tiny synthetic image;
  - the fan geometry against an independent forward model (numpy port of KNU's
    `get_fan_remap` + rotate + flip), not against its own inverse;
  - the model call replaced by a fake `predict` at the ultralytics boundary only;
  - static check of the node (one subscription, no ground truth, declared parameters);
  - message building and launch parameter typing (need rclpy / launch_ros; skipped where absent);
  - real weights on CPU: runs only when SONAR_DETECTOR_WEIGHTS (v2 best.pt) and
    SONAR_DETECTOR_FRAMES (a directory of fan PNGs) are both set; it compares the node path with
    ultralytics' own path-based prediction used for the recog-plan 13.5 judgement. Without them
    that one test is skipped.
"""
import ast
import math
import os
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
NODE = ROOT / 'stonefish_slam' / 'nodes' / 'sonar_object_detector_node.py'


@pytest.fixture
def sd(load_module):
    return load_module('stonefish_slam/core/sonar_detection.py', 'sonar_detection_under_test')


def test_inference_settings_are_the_preregistered_ones(sd):
    assert (sd.CONF, sd.IOU, sd.MAX_DET) == (0.5, 0.7, 100)


# ---- fan geometry ----------------------------------------------------------------------------

def _knu_fan_maps(g, in_h, in_w):
    """Independent numpy port of KNU `get_fan_remap` + `raw_to_fan` (rot90 CCW, flip left-right),
    applied to the sampling maps instead of an image. Returns per final-image pixel the polar
    (range m, bearing rad) it samples, NaN outside the fan. Written from the C++, not from
    `FanGeometry`."""
    rmax, rmin, half = g.rmax_m, g.rmin_m, math.radians(g.half_fov_deg)
    out_w = g.out_width_px
    out_h = int(math.floor(out_w * (2 * rmax * math.sin(half)) / (rmax - rmin) + 0.5))
    yrmax = rmax * math.sin(half)
    dx, dy = (rmax - rmin) / (out_w - 1), 2 * yrmax / (out_h - 1)
    ys = -yrmax + dy * np.arange(out_h)[:, None]
    xs = rmin + dx * np.arange(out_w)[None, :]
    rr, th = np.hypot(xs, ys), np.arctan2(ys, xs)
    inside = (rr >= rmin) & (rr <= rmax) & (th >= -half) & (th <= half)
    # pre-rotation maps are (out_h, out_w); the published image is rot90(CCW) then fliplr
    rng = np.where(inside, rr, np.nan)
    brg = np.where(inside, th, np.nan)
    return np.fliplr(np.rot90(rng, 1)), np.fliplr(np.rot90(brg, 1))


@pytest.mark.parametrize('rmax,rmin,half,w', [(40.0, 0.5, 65.0, 300), (25.0, 1.0, 60.0, 200)])
def test_fan_inverse_matches_independent_knu_forward_model(sd, rmax, rmin, half, w):
    g = sd.FanGeometry(rmax, rmin, half, w)
    rng, brg = _knu_fan_maps(g, 500, 512)
    assert rng.shape == g.shape
    tol_m = 0.5 / min(g.px_per_m_range, g.px_per_m_cross)
    for r0, deg in [(5.0, 20.0), (12.3, -45.0), (rmax * 0.75, 10.0), (rmin + 0.4, 0.0),
                    (rmax - 1.0, -half + 3.0), (rmax * 0.5, half - 2.0)]:
        target = np.array([r0 * math.cos(math.radians(deg)), r0 * math.sin(math.radians(deg))])
        x_img = rng * np.cos(brg)       # where each fan pixel really looks (NaN outside)
        y_img = rng * np.sin(brg)
        d = np.hypot(x_img - target[0], y_img - target[1])
        row, col = np.unravel_index(np.nanargmin(d), d.shape)
        x, y = g.pixel_to_sonar_xy(col, row)
        # the inverse reproduces what KNU's map says this pixel looks at (< 0.5 px), and the
        # pixel nearest to the target is within a pixel diagonal of it
        assert np.hypot(x - x_img[row, col], y - y_img[row, col]) < tol_m, (r0, deg)
        assert np.hypot(x - target[0], y - target[1]) < 2 * tol_m, (r0, deg)
        assert np.sign(y) == np.sign(target[1]) or abs(target[1]) < tol_m  # +y = +bearing


def test_fan_default_matches_the_measured_image(sd):
    g = sd.DEFAULT_FAN
    assert g.shape == (300, 551)  # recog-plan 12.3 / the real KNU output
    assert g.px_per_m_range == pytest.approx(299 / 39.5)
    assert g.px_per_m_cross == pytest.approx(550 / (80 * math.sin(math.radians(65))))
    assert g.px_per_m_range != pytest.approx(g.px_per_m_cross, rel=1e-3)  # two different scales
    assert g.origin_col == 275.0


def test_fan_geometry_follows_the_knu_parameters(sd):
    a, b = sd.FanGeometry(), sd.FanGeometry(rmax_m=20.0)
    assert a.shape != b.shape
    xa, ya = a.pixel_to_sonar_xy(10, 20)
    xb, yb = b.pixel_to_sonar_xy(10, 20)
    assert (xa, ya) != (xb, yb)


@pytest.mark.parametrize('kw', [dict(rmax_m=0.4), dict(half_fov_deg=0.0), dict(out_width_px=4)])
def test_fan_geometry_refuses_nonsense(sd, kw):
    with pytest.raises(ValueError):
        sd.FanGeometry(**kw)


# ---- pre / post-processing -------------------------------------------------------------------

def _signed_area_centroid(xy):
    x, y = xy[:, 0], xy[:, 1]
    x1, y1 = np.roll(x, -1), np.roll(y, -1)
    cross = x * y1 - x1 * y
    a2 = cross.sum()
    return ((x + x1) * cross).sum() / (3 * a2), ((y + y1) * cross).sum() / (3 * a2)


def test_mask_centroid_is_the_filled_mask_not_the_signed_area(sd):
    pytest.importorskip('cv2')
    # A self-crossing outline (a multi-part mask concatenated into one polygon can produce such
    # crossings): its signed area is ~0, so the area centroid is garbage; the filled mask is not.
    bow = np.array([(40, 40), (60, 60), (60, 40), (40, 60)], float)
    with np.errstate(all='ignore'):
        old_col, old_row = _signed_area_centroid(bow)
    assert not (40 <= old_col <= 60 and 40 <= old_row <= 60)   # the failure this guards against
    col, row = sd.mask_centroid(bow, (300, 551))
    assert (col, row) == pytest.approx((50.0, 50.0), abs=1.5)
    col, row = sd.mask_centroid(np.array([(10, 10), (20, 10), (20, 20), (10, 20)], float), (300, 551))
    assert (col, row) == pytest.approx((15.0, 15.0), abs=0.6)


def test_model_input_is_three_identical_channels(sd):
    img = np.random.default_rng(0).integers(0, 255, (300, 551), dtype=np.uint8)
    out = sd.to_model_input(img)
    assert out.shape == (300, 551, 3) and out.dtype == np.uint8 and out.flags.c_contiguous
    for c in range(3):
        assert np.array_equal(out[:, :, c], img)


@pytest.mark.parametrize('bad', [np.zeros((300, 550), np.uint8), np.zeros((299, 551), np.uint8),
                                 np.zeros((300, 551), np.float32), np.zeros((300, 551, 3), np.uint8)])
def test_wrong_image_is_refused_not_resized(sd, bad):
    with pytest.raises(ValueError):
        sd.to_model_input(bad)


class _FakeModel:
    """Stands in for ultralytics YOLO at its predict boundary and records the call."""

    def __init__(self, polygons, scores, names=None, imgsz=576):
        self.polygons, self.scores, self.calls = polygons, scores, []
        self.names = {0: 'item'} if names is None else names
        self.ckpt = {'train_args': {'imgsz': imgsz}} if imgsz else {}

    def predict(self, img, **kw):
        self.calls.append((img, kw))
        masks = SimpleNamespace(xy=self.polygons) if self.polygons is not None else None
        boxes = SimpleNamespace(conf=SimpleNamespace(tolist=lambda: list(self.scores)))
        return [SimpleNamespace(masks=masks, boxes=boxes)]


def test_detector_postprocessing_and_call_arguments(sd):
    pytest.importorskip('cv2')
    g = sd.DEFAULT_FAN
    col, row = 120.0, 80.0
    poly = np.array([[col - 5, row - 4], [col + 5, row - 4], [col + 5, row + 4], [col - 5, row + 4]])
    model = _FakeModel([poly, np.array([[1.0, 1.0], [2.0, 2.0]])], [0.9, 0.8])  # 2nd has < 3 points
    dets = sd.SonarObjectDetector(model=model, device='cpu').detect(np.zeros((300, 551), np.uint8))

    assert len(dets) == 1 and dets[0].score == pytest.approx(0.9)
    x, y = g.pixel_to_sonar_xy(col, row)
    assert (dets[0].x_m, dets[0].y_m) == pytest.approx((float(x), float(y)), abs=0.1)
    assert dets[0].bbox_px == pytest.approx((col - 5, row - 4, col + 5, row + 4))
    (sent, kw), = model.calls
    assert sent.shape == (300, 551, 3)
    assert kw == dict(conf=0.5, iou=0.7, max_det=100, imgsz=576, device='cpu', verbose=False)


def test_imgsz_comes_from_the_checkpoint(sd):
    model = _FakeModel(None, [], imgsz=640)
    det = sd.SonarObjectDetector(model=model)
    det.detect(np.zeros((300, 551), np.uint8))
    assert model.calls[0][1]['imgsz'] == 640


def test_checkpoint_without_imgsz_or_with_many_classes_is_refused(sd):
    with pytest.raises(ValueError):
        sd.SonarObjectDetector(model=_FakeModel(None, [], imgsz=None))
    with pytest.raises(ValueError):
        sd.SonarObjectDetector(model=_FakeModel(None, [], names={0: 'a', 1: 'b'}))


def test_detector_no_masks_gives_empty_list(sd):
    assert sd.SonarObjectDetector(model=_FakeModel(None, [])).detect(np.zeros((300, 551), np.uint8)) == []


def test_missing_weights_file_is_refused_not_downloaded(sd, tmp_path):
    for bad in ('', None, str(tmp_path / 'nope.pt'), str(tmp_path)):
        with pytest.raises(FileNotFoundError):
            sd.SonarObjectDetector(weights=bad)


# ---- node wiring (static: rclpy is not importable everywhere, CONVENTIONS 2.8) ----------------

def _node_calls(attr):
    tree = ast.parse(NODE.read_text())
    return [n for n in ast.walk(tree) if isinstance(n, ast.Call)
            and isinstance(n.func, ast.Attribute) and n.func.attr == attr]


def test_node_has_exactly_one_input_and_no_ground_truth():
    assert len(_node_calls('create_subscription')) == 1
    text = NODE.read_text()
    for forbidden in ('odometry', 'Odometry', 'gt_', 'ground_truth', 'nav_msgs'):
        assert forbidden not in text


def test_node_parameters_and_yaml_agree(sd):
    yaml = pytest.importorskip('yaml')
    declared = {c.args[0].value for c in _node_calls('declare_parameter')}
    cfg = yaml.safe_load((ROOT / 'config' / 'sonar_object_detector.yaml').read_text())
    params = cfg['sonar_object_detector']['ros__parameters']
    assert set(params) == declared
    assert params['weights_path'] == ''  # no hidden default weights
    g = sd.DEFAULT_FAN
    assert (params['fan_rmax_m'], params['fan_rmin_m'], params['fan_half_fov_deg'],
            params['fan_out_width_px']) == (g.rmax_m, g.rmin_m, g.half_fov_deg, g.out_width_px)
    assert set(sd.FAN_PARAM_NAMES) <= declared


def test_inference_settings_are_not_parameters():
    declared = {c.args[0].value for c in _node_calls('declare_parameter')}
    assert not declared & {'conf', 'iou', 'max_det', 'imgsz', 'threshold', 'score_threshold'}


def test_node_exits_cleanly_on_external_shutdown():
    text = NODE.read_text()
    assert 'ExternalShutdownException' in text and 'if rclpy.ok():' in text


# ---- message building and launch (need ROS) --------------------------------------------------

@pytest.fixture
def node_mod(load_module):
    pytest.importorskip('rclpy')
    pytest.importorskip('vision_msgs')
    return load_module('stonefish_slam/nodes/sonar_object_detector_node.py', 'sonar_det_node_under_test')


def test_detection_array_carries_header_pixels_and_metres(sd, node_mod):
    pytest.importorskip('cv2')
    from std_msgs.msg import Header
    col, row = 150.0, 90.0
    dets = sd.detections_from_masks(
        [np.array([[col - 3, row - 2], [col + 3, row - 2], [col + 3, row + 2], [col - 3, row + 2]])], [0.77])
    header = Header()
    header.stamp.sec, header.stamp.nanosec, header.frame_id = 12, 345, 'fls2_fan_denoised'
    msg = node_mod.build_detection_array(header, dets)

    assert msg.header.stamp.sec == 12 and msg.header.frame_id == 'fls2_fan_denoised'
    d, = msg.detections
    assert d.header.stamp.nanosec == 345
    assert d.results[0].hypothesis.class_id == '0'
    assert d.results[0].hypothesis.score == pytest.approx(0.77)
    x, y = sd.DEFAULT_FAN.pixel_to_sonar_xy(col, row)
    assert d.results[0].pose.pose.position.x == pytest.approx(float(x), abs=0.1)
    assert d.results[0].pose.pose.position.y == pytest.approx(float(y), abs=0.1)
    assert (d.bbox.center.position.x, d.bbox.center.position.y) == pytest.approx((col, row))
    assert (d.bbox.size_x, d.bbox.size_y) == pytest.approx((6.0, 4.0))
    assert len(node_mod.build_detection_array(header, []).detections) == 0
    renamed = node_mod.build_detection_array(header, dets, frame_id='sonar')
    assert renamed.header.frame_id == 'sonar' and renamed.detections[0].header.frame_id == 'sonar'
    assert header.frame_id == 'fls2_fan_denoised'  # input header not modified


def test_image_to_array_accepts_only_the_fan_image(node_mod):
    from sensor_msgs.msg import Image
    msg = Image()
    msg.encoding, msg.height, msg.width, msg.step = 'mono8', 300, 551, 551
    msg.data = bytes(range(256)) * (300 * 551 // 256) + bytes(300 * 551 % 256)
    arr = node_mod.image_to_array(msg, (300, 551))
    assert arr.shape == (300, 551) and arr[0, 5] == 5
    with pytest.raises(ValueError):
        node_mod.image_to_array(msg, (200, 551))      # KNU fan parameters say another size
    msg.encoding = 'rgb8'
    with pytest.raises(ValueError):
        node_mod.image_to_array(msg, (300, 551))


def test_launch_string_arguments_stay_strings(load_module):
    """`device:=0` must reach the node as the string '0', not the integer 0 (node start failure)."""
    pytest.importorskip('launch_ros')
    from launch import LaunchContext
    mod = load_module('launch/sonar_object_detector.launch.py', 'sonar_det_launch_under_test')
    ctx = LaunchContext()
    ctx.launch_configurations.update(
        weights_path='/w/best.pt', image_topic='/knu/x', device='0', debug_image_topic='',
        output_frame_id='', knu_params_file='', use_sim_time='false')
    params = mod.build_node_parameters(ctx)
    assert params['device'].evaluate(ctx) == '0'
    assert isinstance(params['device'].evaluate(ctx), str)
    assert params['use_sim_time'].evaluate(ctx) is False
    ld = mod.generate_launch_description()
    declared = {e.name for e in ld.entities if hasattr(e, 'name') and hasattr(e, 'default_value')}
    assert {'weights_path', 'device', 'knu_params_file', 'output_frame_id'} <= declared


# ---- real weights, CPU -----------------------------------------------------------------------

WEIGHTS = os.environ.get('SONAR_DETECTOR_WEIGHTS', '')
FRAMES = os.environ.get('SONAR_DETECTOR_FRAMES', '')


@pytest.mark.skipif(not (WEIGHTS and Path(WEIGHTS).is_file() and FRAMES and any(Path(FRAMES).glob('*.png'))),
                    reason='SONAR_DETECTOR_WEIGHTS (v2 best.pt) and SONAR_DETECTOR_FRAMES (fan PNGs) not available')
def test_real_weights_match_ultralytics_path_prediction(sd):
    cv2 = pytest.importorskip('cv2')
    ultralytics = pytest.importorskip('ultralytics')
    paths = sorted(Path(FRAMES).glob('*.png'))
    det = sd.SonarObjectDetector(WEIGHTS, device='cpu')
    assert det.imgsz == 576  # the v2 checkpoint's training size (recog-plan 13.5)
    ref = ultralytics.YOLO(WEIGHTS)
    n_found = 0
    for p in paths:
        img = cv2.imread(str(p), cv2.IMREAD_GRAYSCALE)
        mine = det.detect(img)
        r = ref.predict(str(p), conf=0.5, iou=0.7, max_det=100, imgsz=576, device='cpu', verbose=False)[0]
        ref_polys = [xy for xy in (r.masks.xy if r.masks is not None else []) if len(xy) >= 3]
        assert len(mine) == len(ref_polys), p.name
        for m, xy in zip(mine, ref_polys):
            assert np.allclose(m.polygon_px, xy, atol=1e-3), p.name
        n_found += len(mine)
    assert n_found > 0, 'recorded frames contain detections; none found -> wrong weights or input'


def test_launch_reads_the_fan_geometry_from_the_knu_yaml(sd, load_module, tmp_path):
    pytest.importorskip('launch_ros')
    yaml = pytest.importorskip('yaml')
    mod = load_module('launch/sonar_object_detector.launch.py', 'sonar_det_launch_yaml_under_test')
    assert tuple(mod.FAN_PARAM_NAMES) == tuple(sd.FAN_PARAM_NAMES)
    p = tmp_path / 'knu.yaml'
    p.write_text('knu:\n  ros__parameters:\n    fan_rmax_m: 30.0\n    fan_rmin_m: 1.0\n'
                 '    fan_half_fov_deg: 60.0\n    fan_out_width_px: 256\n')
    assert mod.fan_params_from_knu_yaml(p) == dict(
        fan_rmax_m=30.0, fan_rmin_m=1.0, fan_half_fov_deg=60.0, fan_out_width_px=256)
    p.write_text('knu:\n  ros__parameters:\n    fan_rmax_m: 30.0\n')
    with pytest.raises(KeyError):
        mod.fan_params_from_knu_yaml(p)
    p.write_text('other:\n  ros__parameters:\n    fan_rmax_m: 30.0\n')
    with pytest.raises(KeyError):
        mod.fan_params_from_knu_yaml(p)


def test_launch_does_not_import_the_core_package():
    text = (ROOT / 'launch' / 'sonar_object_detector.launch.py').read_text()
    assert 'stonefish_slam.core' not in text


def test_node_has_no_stamp_gap_counter():
    assert 'StampGap' not in NODE.read_text() and 'dropped_by_stamp_gap' not in NODE.read_text()
