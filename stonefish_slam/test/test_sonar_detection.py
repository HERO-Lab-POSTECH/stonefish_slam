"""Sonar object detector: geometry, pre/post-processing, inference settings, node wiring.

Layers (none needs a GPU):
  - pure functions of `core/sonar_detection.py` on a tiny synthetic image;
  - the model call replaced by a fake `predict` at the ultralytics boundary only;
  - static check of the node (one subscription, no ground truth, declared parameters);
  - message building (needs rclpy + vision_msgs; skipped where they are absent);
  - real weights on CPU: runs only when SONAR_DETECTOR_WEIGHTS points at the v2 best.pt
    (skipped, and reported as skipped, when it does not) and compares the node path with
    ultralytics' own path-based prediction used for the recog-plan 13.5 judgement.
"""
import ast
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


def _fan_pixel(sd, r, bearing_deg):
    """recog-plan 12.3 forward formula: range/bearing -> fan pixel (col, row)."""
    b = np.radians(bearing_deg)
    s = sd.FAN_PX_PER_M
    return (sd.FAN_ORIGIN_COL - r * np.sin(b) * s,
            sd.FAN_BOTTOM_ROW - (r * np.cos(b) - sd.FAN_RANGE_MIN_M) * s)


def test_inference_settings_are_the_preregistered_ones(sd):
    assert (sd.CONF, sd.IOU, sd.MAX_DET, sd.IMGSZ) == (0.5, 0.7, 100, 576)


def test_fan_pixel_inverts_the_measured_formula(sd):
    for r, b in [(0.5, 0.0), (5.0, 30.0), (12.3, -45.0), (40.0, 0.0), (20.0, 65.0)]:
        col, row = _fan_pixel(sd, r, b)
        x, y = sd.fan_pixel_to_sonar_xy(col, row)
        assert x == pytest.approx(r * np.cos(np.radians(b)), abs=1e-9)
        assert y == pytest.approx(r * np.sin(np.radians(b)), abs=1e-9)


def test_fan_constants_cover_the_image(sd):
    # bottom row = 0.5 m, top row = 40 m, and the +-65 deg edge at 40 m lands on the image side
    x_bottom, _ = sd.fan_pixel_to_sonar_xy(275, sd.FAN_ROWS - 1)
    x_top, _ = sd.fan_pixel_to_sonar_xy(275, 0)
    assert x_bottom == pytest.approx(0.5) and x_top == pytest.approx(40.0)
    for b, edge in [(65.0, 0.0), (-65.0, sd.FAN_COLS - 1.0)]:
        col, _ = _fan_pixel(sd, 40.0, b)
        assert col == pytest.approx(edge, abs=1.0)


def test_polygon_centroid(sd):
    square = [(10, 20), (30, 20), (30, 40), (10, 40)]
    assert sd.polygon_centroid(square) == pytest.approx((20.0, 30.0))
    assert sd.polygon_centroid(square[::-1]) == pytest.approx((20.0, 30.0))
    assert sd.polygon_centroid([(1, 1), (3, 3), (5, 5)]) == pytest.approx((3.0, 3.0))  # zero area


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

    def __init__(self, polygons, scores):
        self.polygons, self.scores, self.calls = polygons, scores, []

    def predict(self, img, **kw):
        self.calls.append((img, kw))
        masks = SimpleNamespace(xy=self.polygons) if self.polygons is not None else None
        boxes = SimpleNamespace(conf=SimpleNamespace(tolist=lambda: list(self.scores)))
        return [SimpleNamespace(masks=masks, boxes=boxes)]


def test_detector_postprocessing_and_call_arguments(sd):
    col, row = _fan_pixel(sd, 10.0, 20.0)
    poly = np.array([[col - 5, row - 4], [col + 5, row - 4], [col + 5, row + 4], [col - 5, row + 4]])
    model = _FakeModel([poly, np.array([[1.0, 1.0], [2.0, 2.0]])], [0.9, 0.8])  # 2nd has < 3 points
    img = np.zeros((300, 551), np.uint8)
    dets = sd.SonarObjectDetector(model=model, device='cpu').detect(img)

    assert len(dets) == 1 and dets[0].score == pytest.approx(0.9)
    assert dets[0].x_m == pytest.approx(10.0 * np.cos(np.radians(20.0)), abs=1e-6)
    assert dets[0].y_m == pytest.approx(10.0 * np.sin(np.radians(20.0)), abs=1e-6)
    assert dets[0].bbox_px == pytest.approx((col - 5, row - 4, col + 5, row + 4))

    (sent, kw), = model.calls
    assert sent.shape == (300, 551, 3)
    assert kw == dict(conf=0.5, iou=0.7, max_det=100, imgsz=576, device='cpu', verbose=False)


def test_detector_no_masks_gives_empty_list(sd):
    assert sd.SonarObjectDetector(model=_FakeModel(None, [])).detect(np.zeros((300, 551), np.uint8)) == []


def test_detector_needs_weights_when_no_model(sd):
    with pytest.raises(ValueError):
        sd.SonarObjectDetector(weights='')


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


def test_node_parameters_and_yaml_agree():
    yaml = pytest.importorskip('yaml')
    declared = {c.args[0].value: ast.literal_eval(c.args[1]) for c in _node_calls('declare_parameter')}
    cfg = yaml.safe_load((ROOT / 'config' / 'sonar_object_detector.yaml').read_text())
    assert cfg['sonar_object_detector']['ros__parameters'] == declared
    assert declared['weights_path'] == ''  # no hidden default weights


def test_inference_settings_are_not_parameters():
    declared = {c.args[0].value for c in _node_calls('declare_parameter')}
    assert not declared & {'conf', 'iou', 'max_det', 'imgsz', 'threshold', 'score_threshold'}


# ---- message building (needs ROS) ------------------------------------------------------------

@pytest.fixture
def node_mod(load_module):
    pytest.importorskip('rclpy')
    pytest.importorskip('vision_msgs')
    return load_module('stonefish_slam/nodes/sonar_object_detector_node.py', 'sonar_det_node_under_test')


def test_detection_array_carries_header_pixels_and_metres(sd, node_mod):
    from std_msgs.msg import Header
    col, row = _fan_pixel(sd, 8.0, -10.0)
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
    assert d.results[0].pose.pose.position.x == pytest.approx(8.0 * np.cos(np.radians(-10.0)), abs=1e-6)
    assert d.results[0].pose.pose.position.y == pytest.approx(8.0 * np.sin(np.radians(-10.0)), abs=1e-6)
    assert (d.bbox.center.position.x, d.bbox.center.position.y) == pytest.approx((col, row))
    assert (d.bbox.size_x, d.bbox.size_y) == pytest.approx((6.0, 4.0))
    assert len(node_mod.build_detection_array(header, []).detections) == 0


def test_image_to_array_accepts_only_the_fan_image(node_mod):
    from sensor_msgs.msg import Image
    msg = Image()
    msg.encoding, msg.height, msg.width, msg.step = 'mono8', 300, 551, 551
    msg.data = bytes(range(256)) * (300 * 551 // 256) + bytes(300 * 551 % 256)
    arr = node_mod.image_to_array(msg)
    assert arr.shape == (300, 551) and arr[0, 5] == 5
    msg.encoding = 'rgb8'
    with pytest.raises(ValueError):
        node_mod.image_to_array(msg)
    msg.encoding, msg.width = 'mono8', 550
    with pytest.raises(ValueError):
        node_mod.image_to_array(msg)


# ---- real weights, CPU -----------------------------------------------------------------------

WEIGHTS = os.environ.get('SONAR_DETECTOR_WEIGHTS', '')
FRAMES = os.environ.get('SONAR_DETECTOR_FRAMES', '')


@pytest.mark.skipif(not (WEIGHTS and Path(WEIGHTS).is_file()),
                    reason='SONAR_DETECTOR_WEIGHTS (v2 best.pt) not available')
def test_real_weights_match_ultralytics_path_prediction(sd, tmp_path):
    cv2 = pytest.importorskip('cv2')
    ultralytics = pytest.importorskip('ultralytics')
    paths = sorted(Path(FRAMES).glob('*.png')) if FRAMES else []
    if not paths:  # no recorded frames: noisy synthetic fan, only checks the two paths agree
        rng = np.random.default_rng(1)
        synth = (rng.gamma(2.0, 20.0, (300, 551))).clip(0, 255).astype(np.uint8)
        synth[140:160, 250:290] = 255
        cv2.imwrite(str(tmp_path / 'synthetic.png'), synth)
        paths = [tmp_path / 'synthetic.png']
    det = sd.SonarObjectDetector(WEIGHTS, device='cpu')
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
    if FRAMES:
        assert n_found > 0, 'recorded frames contain detections; none found -> wrong weights or input'
