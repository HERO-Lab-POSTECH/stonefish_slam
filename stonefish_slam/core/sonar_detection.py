"""Sonar object detection on the KNU fan image -- ROS-free pieces.

The detector node (`nodes/sonar_object_detector_node.py`) only moves messages;
everything that decides something lives here so it can be tested without ROS or
a GPU. The model is the YOLO11n-seg "v2" single-class network of
`02_krit/.../tracks/recog-plan.md` 13-16, run on the denoised fan image that the
KNU node `realtime_slam_cpp` publishes (`~/image/fls2_fan_denoised`). This package
does no denoising, ROI selection or keyframe selection of its own.

Constants below are not tunables. Inference settings are those pre-registered in
recog-plan 13.5 (judgement: conf 0.5, iou 0.7, max_det 100, imgsz 576); the fan
geometry is what recog-plan 12.3 measured on KNU's output. Changing either one
makes the 94-96 % judgement numbers of 14/16 stop applying to the node.
"""
from dataclasses import dataclass

import numpy as np

# --- recog-plan 13.5 inference settings (judgement run: predict_dets.py) --------------------
IMGSZ = 576
CONF = 0.5
IOU = 0.7
MAX_DET = 100

# --- KNU fan image geometry (recog-plan 12.3, measured on one frame, corr 0.988) -------------
# fan_out_width_px 300 spans 0.5..40 m on the vertical axis: 299 / (40 - 0.5) = 7.570 px/m.
# The sonar origin (range 0) lies below the image, centre column 275, row ~302.8.
#   col = 275 - r*sin(b) * s        row = 299 - (r*cos(b) - 0.5) * s
FAN_ROWS = 300
FAN_COLS = 551
FAN_ORIGIN_COL = 275.0
FAN_BOTTOM_ROW = 299.0
FAN_RANGE_MIN_M = 0.5
FAN_PX_PER_M = 299.0 / (40.0 - FAN_RANGE_MIN_M)


@dataclass(frozen=True)
class SonarDetection:
    """One detection in fan-image pixels and in sonar-frame metres.

    `x_m`/`y_m` are the mask centroid in the sonar beam plane: x forward,
    y = r*sin(bearing) with the bearing sign of `core/semantic.py` (it grows with
    the polar-image column; same sign as the `feature_extraction` points).
    """
    score: float
    bbox_px: tuple      # (x1, y1, x2, y2) in fan-image pixels, x = column, y = row
    centroid_px: tuple  # (col, row)
    x_m: float
    y_m: float
    polygon_px: np.ndarray  # (N, 2) mask outline, (col, row)


def fan_pixel_to_sonar_xy(col, row):
    """Fan-image pixel -> (x forward, y lateral) in metres in the sonar beam plane.

    Inverse of the 12.3 formula. Works on scalars or arrays. The result is a
    slant (beam-plane) coordinate, not a ground-plane one: the sonar looks 30 deg
    down and the fan image has no elevation information.
    """
    col = np.asarray(col, dtype=np.float64)
    row = np.asarray(row, dtype=np.float64)
    x = (FAN_BOTTOM_ROW - row) / FAN_PX_PER_M + FAN_RANGE_MIN_M
    y = (FAN_ORIGIN_COL - col) / FAN_PX_PER_M
    return x, y


def polygon_centroid(xy):
    """Area centroid (col, row) of a polygon; vertex mean when the area is ~0."""
    p = np.asarray(xy, dtype=np.float64)
    x, y = p[:, 0], p[:, 1]
    x1, y1 = np.roll(x, -1), np.roll(y, -1)
    cross = x * y1 - x1 * y
    area2 = cross.sum()
    if abs(area2) < 1e-9:
        return float(x.mean()), float(y.mean())
    return (float(((x + x1) * cross).sum() / (3.0 * area2)),
            float(((y + y1) * cross).sum() / (3.0 * area2)))


def to_model_input(img):
    """mono8 (300, 551) -> (300, 551, 3) uint8, the same array `cv2.imread` gives for
    the gray PNGs the model was trained and judged on (three identical channels)."""
    img = np.asarray(img)
    if img.dtype != np.uint8 or img.shape != (FAN_ROWS, FAN_COLS):
        raise ValueError(
            f"fan image must be uint8 {FAN_ROWS}x{FAN_COLS}, got {img.dtype} {img.shape}")
    return np.ascontiguousarray(np.repeat(img[:, :, None], 3, axis=2))


def detections_from_masks(polygons, scores):
    """Mask outlines + confidences -> `SonarDetection` list (outlines with < 3 points are dropped,
    as in the judgement script)."""
    out = []
    for xy, score in zip(polygons, scores):
        xy = np.asarray(xy, dtype=np.float64)
        if len(xy) < 3:
            continue
        cx, cy = polygon_centroid(xy)
        x_m, y_m = fan_pixel_to_sonar_xy(cx, cy)
        out.append(SonarDetection(
            score=float(score),
            bbox_px=(float(xy[:, 0].min()), float(xy[:, 1].min()),
                     float(xy[:, 0].max()), float(xy[:, 1].max())),
            centroid_px=(cx, cy), x_m=float(x_m), y_m=float(y_m), polygon_px=xy))
    return out


class SonarObjectDetector:
    """Wraps the segmentation model. `model` is anything with ultralytics' `predict`
    (the only thing a test replaces); with `model=None` it loads `weights` through
    ultralytics, imported lazily so the module imports without it."""

    def __init__(self, weights=None, device='cpu', model=None):
        if model is None:
            if not weights:
                raise ValueError('weights path is required')
            from ultralytics import YOLO  # lazy: heavy, absent in most test envs
            model = YOLO(str(weights))
        self._model = model
        self._device = device

    def detect(self, img):
        """Run the model on one fan image (uint8 300x551); returns `SonarDetection` list."""
        result = self._model.predict(
            to_model_input(img), conf=CONF, iou=IOU, max_det=MAX_DET, imgsz=IMGSZ,
            device=self._device, verbose=False)[0]
        if result.masks is None:
            return []
        return detections_from_masks(list(result.masks.xy), result.boxes.conf.tolist())
