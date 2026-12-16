"""Sonar object detection on the KNU fan image -- ROS-free pieces.

The detector node (`nodes/sonar_object_detector_node.py`) only moves messages;
everything that decides something lives here so it can be tested without ROS or
a GPU. The model is the YOLO11n-seg "v2" single-class network of
`02_krit/.../tracks/recog-plan.md` 13-16, run on the denoised fan image that the
KNU node `realtime_slam_cpp` publishes (`~/image/fls2_fan_denoised`). This package
does no denoising, ROI selection or keyframe selection of its own.

Sign convention of the positions this module produces: x forward, **+y toward
starboard (vehicle FRD), opposite of REP-103**, i.e. y = r*sin(bearing) with the
bearing of `core/semantic.py` (it grows with the polar-image column). It is the
sign of the `feature_extraction` points, not that of a REP-103 frame.

`CONF`/`IOU`/`MAX_DET` are not tunables: they are the settings pre-registered in
recog-plan 13.5 (judgement: conf 0.5, iou 0.7, max_det 100). Changing them makes
the 94-96 % judgement numbers of 14/16 stop applying to the node. The inference
size is not a constant here: it is read from the checkpoint's training arguments.
"""
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np

# --- recog-plan 13.5 inference settings (judgement run: predict_dets.py) --------------------
CONF = 0.5
IOU = 0.7
MAX_DET = 100

# KNU parameter names (same names as in the KNU yaml, `knu.ros__parameters`).
FAN_PARAM_NAMES = ('fan_rmax_m', 'fan_rmin_m', 'fan_half_fov_deg', 'fan_out_width_px')


@dataclass(frozen=True)
class FanGeometry:
    """Geometry of the KNU fan image, computed from the four KNU parameters.

    Mirrors `TwoSonarFrontend::get_fan_remap` + `raw_to_fan` of
    `KNU_two_sonar_localization.cpp` (remap onto a 2-D grid, rotate 90 deg CCW, flip
    left-right). Defaults are the values of the KNU config used for the judgement
    (`fan_rmax_m 40`, `fan_rmin_m 0.5`, `fan_half_fov_deg 65`, `fan_out_width_px 300`).

    Attributes:
        rmax_m (float): Maximum range of the fan in metres.
        rmin_m (float): Minimum range in metres.
        half_fov_deg (float): Half of the horizontal field of view in degrees.
        out_width_px (int): KNU `fan_out_width_px`; becomes the image height after rotation.
    """
    rmax_m: float = 40.0
    rmin_m: float = 0.5
    half_fov_deg: float = 65.0
    out_width_px: int = 300

    def __post_init__(self):
        if not (self.rmax_m > self.rmin_m >= 0.0 and 0.0 < self.half_fov_deg < 90.0
                and self.out_width_px >= 8):
            raise ValueError(f'invalid fan geometry: {self}')

    @property
    def _y_extent_m(self):
        return self.rmax_m * math.sin(math.radians(self.half_fov_deg))

    @property
    def shape(self):
        """tuple: (rows, cols) of the published fan image (KNU: round-half-away of out_h)."""
        cols = max(int(math.floor(
            self.out_width_px * 2.0 * self._y_extent_m / (self.rmax_m - self.rmin_m) + 0.5)), 8)
        return self.out_width_px, cols

    @property
    def px_per_m_range(self):
        """float: pixels per metre along the range (row) axis."""
        return (self.shape[0] - 1) / (self.rmax_m - self.rmin_m)

    @property
    def px_per_m_cross(self):
        """float: pixels per metre along the cross-range (column) axis; differs from range."""
        return (self.shape[1] - 1) / (2.0 * self._y_extent_m)

    @property
    def origin_col(self):
        """float: column of the sonar axis (range 0 lies below the bottom row)."""
        return (self.shape[1] - 1) / 2.0

    def pixel_to_sonar_xy(self, col, row):
        """Fan-image pixel -> (x forward, y starboard) in metres in the sonar beam plane.

        A slant (beam-plane) coordinate, not a ground-plane one: the sonar looks down and
        the fan image carries no elevation. Works on scalars or arrays.

        Args:
            col: Pixel column(s).
            row: Pixel row(s).

        Returns:
            tuple: (x, y) in metres, same shape as the inputs.
        """
        col = np.asarray(col, dtype=np.float64)
        row = np.asarray(row, dtype=np.float64)
        x = self.rmin_m + (self.shape[0] - 1 - row) / self.px_per_m_range
        y = (self.origin_col - col) / self.px_per_m_cross
        return x, y


DEFAULT_FAN = FanGeometry()


@dataclass(frozen=True, eq=False)
class SonarDetection:
    """One detection in fan-image pixels and in sonar-frame metres.

    Compared by identity (`eq=False`): `polygon_px` is an ndarray, which has no
    scalar `==`.

    Attributes:
        score (float): Model confidence.
        bbox_px (tuple): (x1, y1, x2, y2) in fan-image pixels, x = column, y = row.
        centroid_px (tuple): (col, row) of the filled-mask centroid.
        x_m (float): Forward position in metres, beam plane.
        y_m (float): Starboard position in metres (+y = FRD right, not REP-103).
        polygon_px (np.ndarray): (N, 2) mask outline, (col, row).
    """
    score: float
    bbox_px: tuple
    centroid_px: tuple
    x_m: float
    y_m: float
    polygon_px: np.ndarray


def mask_centroid(xy, shape):
    """Centroid (col, row) of the filled polygon, from the moments of the rasterized mask.

    The outline ultralytics returns for a mask with several parts is one polygon with
    connecting segments, whose signed-area centroid can jump far outside the mask; the
    pixel mean of the filled mask cannot. Falls back to the vertex mean when the filled
    mask is empty.

    Args:
        xy: (N, 2) outline, (col, row).
        shape: (rows, cols) of the image the outline lives in.

    Returns:
        tuple: (col, row).
    """
    import cv2  # package dependency (python3-opencv); lazy so the module imports without it
    p = np.asarray(xy, dtype=np.float64)
    canvas = np.zeros(shape, np.uint8)
    cv2.fillPoly(canvas, [np.round(p).astype(np.int32)], 1)
    rows, cols = np.nonzero(canvas)
    if len(rows) == 0:
        return float(p[:, 0].mean()), float(p[:, 1].mean())
    return float(cols.mean()), float(rows.mean())


def to_model_input(img, shape=DEFAULT_FAN.shape):
    """mono8 fan image -> (rows, cols, 3) uint8, three identical channels.

    The same array `cv2.imread` gives for the gray PNGs the model was trained and judged on.

    Args:
        img: (rows, cols) uint8 image.
        shape: Expected (rows, cols); anything else is refused, never resized.

    Returns:
        np.ndarray: Contiguous (rows, cols, 3) uint8.

    Raises:
        ValueError: When dtype or shape differ from the expected fan image.
    """
    img = np.asarray(img)
    if img.dtype != np.uint8 or img.shape != tuple(shape):
        raise ValueError(f'fan image must be uint8 {tuple(shape)}, got {img.dtype} {img.shape}')
    return np.ascontiguousarray(np.repeat(img[:, :, None], 3, axis=2))


def detections_from_masks(polygons, scores, geometry=DEFAULT_FAN):
    """Mask outlines + confidences -> `SonarDetection` list.

    Outlines with fewer than 3 points are dropped, as in the judgement script.

    Args:
        polygons: Iterable of (N, 2) outlines in fan-image pixels (col, row).
        scores: Iterable of confidences, same length.
        geometry: Fan geometry of the image.

    Returns:
        list: `SonarDetection` items.
    """
    out = []
    for xy, score in zip(polygons, scores):
        xy = np.asarray(xy, dtype=np.float64)
        if len(xy) < 3:
            continue
        cx, cy = mask_centroid(xy, geometry.shape)
        x_m, y_m = geometry.pixel_to_sonar_xy(cx, cy)
        out.append(SonarDetection(
            score=float(score),
            bbox_px=(float(xy[:, 0].min()), float(xy[:, 1].min()),
                     float(xy[:, 0].max()), float(xy[:, 1].max())),
            centroid_px=(cx, cy), x_m=float(x_m), y_m=float(y_m), polygon_px=xy))
    return out


def fan_params_from_knu_yaml(path):
    """The four KNU fan parameters from a KNU params file (`knu.ros__parameters`).

    Args:
        path: KNU yaml, the file `realtime_slam_cpp` is started with.

    Returns:
        dict: `FAN_PARAM_NAMES` -> value (floats, `fan_out_width_px` int).

    Raises:
        KeyError: When one of the four is missing (no silent default).
    """
    import yaml
    with open(path) as fh:
        section = yaml.safe_load(fh)['knu']['ros__parameters']
    out = {k: float(section[k]) for k in FAN_PARAM_NAMES}
    out['fan_out_width_px'] = int(out['fan_out_width_px'])
    return out


class StampGapCounter:
    """Counts frames that never arrived, from gaps in the header stamps.

    The frame period is the most frequent positive stamp step so far (steps are kept in a
    1 ms histogram, so a gap seen before the period was known is still counted once it is);
    a step of k periods means k-1 frames missing. No threshold: the count is the rounded
    ratio. Frames lost before the first received one leave no gap and are not counted.
    """

    def __init__(self):
        self._last_ns = None
        self._steps_ms = {}  # step in ms -> how many times seen

    def update(self, stamp_ns):
        """Register one received frame.

        Args:
            stamp_ns (int): Header stamp in nanoseconds.
        """
        if self._last_ns is not None and stamp_ns > self._last_ns:
            step_ms = max(1, int(round((stamp_ns - self._last_ns) / 1e6)))
            self._steps_ms[step_ms] = self._steps_ms.get(step_ms, 0) + 1
        # a step <= 0 is a replayed / looped stream: no period information, nothing counted
        self._last_ns = stamp_ns

    @property
    def missed(self):
        """int: Frames inferred missing so far."""
        if not self._steps_ms:
            return 0
        period = min(self._steps_ms, key=lambda s: (-self._steps_ms[s], s))  # most frequent step
        return sum(n * max(0, int(round(step / period)) - 1) for step, n in self._steps_ms.items())


def _checkpoint_imgsz(model):
    """Inference size from the checkpoint's own training arguments; ValueError when absent."""
    train_args = (getattr(model, 'ckpt', None) or {}).get('train_args') or {}
    imgsz = train_args.get('imgsz')
    if isinstance(imgsz, (list, tuple)):
        imgsz = imgsz[0]
    if not imgsz:
        raise ValueError("checkpoint has no train_args['imgsz']; refusing to guess the inference size")
    return int(imgsz)


class SonarObjectDetector:
    """Wraps the segmentation model.

    `model` is anything with ultralytics' `predict`, `names` and `ckpt` (the only thing a
    test replaces); with `model=None` the weights file is loaded through ultralytics,
    imported lazily so the module imports without it.
    """

    def __init__(self, weights=None, device='cpu', model=None, geometry=DEFAULT_FAN):
        """Load and check the model.

        Args:
            weights: Path of the checkpoint; must be an existing file (a missing file would
                make ultralytics look for a download).
            device (str): 'cpu' or a CUDA index.
            model: Injected model (tests); skips loading.
            geometry (FanGeometry): Geometry of the images that will be passed in.

        Raises:
            FileNotFoundError: `weights` is not a file.
            ValueError: Not a single-class model, or no inference size in the checkpoint.
        """
        if model is None:
            if not weights or not Path(weights).is_file():
                raise FileNotFoundError(f'weights file not found: {weights!r}')
            from ultralytics import YOLO  # lazy: heavy, absent in most test envs
            model = YOLO(str(weights))
        if len(model.names) != 1:
            raise ValueError(f'expected a single-class model, got {len(model.names)} classes')
        self.imgsz = _checkpoint_imgsz(model)
        self._model = model
        self._device = device
        self.geometry = geometry

    def detect(self, img):
        """Run the model on one fan image.

        Args:
            img: (rows, cols) uint8 fan image of `self.geometry.shape`.

        Returns:
            list: `SonarDetection` items.
        """
        result = self._model.predict(
            to_model_input(img, self.geometry.shape), conf=CONF, iou=IOU, max_det=MAX_DET,
            imgsz=self.imgsz, device=self._device, verbose=False)[0]
        if result.masks is None:
            return []
        return detections_from_masks(
            list(result.masks.xy), result.boxes.conf.tolist(), self.geometry)
