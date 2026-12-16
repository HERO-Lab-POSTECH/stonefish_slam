#!/usr/bin/env python3
"""Sonar object detector node -- KNU denoised fan image -> vision_msgs/Detection2DArray.

Subscribes to the image the KNU node publishes (default `/knu/image/fls2_fan_denoised`,
mono8, size computed from the KNU fan parameters), runs the v2 YOLO11n-seg model
(`core/sonar_detection.py`) and publishes one `Detection2DArray` per input image (empty
when nothing is found), header copied from the image (`output_frame_id` overrides the
frame id). Each `Detection2D` carries the score, the bounding box in fan-image pixels and,
in `results[0].pose.pose.position`, the mask centroid in metres in the sonar beam plane:
x forward, **+y toward starboard (vehicle FRD), opposite of REP-103** -- the sign of the
`feature_extraction` points. Nothing else is subscribed: no ground truth, no pose.

The four `fan_*` parameters carry the names and values of the KNU node's parameters; they
must equal KNU's, or the metres are wrong while detections keep coming (the launch file can
read them from the KNU yaml).

Not consumable by `slam_node`'s `semantic` path as is: that path expects boxes on the polar
image, these are on the fan image.

Usage:
    ros2 launch stonefish_slam sonar_object_detector.launch.py weights_path:=/path/best.pt
"""
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Pose
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Header
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from stonefish_slam.core.sonar_detection import (
    DEFAULT_FAN, FanGeometry, SonarObjectDetector)

SINGLE_CLASS_ID = '0'  # the v2 model is single-class ("known object", recog-plan 13.5)


def image_to_array(msg, shape):
    """mono8 `Image` -> (H, W) uint8 view without cv_bridge.

    Args:
        msg (sensor_msgs.msg.Image): Incoming image.
        shape (tuple): Expected (rows, cols) of the KNU fan image.

    Returns:
        np.ndarray: The pixel view.

    Raises:
        ValueError: When it is not the KNU fan image the geometry assumes (never resized:
            that would silently skew the metres).
    """
    if msg.encoding != 'mono8' or (msg.height, msg.width) != tuple(shape):
        raise ValueError(
            f'expected mono8 {shape[0]}x{shape[1]} KNU fan image, got {msg.encoding} '
            f'{msg.height}x{msg.width}')
    return np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width]


def build_detection_array(header, detections, frame_id=''):
    """`SonarDetection` list -> Detection2DArray with the header on the array and every item.

    Args:
        header (std_msgs.msg.Header): Header of the input image.
        detections (list): `SonarDetection` items.
        frame_id (str): Replaces the header's frame id when non-empty.

    Returns:
        vision_msgs.msg.Detection2DArray: One message; `pose.position` is (x forward,
        y starboard) in metres, z 0.
    """
    out_header = Header(stamp=header.stamp, frame_id=frame_id or header.frame_id)
    out = Detection2DArray()
    out.header = out_header
    for d in detections:
        det = Detection2D()
        det.header = out_header
        hyp = ObjectHypothesisWithPose()
        hyp.hypothesis.class_id = SINGLE_CLASS_ID
        hyp.hypothesis.score = d.score
        hyp.pose.pose = Pose()
        hyp.pose.pose.position.x = d.x_m
        hyp.pose.pose.position.y = d.y_m
        hyp.pose.pose.orientation.w = 1.0
        det.results = [hyp]
        x1, y1, x2, y2 = d.bbox_px
        det.bbox.center.position.x = (x1 + x2) / 2.0
        det.bbox.center.position.y = (y1 + y2) / 2.0
        det.bbox.size_x = x2 - x1
        det.bbox.size_y = y2 - y1
        out.detections.append(det)
    return out


def overlay_image(header, img, detections):
    """bgr8 debug `Image`: the fan image with each mask outline drawn.

    Args:
        header (std_msgs.msg.Header): Header to copy.
        img (np.ndarray): The mono8 fan image.
        detections (list): `SonarDetection` items.

    Returns:
        sensor_msgs.msg.Image: bgr8 image.
    """
    import cv2
    canvas = cv2.cvtColor(np.ascontiguousarray(img), cv2.COLOR_GRAY2BGR)
    for d in detections:
        cv2.polylines(canvas, [np.round(d.polygon_px).astype(np.int32)], True, (0, 255, 0), 1)
    msg = Image()
    msg.header = header
    msg.height, msg.width = canvas.shape[:2]
    msg.encoding = 'bgr8'
    msg.step = msg.width * 3
    msg.data = canvas.tobytes()
    return msg


class SonarObjectDetectorNode(Node):
    """Image in, detections out; all decisions are in `core/sonar_detection.py`."""

    def __init__(self):
        super().__init__('sonar_object_detector')
        self.declare_parameter('image_topic', '/knu/image/fls2_fan_denoised')
        self.declare_parameter('detections_topic', '/sonar_object_detector/detections')
        self.declare_parameter('debug_image_topic', '')  # '' = no overlay image
        self.declare_parameter('output_frame_id', '')    # '' = copy the image header's frame id
        self.declare_parameter('weights_path', '')
        self.declare_parameter('device', 'cpu')
        # Same names and values as the KNU node's parameters (fan geometry of its output image).
        self.declare_parameter('fan_rmax_m', DEFAULT_FAN.rmax_m)
        self.declare_parameter('fan_rmin_m', DEFAULT_FAN.rmin_m)
        self.declare_parameter('fan_half_fov_deg', DEFAULT_FAN.half_fov_deg)
        self.declare_parameter('fan_out_width_px', DEFAULT_FAN.out_width_px)

        weights = self.get_parameter('weights_path').value
        if not weights:
            raise RuntimeError("parameter 'weights_path' is required (v2 best.pt)")
        self.geometry = FanGeometry(
            self.get_parameter('fan_rmax_m').value, self.get_parameter('fan_rmin_m').value,
            self.get_parameter('fan_half_fov_deg').value,
            self.get_parameter('fan_out_width_px').value)
        self.detector = SonarObjectDetector(
            weights, self.get_parameter('device').value, geometry=self.geometry)
        self.frame_id = self.get_parameter('output_frame_id').value

        # KEEP_LAST 1: a frame older than the one being processed is worthless to a live
        # consumer; BEST_EFFORT connects to the KNU publisher (QoS 5, reliable) as well.
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(Image, self.get_parameter('image_topic').value,
                                 self.image_callback, qos)
        self.pub = self.create_publisher(
            Detection2DArray, self.get_parameter('detections_topic').value, 10)
        debug_topic = self.get_parameter('debug_image_topic').value
        self.debug_pub = self.create_publisher(Image, debug_topic, 1) if debug_topic else None

        self._stat_t = time.monotonic()
        self._stat_in = 0
        self.n_in = self.n_out = self.n_bad = self.n_det = 0
        self.infer_s = 0.0
        self.create_timer(10.0, self._log_stats)
        self.get_logger().info(
            f'sonar_object_detector ready: {weights} on {self.get_parameter("device").value}, '
            f'fan {self.geometry.shape[0]}x{self.geometry.shape[1]}, imgsz {self.detector.imgsz}')

    def image_callback(self, msg):
        """Detect on one fan image and publish the result (rejects images of the wrong form)."""
        self.n_in += 1
        try:
            img = image_to_array(msg, self.geometry.shape)
        except ValueError as e:
            self.n_bad += 1
            self.get_logger().error(str(e), throttle_duration_sec=10.0)
            return
        t0 = time.monotonic()
        dets = self.detector.detect(img)
        self.infer_s += time.monotonic() - t0
        self.pub.publish(build_detection_array(msg.header, dets, self.frame_id))
        if self.debug_pub is not None:
            self.debug_pub.publish(overlay_image(msg.header, img, dets))
        self.n_out += 1
        self.n_det += len(dets)

    def _log_stats(self):
        """Every 10 s: received rate (Hz), published count, mean inference time. The
        subscription keeps only the newest image, so an image that arrives while one is
        being processed is dropped; compare the received Hz with the KNU output rate."""
        now = time.monotonic()
        hz = (self.n_in - self._stat_in) / max(now - self._stat_t, 1e-9)
        self._stat_t, self._stat_in = now, self.n_in
        mean_ms = 1000.0 * self.infer_s / self.n_out if self.n_out else 0.0
        self.get_logger().info(
            f'[INSTR] in={self.n_in} received_hz={hz:.1f} published={self.n_out} '
            f'rejected={self.n_bad} detections={self.n_det} mean_infer_ms={mean_ms:.1f}')


def main(args=None):
    rclpy.init(args=args)
    node = SonarObjectDetectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
