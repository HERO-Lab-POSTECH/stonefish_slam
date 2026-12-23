#!/usr/bin/env python3
"""Publish the detections a model already produced for a recording, one message per sonar image.

Evaluation tool, not a detector: for every sonar image that arrives it looks up the stored
detections of that very image (by header stamp) and publishes them with the image's header.
A stored detection was computed from that one image only, so nothing from a later image is
used; the inference delay of a live detector is not reproduced (the message leaves as soon
as the image arrives).

Stored detections are outlines on the fan image (`core/sonar_detection.FanGeometry`); the
localization node reads boxes on the polar image (range bin x beam), so each outline is
moved through beam-plane metres to the polar image (`core/semantic.beam_plane_box`).

    stored_detections.py --ros-args -p use_sim_time:=true -p index:=<index.csv> \
        -p detections:=<dets.jsonl> -p range_min:=0.5 -p range_max:=40.0 -p horizontal_fov:=130.0

`index.csv` has the columns `i,header_stamp,...`; line `i` of `detections` is
`{"i": i, "dets": [{"cls": int, "score": float, "xy": [[col, row], ...]}, ...]}`.
"""
import csv
import json
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from stonefish_slam.core.semantic import beam_plane_box
from stonefish_slam.core.sonar_detection import DEFAULT_FAN


class Stored:
    """Stored detections by image stamp.

    The index holds each stamp as seconds in a float64, so it is the image's nanosecond stamp
    rounded to the float64 grid (238 ns wide at these epochs). An image is the indexed one when
    its stamp lies within one grid step of an indexed stamp; consecutive images are milliseconds
    apart, so the nearest indexed stamp is never ambiguous. No tolerance to choose.
    """

    def __init__(self, index_path, detections_path):
        with open(index_path) as fh:
            seconds = {int(r['i']): float(r['header_stamp']) for r in csv.DictReader(fh)}
        dets = {}
        with open(detections_path) as fh:
            for line in fh:
                record = json.loads(line)
                dets[record['i']] = record['dets']
        if dets.keys() != seconds.keys():
            raise ValueError(f'{len(seconds)} indexed images, {len(dets)} detection records')
        order = sorted(seconds, key=seconds.get)
        self.seconds = np.array([seconds[i] for i in order])
        self.dets = [dets[i] for i in order]
        if not np.all(np.diff(self.seconds) > 0):
            raise ValueError('index stamps are not distinct')

    def __len__(self):
        return len(self.dets)

    def at(self, sec, nanosec):
        """Detections of the image stamped (sec, nanosec), or None when the index has no such image."""
        k = int(np.searchsorted(self.seconds, sec + nanosec * 1e-9))
        for j in (k - 1, k):
            if 0 <= j < len(self.seconds):
                whole = int(self.seconds[j])        # exact: split before subtracting the integer seconds
                if abs((whole - sec) + ((self.seconds[j] - whole) - nanosec * 1e-9)) <= math.ulp(self.seconds[j]):
                    return self.dets[j]
        return None


def polar_boxes(dets, num_bins, num_beams, range_min, range_max, horizontal_fov_deg, fan=DEFAULT_FAN):
    """Stored fan-image outlines -> rows `(cls, score, x1, y1, x2, y2)` on the polar image."""
    rows = []
    for det in dets:
        xy = np.asarray(det['xy'], dtype=np.float64)
        x_m, y_m = fan.pixel_to_sonar_xy(xy[:, 0], xy[:, 1])
        rows.append((int(det['cls']), float(det['score']), *beam_plane_box(
            x_m, y_m, num_bins, num_beams, range_min, range_max, horizontal_fov_deg)))
    return rows


class StoredDetections(Node):
    def __init__(self):
        super().__init__('stored_detections')
        for name in ('index', 'detections'):
            self.declare_parameter(name, '')
        for name in ('range_min', 'range_max', 'horizontal_fov'):
            self.declare_parameter(name, float('nan'))
        self.declare_parameter('image_topic', '/bluerov2/fls/image')
        self.declare_parameter('detection_topic', '/sonar_yolo/detections')
        value = lambda name: self.get_parameter(name).value  # noqa: E731
        self.geometry = tuple(float(value(k)) for k in ('range_min', 'range_max', 'horizontal_fov'))
        if not all(np.isfinite(self.geometry)):
            raise ValueError('range_min, range_max and horizontal_fov are required (the node\'s sonar.* values)')
        self.stored = Stored(value('index'), value('detections'))
        self.count = dict(images=0, unknown_stamp=0, published=0, detections=0)
        self.pub = self.create_publisher(Detection2DArray, value('detection_topic'), 10)
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=50)
        self.create_subscription(Image, value('image_topic'), self.on_image, qos)
        self.create_timer(10.0, self.report)
        self.get_logger().info(
            f"stored detections: {len(self.stored)} images, {value('image_topic')} -> {value('detection_topic')}, "
            f"range {self.geometry[0]}..{self.geometry[1]} m, fov {self.geometry[2]} deg")

    def on_image(self, msg):
        self.count['images'] += 1
        dets = self.stored.at(msg.header.stamp.sec, msg.header.stamp.nanosec)
        if dets is None:        # an image the model never saw: say nothing rather than "no object"
            self.count['unknown_stamp'] += 1
            return
        out = Detection2DArray()
        out.header = msg.header
        for cls, score, x1, y1, x2, y2 in polar_boxes(dets, msg.height, msg.width, *self.geometry):
            det = Detection2D()
            det.header = msg.header
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = str(cls)
            hyp.hypothesis.score = score
            det.results = [hyp]
            det.bbox.center.position.x = (x1 + x2) / 2.0
            det.bbox.center.position.y = (y1 + y2) / 2.0
            det.bbox.size_x = x2 - x1
            det.bbox.size_y = y2 - y1
            out.detections.append(det)
        self.pub.publish(out)
        self.count['published'] += 1
        self.count['detections'] += len(out.detections)

    def report(self):
        self.get_logger().info('[INSTR] stored ' + ' '.join(f'{k}={v}' for k, v in self.count.items()))


def main(args=None):
    rclpy.init(args=args)
    node = StoredDetections()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.report()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
