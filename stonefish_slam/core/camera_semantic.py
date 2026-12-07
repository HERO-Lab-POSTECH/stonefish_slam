#!/usr/bin/env python3
"""Camera images -> per-pixel class-probability maps (PLAN 단계 E, runtime).

One node serves any number of cameras (monocular, a stereo pair, front + down):
for each `image_topics[i]` it runs an instance-segmentation detector (ultralytics
YOLO-seg, trained offline on simulator labels) and publishes the class map on
`class_map_topics[i]` as sensor_msgs/Image, encoding `8UC<C>`, channel 0 =
background, channel k+1 = detector class k, value = round(255 * p). The map keeps
the image header (stamp, frame_id) and is `output_scale` times the image size.

The detector's scores are used as probabilities (noisy-OR per class,
`camera_class.class_map_from_instances`); nothing is cut at a confidence
threshold except the detector's own NMS floor `min_score`, which only bounds
work (a 0.05-score instance changes a pixel probability by at most 0.05).

Subscriptions: images only. No odometry, no ground truth, no scene model.
Images are queued with depth 1, so a slow detector processes the newest frame
and drops the rest instead of falling behind.
"""

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image

from stonefish_slam.core.camera_class import (
    calibrate_class_map, class_map_from_instances, encode_class_map)


class CameraSemanticNode(Node):
    """YOLO-seg on camera images -> 8UC<C> class-probability maps."""

    def __init__(self):
        super().__init__('camera_semantic_node')
        d = self.declare_parameter
        d('image_topics', ['/bluerov2/stereo/left/image_color'])
        d('class_map_topics', ['/bluerov2/stereo/left/class_map'])
        d('compressed', False)              # sensor_msgs/CompressedImage inputs (v2.7 bag)
        d('weights', '')                    # trained YOLO-seg .pt
        d('num_classes', 1)
        d('imgsz', 640)
        d('device', '')                     # '' = ultralytics default (GPU if visible)
        d('min_score', 0.05)
        d('output_scale', 0.5)
        # Platt calibration per class, fitted on a held-out split (fit_calibration.py).
        # [1.0] / [0.0] = identity = raw scores.
        d('calibration_a', [1.0])
        d('calibration_b', [0.0])
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        images, outs = list(g('image_topics')), list(g('class_map_topics'))
        if len(images) != len(outs):
            raise ValueError("image_topics and class_map_topics must pair up")
        if not g('weights'):
            raise ValueError("camera_semantic_node needs the detector weights (parameter 'weights')")
        from ultralytics import YOLO   # heavy import only when the node actually runs
        self.model = YOLO(g('weights'))
        self.num_classes = int(g('num_classes'))
        self.imgsz = int(g('imgsz'))
        self.device = g('device') or None
        self.min_score = float(g('min_score'))
        self.scale = float(g('output_scale'))
        self.compressed = bool(g('compressed'))
        self.cal_a = [float(v) for v in g('calibration_a')]
        self.cal_b = [float(v) for v in g('calibration_b')]
        self.calibrate = any(v != 1.0 for v in self.cal_a) or any(v != 0.0 for v in self.cal_b)
        qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.RELIABLE)
        msg_type = CompressedImage if self.compressed else Image
        self.pubs = []
        self.subs = []
        for i, (src, dst) in enumerate(zip(images, outs)):
            pub = self.create_publisher(Image, dst, 10)
            self.pubs.append(pub)
            self.subs.append(self.create_subscription(
                msg_type, src, lambda m, p=pub: self._on_image(m, p), qos))
        self.n_frames = 0
        self.get_logger().info(f"camera_semantic: {images} -> {outs}, weights={g('weights')}, "
                               f"calibration a={self.cal_a} b={self.cal_b}")

    def _decode(self, msg) -> np.ndarray:
        if self.compressed:
            return cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
        if msg.encoding.lower() == 'rgb8':
            img = img[..., ::-1]
        return np.ascontiguousarray(img[..., :3])

    def class_map(self, img: np.ndarray) -> np.ndarray:
        """(C, h, w) class probabilities of one BGR image."""
        h, w = int(round(img.shape[0] * self.scale)), int(round(img.shape[1] * self.scale))
        res = self.model.predict(img, imgsz=self.imgsz, conf=self.min_score,
                                 device=self.device, verbose=False)[0]
        instances = []
        if res.masks is not None and res.boxes is not None:
            for cls, score, poly in zip(res.boxes.cls.cpu().numpy(), res.boxes.conf.cpu().numpy(),
                                        res.masks.xy):
                if len(poly) < 3:
                    continue
                mask = np.zeros((h, w), np.uint8)
                cv2.fillPoly(mask, [np.int32(np.round(poly * self.scale))], 1)
                instances.append((int(cls), float(score), mask))
        maps = class_map_from_instances(h, w, self.num_classes, instances)
        return calibrate_class_map(maps, self.cal_a, self.cal_b) if self.calibrate else maps

    def _on_image(self, msg, pub) -> None:
        maps = self.class_map(self._decode(msg))
        out = Image()
        out.header = msg.header
        out.height, out.width = maps.shape[1], maps.shape[2]
        out.encoding = f'8UC{maps.shape[0]}'
        out.is_bigendian = 0
        out.step = out.width * maps.shape[0]
        out.data = encode_class_map(maps)
        pub.publish(out)
        self.n_frames += 1


def main(args=None):
    rclpy.init(args=args)
    node = CameraSemanticNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
