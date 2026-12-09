"""Read a rosbag2 recording's left images, CameraInfo and IMU attitude — for the camera loop tools
(scripts/train_camera_vocabulary.py, scripts/camera_keyframes_offline.py). Offline only."""
import struct

import cv2
import numpy as np
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from rosidl_runtime_py.utilities import get_message


def header_stamp(raw: bytes) -> float:
    """Header stamp of a CDR-serialised message whose first field is std_msgs/Header."""
    s, ns = struct.unpack('<iI', bytes(raw[4:12]))
    return s + ns * 1e-9


def gray_of(msg) -> np.ndarray:
    img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
    if img.shape[2] == 1:
        return np.ascontiguousarray(img[..., 0])
    code = cv2.COLOR_RGB2GRAY if msg.encoding.lower() == 'rgb8' else cv2.COLOR_BGR2GRAY
    return cv2.cvtColor(np.ascontiguousarray(img[..., :3]), code)


def scan(bag: str, image_topic: str, slot_of, info_topic: str = '', imu_topic: str = ''):
    """One pass over the bag.

    slot_of(t_header) -> (slot, distance) or None: per slot the image of the smallest distance is
    kept (only its bytes until the end). Returns (CameraInfo dict or None, IMU attitude rows
    (t, qx, qy, qz, qw) sorted by stamp, {slot: (t_header, grey image)})."""
    r = SequentialReader()
    r.open(StorageOptions(uri=bag, storage_id='sqlite3'), ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    want = [t for t in (image_topic, info_topic, imu_topic) if t and t in types]
    r.set_filter(StorageFilter(topics=want))
    cls = {t: get_message(types[t]) for t in want}
    info, att, best = None, [], {}
    while r.has_next():
        topic, raw, _ = r.read_next()
        if topic == image_topic:
            t = header_stamp(raw)
            s = slot_of(t)
            if s is not None and (s[0] not in best or s[1] < best[s[0]][0]):
                best[s[0]] = (s[1], t, raw)
        elif topic == imu_topic:
            m = deserialize_message(raw, cls[topic])
            o = m.orientation
            att.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, o.x, o.y, o.z, o.w))
        elif topic == info_topic and info is None:
            m = deserialize_message(raw, cls[topic])
            info = dict(K=np.asarray(m.k, float).reshape(3, 3), width=int(m.width), height=int(m.height))
    att = np.array(att).reshape(-1, 5)
    imgs = {k: (t, gray_of(deserialize_message(raw, cls[image_topic]))) for k, (_, t, raw) in best.items()}
    return info, att[np.argsort(att[:, 0])], imgs


def quat_R(q) -> np.ndarray:
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def attitude_at(att: np.ndarray, t: float) -> np.ndarray:
    """IMU attitude (world <- body) at t: the nearest sample (roll and pitch change slowly)."""
    k = int(np.argmin(np.abs(att[:, 0] - t)))
    return quat_R(att[k, 1:5])
