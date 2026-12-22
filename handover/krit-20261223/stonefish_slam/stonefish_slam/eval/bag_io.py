"""Trajectories straight from bag topics — ground truth is read where it was recorded.

Supported message types (header stamp is the time, not the bag receive time):

    nav_msgs/msg/Odometry
    geometry_msgs/msg/PoseWithCovarianceStamped
    geometry_msgs/msg/PoseStamped
    nav_interfaces/msg/LIGnav           (position + attitude.yaw)

rosbag2_py is imported inside the function so `trajectory` / `mapping` stay
importable without ROS.
"""
from __future__ import annotations

from typing import Dict, Iterable

import numpy as np


def _yaw(q) -> float:
    return float(np.arctan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))


def _row(type_name: str, msg):
    stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    if type_name == 'nav_msgs/msg/Odometry' or type_name == 'geometry_msgs/msg/PoseWithCovarianceStamped':
        p = msg.pose.pose
    elif type_name == 'geometry_msgs/msg/PoseStamped':
        p = msg.pose
    elif type_name == 'nav_interfaces/msg/LIGnav':
        return (stamp, msg.position.x, msg.position.y, msg.position.z, float(msg.attitude.yaw))
    else:
        raise ValueError(f"unsupported message type {type_name}")
    return (stamp, p.position.x, p.position.y, p.position.z, _yaw(p.orientation))


def read_trajectories(bag: str, topics: Iterable[str], storage_id: str = 'sqlite3') -> Dict[str, np.ndarray]:
    """Rows (t, x, y, z, yaw) per requested topic, in bag order.

    Args:
        bag: bag directory (or file for mcap).
        topics: topic names to read; a topic absent from the bag maps to an
            empty (0, 5) array.
        storage_id: 'sqlite3' or 'mcap'.
    """
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    topics = list(topics)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id=storage_id),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = [t for t in topics if t in types]
    reader.set_filter(rosbag2_py.StorageFilter(topics=wanted))
    classes = {t: get_message(types[t]) for t in wanted}
    rows = {t: [] for t in topics}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        rows[topic].append(_row(types[topic], deserialize_message(data, classes[topic])))
    return {t: (np.array(r, dtype=float) if r else np.zeros((0, 5))) for t, r in rows.items()}
