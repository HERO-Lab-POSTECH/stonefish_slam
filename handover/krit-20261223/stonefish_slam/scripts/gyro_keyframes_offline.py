#!/usr/bin/env python3
"""Per-keyframe gyro table for the compass-swing filter (core/gyro_swing.py, krit cov-consistency-v2.md §22).

usage: gyro_keyframes_offline.py BAG_DIR TIMES.npz OUT.npz [--rate-sigma 1.745e-5]
  BAG_DIR   the input bag the dump was recorded from (/bluerov2/imu orientation + angular_velocity, /bluerov2/dvl)
  TIMES.npz keyframe stamps under key 't' (a replay npz of the same dump)
Writes t (keyframe stamps), idx (nearest IMU sample), h, G, V (keyframe_table) and t_ref (first DVL header stamp,
where dead reckoning zeroes its heading). Reads no ground truth."""
import argparse

import numpy as np

from stonefish_slam.core.gyro_swing import IMU_RATE_SIGMA, keyframe_table


def read(bag, topic, typ):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    while r.has_next():
        yield deserialize_message(r.read_next()[1], typ)


def main(argv=None):
    from sensor_msgs.msg import Imu
    from stonefish_msgs.msg import DVL
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('times')
    ap.add_argument('out')
    ap.add_argument('--rate-sigma', type=float, default=IMU_RATE_SIGMA,
                    help='gyro white rate noise, rad/s (the vehicle profile: bluerov2.scn imu_filter angular_velocity)')
    a = ap.parse_args(argv)
    st = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9  # noqa: E731
    t_ref = st(next(read(a.bag, '/bluerov2/dvl', DVL)))
    rows = [(st(m), m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w,
             m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z) for m in read(a.bag, '/bluerov2/imu', Imu)]
    r = np.array(sorted(rows))
    t_kf = np.asarray(np.load(a.times)['t'], float)
    idx, h, G, V = keyframe_table(r[:, 0], r[:, 1:5], r[:, 5:8], t_kf, t_ref, a.rate_sigma)
    np.savez(a.out, t=t_kf, idx=idx, h=h, G=G, V=V, t_ref=t_ref, rate_sigma=a.rate_sigma, n_imu=len(r))
    print(a.out, 'keyframes', len(t_kf), 'imu', len(r), 't_ref %.6f' % t_ref, 'nan', int(np.isnan(h).sum()))


if __name__ == '__main__':
    main()
