#!/usr/bin/env python3
"""Choose a DVL outage start by a rule fixed before looking at any result (evaluation tooling).

Rule: the outage starts at the first DVL header stamp >= (first DVL header stamp + AFTER s) such that the
altitude sensor (/bluerov2/altitude, sensor_msgs/Range -- a sensor reading, not ground truth) stays >= MIN_ALT m
for every sample in the closed window [t0, t0 + LENGTH]. Prints t0 for make_eval_bag.py --outage-start-abs.

usage (ROS 2 Humble sourced): find_clear_outage.py SRC_BAG_DIR [--after 120] [--length 60] [--min-alt 3.0]
"""
import argparse
import bisect
import math


def first_clear_start(dvl_stamps, altitude, after, length, min_alt):
    """dvl_stamps: sorted header stamps [s]; altitude: sorted (stamp, range) pairs. Returns t0 or None."""
    if not dvl_stamps or not altitude:
        return None
    ts = [t for t, _ in altitude]
    for t0 in dvl_stamps:
        if t0 < dvl_stamps[0] + after:
            continue
        if t0 + length > ts[-1]:
            return None            # the window must be covered by altitude data
        lo, hi = bisect.bisect_left(ts, t0), bisect.bisect_right(ts, t0 + length)
        window = [r for _, r in altitude[lo:hi]]
        if window and all(math.isfinite(r) and r >= min_alt for r in window):
            return t0
    return None


def main():
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Range
    from stonefish_msgs.msg import DVL

    ap = argparse.ArgumentParser()
    ap.add_argument('src')
    ap.add_argument('--after', type=float, default=120.0)
    ap.add_argument('--length', type=float, default=60.0)
    ap.add_argument('--min-alt', type=float, default=3.0)
    a = ap.parse_args()
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=a.src, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/bluerov2/dvl', '/bluerov2/altitude']))
    dvl, alt = [], []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == '/bluerov2/dvl':
            m = deserialize_message(data, DVL)
        else:
            m = deserialize_message(data, Range)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        (dvl if topic == '/bluerov2/dvl' else alt).append(t if topic == '/bluerov2/dvl' else (t, m.range))
    dvl.sort()
    alt.sort()
    t0 = first_clear_start(dvl, alt, a.after, a.length, a.min_alt)
    if t0 is None:
        raise SystemExit('no window satisfies the rule')
    w = [r for t, r in alt if t0 <= t <= t0 + a.length]
    print(f'first DVL stamp {dvl[0]:.3f}; t0 {t0:.3f} (+{t0 - dvl[0]:.1f} s); altitude samples in window {len(w)}, '
          f'min {min(w):.2f} max {max(w):.2f} m')
    print(f'T0={t0!r}')


if __name__ == '__main__':
    main()
