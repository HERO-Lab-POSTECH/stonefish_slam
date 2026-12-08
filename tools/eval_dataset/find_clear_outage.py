#!/usr/bin/env python3
"""Choose a DVL outage start by a rule fixed before looking at any result (evaluation tooling).

Rule: the outage starts at the first DVL header stamp >= (first DVL header stamp + AFTER s) such that the
altitude sensor (/bluerov2/altitude, sensor_msgs/Range -- a sensor reading, not ground truth) stays >= MIN_ALT m
for every sample in the closed window [t0, t0 + LENGTH], and covers the whole window: both ends and every DVL
header stamp in it have an altitude sample within one altitude period (the median spacing of the altitude
stamps in this bag). Prints t0 for make_eval_bag.py --outage-start-abs.

usage (ROS 2 Humble sourced): find_clear_outage.py SRC_BAG_DIR [--after 120] [--length 60] [--min-alt 3.0]
"""
import argparse
import bisect
import math
import statistics


def first_clear_start(dvl_stamps, altitude, after, length, min_alt):
    """dvl_stamps: sorted header stamps [s]; altitude: sorted (stamp, range) pairs. Returns t0 or None.
    A window the altitude record does not cover (late start, a hole longer than its period) is not clear."""
    if not dvl_stamps or len(altitude) < 2:
        return None
    ts = [t for t, _ in altitude]
    period = statistics.median(b - a for a, b in zip(ts, ts[1:]))

    def covered(t):
        i = bisect.bisect_left(ts, t)
        return any(0 <= j < len(ts) and abs(ts[j] - t) <= period for j in (i - 1, i))

    for t0 in dvl_stamps:
        if t0 < dvl_stamps[0] + after:
            continue
        end = t0 + length
        if end > ts[-1] + period:
            return None            # the window must be covered by altitude data
        lo, hi = bisect.bisect_left(ts, t0), bisect.bisect_right(ts, end)
        window = [r for _, r in altitude[lo:hi]]
        if not window or not all(math.isfinite(r) and r >= min_alt for r in window):
            continue
        probes = [t0, end] + dvl_stamps[bisect.bisect_left(dvl_stamps, t0):bisect.bisect_right(dvl_stamps, end)]
        if all(covered(p) for p in probes):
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
