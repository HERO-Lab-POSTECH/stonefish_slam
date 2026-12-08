#!/usr/bin/env python3
"""Build an evaluation input bag in advance (evaluation tooling, not part of the estimator).

Replaces live condition injection during replay: one prepared bag per condition, played at rate 1.0.
Keeps the listed topics with their original receive timestamps and original serialized bytes. The only
transformation is an optional DVL outage, which reproduces tools/camera_vo_offline/dvl_outage_relay.py
exactly: DVL messages whose *header stamp* t (sec + nanosec*1e-9) lies in the closed window
[t0, t0 + length] are KEPT (not dropped) but marked invalid -- velocity_covariance = [-1.0]*9 and
velocity.x = y = z = 99.0; every other field and the bag receive timestamp stay unchanged.

usage (ROS 2 Humble + stonefish_msgs sourced):
  make_eval_bag.py SRC_BAG_DIR OUT_BAG_DIR [--topics T ...] \
      [--outage-start S --outage-length L | --outage-start-abs T --outage-length L]
  --outage-start      seconds after the header stamp of the first /bluerov2/dvl message of SRC
  --outage-start-abs  absolute header stamp [s] (what the live relay takes as argument)
Writes OUT_BAG_DIR (sqlite3, must not exist) and OUT_BAG_DIR/README.md.
"""
import argparse
import datetime
import os
import shlex
import sys

DVL_TOPIC = '/bluerov2/dvl'
INVALID_VELOCITY = 99.0      # same constant as dvl_outage_relay.py
DEFAULT_TOPICS = ['/bluerov2/fls/image', '/bluerov2/imu', '/bluerov2/dvl', '/bluerov2/pressure',
                  '/bluerov2/altitude', '/bluerov2/odometry', '/tf_static']


def mark_dvl_invalid(m):
    """The outage transform: covariance -1 and velocity 99 on every axis; every other field unchanged."""
    m.velocity_covariance = [-1.0] * 9
    m.velocity.x = m.velocity.y = m.velocity.z = INVALID_VELOCITY
    return m


def main():
    # ROS imports are local so the transform above can be unit-tested without a ROS environment
    import rosbag2_py
    import yaml
    from rclpy.serialization import deserialize_message, serialize_message
    from stonefish_msgs.msg import DVL

    ap = argparse.ArgumentParser()
    ap.add_argument('src')
    ap.add_argument('out')
    ap.add_argument('--topics', nargs='+', default=DEFAULT_TOPICS)
    ap.add_argument('--outage-start', type=float)
    ap.add_argument('--outage-start-abs', type=float)
    ap.add_argument('--outage-length', type=float)
    ap.add_argument('--note', help='extra line for the README (e.g. the rule that chose the window)')
    a = ap.parse_args()
    outage = a.outage_length is not None
    if outage != (a.outage_start is not None or a.outage_start_abs is not None) or \
            (a.outage_start is not None and a.outage_start_abs is not None):
        ap.error('give --outage-length with exactly one of --outage-start / --outage-start-abs')

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=a.src, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    metas = {t.name: t for t in reader.get_all_topics_and_types()}
    missing = [t for t in a.topics if t not in metas]
    if missing:
        sys.exit(f'topics not in source bag: {missing}')
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(a.topics)))

    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=a.out, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    for t in a.topics:
        m = metas[t]
        writer.create_topic(rosbag2_py.TopicMetadata(
            name=m.name, type=m.type, serialization_format=m.serialization_format,
            offered_qos_profiles=m.offered_qos_profiles))

    n_out = {t: 0 for t in a.topics}
    t0 = t1 = None
    dvl_first_hdr = None
    n_flagged = 0
    flagged_range = [None, None]
    if a.outage_start_abs is not None:
        t0 = a.outage_start_abs
        t1 = t0 + a.outage_length
    while reader.has_next():
        topic, data, ts = reader.read_next()
        if topic == DVL_TOPIC:
            m = deserialize_message(data, DVL)
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if dvl_first_hdr is None:
                dvl_first_hdr = t
                if a.outage_start is not None:
                    t0 = t + a.outage_start
                    t1 = t0 + a.outage_length
            if outage and t0 <= t <= t1:
                data = serialize_message(mark_dvl_invalid(m))
                n_flagged += 1
                if flagged_range[0] is None:
                    flagged_range[0] = t
                flagged_range[1] = t
        writer.write(topic, data, ts)
        n_out[topic] += 1
    del writer     # closes the bag and writes metadata.yaml

    with open(os.path.join(a.src, 'metadata.yaml')) as f:
        md = yaml.safe_load(f)['rosbag2_bagfile_information']
    n_in = {x['topic_metadata']['name']: x['message_count'] for x in md['topics_with_message_count']}

    cond = 'nominal (no outage)' if not outage else (
        f'DVL outage: header stamp in [{t0:.3f}, {t1:.3f}] s ({a.outage_length:g} s); {n_flagged} DVL messages '
        f'kept with velocity_covariance=-1 and velocity=99 (first/last flagged stamp '
        f'{flagged_range[0]}, {flagged_range[1]}); none dropped')
    lines = [f'# {os.path.basename(os.path.normpath(a.out))}', '',
             f'- source bag: `{os.path.abspath(a.src)}`',
             f'- condition: {cond}',
             f'- kept topics: {" ".join(a.topics)}',
             '- left out: /tf, stereo images/camera_info, /bluerov2/fls/segmentation, INS, cmd_pose, etc. '
             '(to keep the bag small). **Camera runs need the full source bag.** '
             '`/bluerov2/odometry` is ground truth, for evaluation only.',
             '- receive timestamps and serialized bytes are the source\'s; only flagged DVL messages are re-serialized. '
             'Window semantics identical to `tools/camera_vo_offline/dvl_outage_relay.py` (closed interval, header stamp, '
             'message kept and marked invalid). Play at rate 1.0 with `--clock`; no relay and no `/bluerov2/dvl` remap.',
             f'- made: {datetime.date.today()} by `tools/eval_dataset/make_eval_bag.py '
             f'{" ".join(shlex.quote(x) for x in sys.argv[1:])}`']
    if a.note:
        lines.append(f'- note: {a.note}')
    if dvl_first_hdr is not None:
        lines.append(f'- first DVL header stamp in source: {dvl_first_hdr:.3f}')
    lines += ['', '| topic | messages in source | messages in this bag |', '|:---|---:|---:|']
    lines += [f'| {t} | {n_in.get(t, "?")} | {n_out[t]} |' for t in a.topics]
    with open(os.path.join(a.out, 'README.md'), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    print('\n'.join(lines))


if __name__ == '__main__':
    main()
