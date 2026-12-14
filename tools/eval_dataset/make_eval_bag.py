#!/usr/bin/env python3
"""Build an evaluation input bag in advance (evaluation tooling, not part of the estimator).

Replaces live condition injection during replay: one prepared bag per condition, played at rate 1.0.
Keeps the listed topics with their original receive timestamps and original serialized bytes. The only
transformations are two optional conditions:

* a DVL outage, which reproduces tools/camera_vo_offline/dvl_outage_relay.py exactly: DVL messages whose
  *header stamp* t (sec + nanosec*1e-9) lies in the closed window [t0, t0 + length] are KEPT (not dropped)
  but marked invalid -- velocity_covariance = [-1.0]*9 and velocity.x = y = z = 99.0; every other field and
  the bag receive timestamp stay unchanged.
* spec-sized sensor bias (--bias-mode / --bias-seed), the sensor-level form of stonefish_slam.eval.nav_bias
  (same realisations, same datasheet magnitudes; the formulas are imported, not copied). nav_bias writes
  the bias into a recorded dead-reckoning trajectory,
      p[k+1] = p[k] + (1 + s) R(e_k) (p_rec[k+1] - p_rec[k]),   e_k = b0 + a1 cos(psi_k - phi) + d (t_k - t_0),
  which is what dead reckoning (core/dead_reckoning.py: displacement = R(psi) v dt, psi = IMU yaw minus
  its first value) produces when
      DVL velocity   v  -> (1 + s) v                         every axis; invalid samples (covariance -1,
                                                              or a non-finite velocity; the outage marker has covariance -1) are left alone
      IMU attitude   q  -> Rz(e) q                           yaw of the attitude + e, roll/pitch unchanged
  because R(psi + e) (1 + s) v = (1 + s) R(e) R(psi) v. psi is the unbiased heading relative to its value at
  t_0, t_0 the first DVL header stamp, i.e. the first dead-reckoning sample. The IMU mounting is taken as
  identity (config/dead_reckoning.yaml imu_pose = 0). Covariances, angular velocity and every other
  field are not touched; dead reckoning zeroes the heading at its first sample, so the first value of e
  drops out there (a global rotation of the track, removed by the evaluation's first-pose alignment).
  The unbiased path writes the source bytes untouched.

usage (ROS 2 Humble + stonefish_msgs + stonefish_slam sourced):
  make_eval_bag.py SRC_BAG_DIR OUT_BAG_DIR [--topics T ...] \
      [--outage-start S --outage-length L | --outage-start-abs T --outage-length L] \
      [--bias-mode {constant,deviation} [--bias-seed N] [--bias-scale K]]
  --outage-start      seconds after the header stamp of the first /bluerov2/dvl message of SRC
  --outage-start-abs  absolute header stamp [s] (what the live relay takes as argument)
  --bias-mode         the nav_bias mode; --bias-seed N picks realisation 0 of nav_bias.realisations(mode, 1, N)
  --bias-scale        K times the datasheet magnitudes (default 1): a worse dead-reckoning condition; the same
                      seed gives the same signs and phase at every K
Writes OUT_BAG_DIR (sqlite3, must not exist) and OUT_BAG_DIR/README.md.
"""
import argparse
import datetime
import json
import math
import os
import shlex
import sys

import numpy as np

from stonefish_slam.eval.nav_bias import MODES, heading_error, realisations
from stonefish_slam.eval.trajectory import wrap_angle

DVL_TOPIC = '/bluerov2/dvl'
IMU_TOPIC = '/bluerov2/imu'
INVALID_VELOCITY = 99.0      # same constant as dvl_outage_relay.py
DEFAULT_TOPICS = ['/bluerov2/fls/image', '/bluerov2/imu', '/bluerov2/dvl', '/bluerov2/pressure',
                  '/bluerov2/altitude', '/bluerov2/odometry', '/tf_static']


def mark_dvl_invalid(m):
    """The outage transform: covariance -1 and velocity 99 on every axis; every other field unchanged."""
    m.velocity_covariance = [-1.0] * 9
    m.velocity.x = m.velocity.y = m.velocity.z = INVALID_VELOCITY
    return m


def stamp_s(m) -> float:
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def quat_yaw(q) -> float:
    """Yaw of a quaternion (x, y, z, w), the angle gtsam.Rot3.yaw() returns (ZYX)."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class SensorBias:
    """One nav_bias realisation applied to the raw DVL and IMU messages (see the module docstring)."""

    def __init__(self, bias, t0: float, yaw0: float):
        self.bias, self.t0, self.yaw0 = bias, t0, yaw0

    def dvl(self, m):
        """Velocity scale (1 + s); an invalid sample (covariance -1 or non-finite velocity) is left as it is."""
        v = (m.velocity.x, m.velocity.y, m.velocity.z)
        if -1.0 in list(m.velocity_covariance) or not all(math.isfinite(c) for c in v):
            return m
        k = 1.0 + self.bias['s']
        m.velocity.x, m.velocity.y, m.velocity.z = (k * c for c in v)
        for b in m.beams:
            b.velocity *= k
        return m

    def imu(self, m):
        """q -> Rz(e) q with e = nav_bias.heading_error at this sample's unbiased relative heading."""
        q = m.orientation
        psi = float(wrap_angle(quat_yaw(q) - self.yaw0))
        e = float(heading_error(np.array([self.t0, stamp_s(m)]), np.array([psi, psi]), self.bias)[1])
        c, s = math.cos(e / 2.0), math.sin(e / 2.0)
        q.x, q.y, q.z, q.w = c * q.x - s * q.y, c * q.y + s * q.x, c * q.z + s * q.w, c * q.w - s * q.z
        return m


def _reader(src, topics):
    import rosbag2_py
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=src, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    return r


def bias_reference(src):
    """(t0, yaw0): the first DVL header stamp and the IMU yaw interpolated at it (dead reckoning's origin)."""
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu
    from stonefish_msgs.msg import DVL
    r = _reader(src, [DVL_TOPIC])
    t0 = stamp_s(deserialize_message(r.read_next()[1], DVL))
    r, prev = _reader(src, [IMU_TOPIC]), None
    while r.has_next():
        m = deserialize_message(r.read_next()[1], Imu)
        cur = (stamp_s(m), quat_yaw(m.orientation))
        if cur[0] >= t0:
            if prev is None or cur[0] == prev[0]:
                return t0, cur[1]
            return t0, prev[1] + float(wrap_angle(cur[1] - prev[1])) * (t0 - prev[0]) / (cur[0] - prev[0])
        prev = cur
    raise SystemExit('no IMU sample at or after the first DVL stamp')


def main(argv=None):
    # ROS imports are local so the transforms above can be unit-tested without a ROS environment
    import rosbag2_py
    import yaml
    from rclpy.serialization import deserialize_message, serialize_message
    from sensor_msgs.msg import Imu
    from stonefish_msgs.msg import DVL

    argv = sys.argv[1:] if argv is None else list(argv)
    ap = argparse.ArgumentParser()
    ap.add_argument('src')
    ap.add_argument('out')
    ap.add_argument('--topics', nargs='+', default=DEFAULT_TOPICS)
    ap.add_argument('--outage-start', type=float)
    ap.add_argument('--outage-start-abs', type=float)
    ap.add_argument('--outage-length', type=float)
    ap.add_argument('--bias-mode', choices=MODES)
    ap.add_argument('--bias-seed', type=int)
    ap.add_argument('--bias-scale', type=float, default=1.0)
    ap.add_argument('--note', help='extra line for the README (e.g. the rule that chose the window)')
    a = ap.parse_args(argv)
    outage = a.outage_length is not None
    if outage != (a.outage_start is not None or a.outage_start_abs is not None) or \
            (a.outage_start is not None and a.outage_start_abs is not None):
        ap.error('give --outage-length with exactly one of --outage-start / --outage-start-abs')
    if (a.bias_mode is None) != (a.bias_seed is None):
        ap.error('give --bias-mode and --bias-seed together')
    if a.bias_scale != 1.0 and a.bias_mode is None:
        ap.error('--bias-scale needs --bias-mode')
    if not a.bias_scale > 0:
        ap.error('--bias-scale must be positive')

    reader = _reader(a.src, a.topics)
    metas = {t.name: t for t in reader.get_all_topics_and_types()}
    missing = [t for t in a.topics if t not in metas]
    if missing:
        sys.exit(f'topics not in source bag: {missing}')

    sensor_bias = bias = None
    if a.bias_mode is not None:
        for t in (DVL_TOPIC, IMU_TOPIC):
            if t not in a.topics:
                sys.exit(f'--bias-mode needs {t} in --topics')
        bias = realisations(a.bias_mode, 1, a.bias_seed, a.bias_scale)[0]
        t_ref, yaw_ref = bias_reference(a.src)
        sensor_bias = SensorBias(bias, t_ref, yaw_ref)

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
    n_flagged = n_biased = 0
    flagged_range = [None, None]
    if a.outage_start_abs is not None:
        t0 = a.outage_start_abs
        t1 = t0 + a.outage_length
    while reader.has_next():
        topic, data, ts = reader.read_next()
        if topic == DVL_TOPIC:
            m = deserialize_message(data, DVL)
            t = stamp_s(m)
            if dvl_first_hdr is None:
                dvl_first_hdr = t
                if a.outage_start is not None:
                    t0 = t + a.outage_start
                    t1 = t0 + a.outage_length
            flagged = outage and t0 <= t <= t1
            if sensor_bias is not None or flagged:
                if sensor_bias is not None:
                    sensor_bias.dvl(m)
                    n_biased += 1
                if flagged:
                    mark_dvl_invalid(m)
                    n_flagged += 1
                    if flagged_range[0] is None:
                        flagged_range[0] = t
                    flagged_range[1] = t
                data = serialize_message(m)
        elif topic == IMU_TOPIC and sensor_bias is not None:
            data = serialize_message(sensor_bias.imu(deserialize_message(data, Imu)))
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
    stereo = any('stereo' in t for t in a.topics)
    lines = [f'# {os.path.basename(os.path.normpath(a.out))}', '',
             f'- source bag: `{os.path.abspath(a.src)}`',
             f'- condition: {cond}',
             f'- kept topics: {" ".join(a.topics)}',
             ('- left out: /tf, fls/segmentation, INS, cmd_pose, etc. Stereo images and camera_info are kept. '
              if stereo else
              '- left out: /tf, stereo images/camera_info, /bluerov2/fls/segmentation, INS, cmd_pose, etc. '
              '(to keep the bag small). **Camera runs need the full source bag.** ')
             + '`/bluerov2/odometry` is ground truth, for evaluation only.',
             '- receive timestamps and serialized bytes are the source\'s; only re-written DVL / IMU messages are '
             're-serialized. Outage window semantics identical to `tools/camera_vo_offline/dvl_outage_relay.py` '
             '(closed interval, header stamp, message kept and marked invalid). Play at rate 1.0 with `--clock`; '
             'no relay and no `/bluerov2/dvl` remap.',
             f'- made: {datetime.date.today()} by `tools/eval_dataset/make_eval_bag.py '
             f'{" ".join(shlex.quote(x) for x in argv)}`']
    if bias is not None:
        lines += [
            f'- sensor bias: stonefish_slam.eval.nav_bias mode `{a.bias_mode}`, seed {a.bias_seed}, realisation 0, '
            f'scale {a.bias_scale:g} x the datasheet values (DVL scale 0.2 %, TRAX2 heading 0.25 deg, '
            f'FI200P gyro bias 0.5 deg/h)',
            f'- realised bias: {json.dumps(bias)} = DVL scale s {bias["s"]:+.4f}, heading offset b0 '
            f'{math.degrees(bias["b0"]):+.3f} deg, deviation a1 {math.degrees(bias["a1"]):.3f} deg at phase phi '
            f'{math.degrees(bias["phi"]):.1f} deg, drift d {math.degrees(bias["d"]) * 3600:+.2f} deg/h',
            f'- applied: DVL velocity x (1 + s) on {n_biased} messages (invalid samples untouched); IMU orientation '
            f'yaw + e, e = b0 + a1 cos(psi - phi) + d (t - t_ref), psi = unbiased yaw minus yaw_ref; '
            f't_ref = {sensor_bias.t0:.6f} (first DVL header stamp), yaw_ref = {sensor_bias.yaw0:.6f} rad '
            f'(IMU yaw interpolated at it). Covariances and all other fields unchanged.']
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
