#!/usr/bin/env python3
"""Which seed lets sequential ICP recover the motion during a DVL outage? (evaluation only, PRIVILEGED: ground truth)

For consecutive keyframes of a loop-lane dump (sonar points per keyframe, as the node holds them), ICP is run with
the node's ICP (stonefish_slam.cpp.pcl, config/icp.yaml) from several seeds and its result is scored against the
ground-truth increment:
  gt        ground truth (oracle bound — what ICP reaches from the right basin)
  dr        recorded dead reckoning, no outage
  dr_out    dead reckoning with the DVL outage (resolve_with_camera.dvl_outage: last body velocity held)
  camera    camera VO increment (loop_pairs_offline.py output, ground-truth-free)
  fused     information-weighted dr_out + camera, dr_out covariance = the live run's published DR position
            covariance difference over the pair (dead_reckoning 8f22473), camera covariance as measured
Target = the previous keyframe's points only (the node accumulates the last 3 with graph poses; the same
simplification for every seed). The node's later gates (max_translation 3 m / max_rotation 30 deg against the
seed) are reported, not applied.

usage: icp_seed_offline.py <dump.pkl> <run dir with bag (GT + /dead_reck/odom)> <camera.json> <live outage run dir>
                           <outage start> <length> <icp.yaml>
"""
import json
import os
import pickle
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


def se2(v):
    c, s = np.cos(v[2]), np.sin(v[2])
    return np.array([[c, -s, v[0]], [s, c, v[1]], [0, 0, 1.0]])


def v3(T):
    return np.array([T[0, 2], T[1, 2], np.arctan2(T[1, 0], T[0, 0])])


def main():
    dump, run, camj, live, t0, L, icp_yaml = sys.argv[1:8]
    t0, L = float(t0), float(L)
    import rclpy.serialization as ser
    import rosbag2_py
    from nav_msgs.msg import Odometry
    from stonefish_slam.cpp import pcl
    from resolve_with_camera import dvl_outage

    def read(bag, topics):
        r = rosbag2_py.SequentialReader()
        r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
        r.set_filter(rosbag2_py.StorageFilter(topics=topics))
        out = {k: [] for k in topics}
        while r.has_next():
            tp, d, _ = r.read_next()
            m = ser.deserialize_message(d, Odometry)
            q = m.pose.pose.orientation
            out[tp].append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x,
                            m.pose.pose.position.y, 0.0,
                            np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)),
                            m.pose.covariance[0], m.pose.covariance[1], m.pose.covariance[7]))
        return {k: np.array(sorted(v)) for k, v in out.items()}

    tr = read(run + '/bag', ['/bluerov2/odometry', '/dead_reck/odom'])
    gt, nav = tr['/bluerov2/odometry'], tr['/dead_reck/odom'][:, :5]
    nav_o = dvl_outage(nav, t0, L)
    live_dr = read(live + '/bag', ['/dead_reck/odom'])['/dead_reck/odom']

    def pose(a, t):
        return np.array([np.interp(t, a[:, 0], a[:, 1]), np.interp(t, a[:, 0], a[:, 2]),
                         np.interp(t, a[:, 0], np.unwrap(a[:, 4]))])

    def inc(a, ta, tb):
        return v3(np.linalg.inv(se2(pose(a, ta))) @ se2(pose(a, tb)))

    def live_cov(ta, tb):
        """P(tb) - P(ta) rotated into the frame at ta (as slam.py uses it), position block."""
        P = lambda t: np.array([[np.interp(t, live_dr[:, 0], live_dr[:, 5]), np.interp(t, live_dr[:, 0], live_dr[:, 6])],
                                [np.interp(t, live_dr[:, 0], live_dr[:, 6]), np.interp(t, live_dr[:, 0], live_dr[:, 7])]])
        h = np.interp(ta, live_dr[:, 0], np.unwrap(live_dr[:, 4]))
        R = np.array([[np.cos(h), -np.sin(h)], [np.sin(h), np.cos(h)]])
        D = P(tb) - P(ta)
        return R.T @ D @ R

    kfs = {}
    with open(dump, 'rb') as f:
        while True:
            try:
                r = pickle.load(f)
            except EOFError:
                break
            if r[0] == 'keyframe':
                kfs[r[1]] = dict(t=r[2], points=np.asarray(r[5], np.float32))
    cam = {(p['tgt_key'], p['src_key']): p for p in json.load(open(camj))['pairs']}
    icp = pcl.ICP()
    icp.loadFromYaml(icp_yaml)
    keys = sorted(kfs)
    seeds = ('gt', 'dr', 'dr_out', 'camera', 'fused')
    rows = []
    for a, b in zip(keys[:-1], keys[1:]):
        ta, tb = kfs[a]['t'], kfs[b]['t']
        inside = tb > t0 and ta < t0 + L
        z_gt = inc(gt, ta, tb)
        s = dict(gt=z_gt, dr=inc(nav, ta, tb), dr_out=inc(nav_o, ta, tb))
        c = cam.get((a, b))
        if c is not None and c['z'] is not None:
            s['camera'] = np.array(c['z'])
            Cc = np.array(c['cov'])[:2, :2]
            Cd = live_cov(ta, tb) + 1e-8 * np.eye(2)
            Ic, Id = np.linalg.inv(Cc), np.linalg.inv(Cd)
            xy = np.linalg.solve(Ic + Id, Ic @ s['camera'][:2] + Id @ s['dr_out'][:2])
            s['fused'] = np.array([xy[0], xy[1], s['camera'][2]])    # heading: camera (dr_out heading = IMU, same)
        res = {}
        for k in seeds:
            if k not in s:
                continue
            msg, T = icp.compute(kfs[b]['points'], kfs[a]['points'], se2(s[k]))
            z = v3(np.asarray(T))
            res[k] = dict(seed_err=float(np.hypot(*(s[k][:2] - z_gt[:2]))), icp_err=float(np.hypot(*(z[:2] - z_gt[:2]))),
                          move=float(np.hypot(*(z[:2] - s[k][:2]))), ok=msg == 'success')
        rows.append(dict(tgt=a, src=b, inside=inside, gt_motion=float(np.hypot(*z_gt[:2])), res=res))
    for name, sel in (('outside outage', False), ('inside outage', True)):
        rr = [r for r in rows if r['inside'] == sel]
        print('%s: %d pairs, GT motion median %.2f m' % (name, len(rr), np.median([r['gt_motion'] for r in rr])))
        for k in seeds:
            v = [r['res'][k] for r in rr if k in r['res']]
            if not v:
                continue
            se = np.array([x['seed_err'] for x in v]); ie = np.array([x['icp_err'] for x in v])
            print('   seed %-7s n %2d  seed |dxy| med %.3f mean %.3f  ->  ICP |dxy| med %.3f mean %.3f  (ICP within 0.25 m: %d/%d)'
                  % (k, len(v), np.median(se), se.mean(), np.median(ie), ie.mean(), int((ie < 0.25).sum()), len(v)))
    print('inside pairs (tgt>src: seed_err -> icp_err, m):')
    for r in rows:
        if r['inside']:
            print('   %d>%d gt %.2f m | ' % (r['tgt'], r['src'], r['gt_motion']) + '  '.join(
                '%s %.2f>%.2f' % (k, v['seed_err'], v['icp_err']) for k, v in r['res'].items()))


if __name__ == '__main__':
    main()
