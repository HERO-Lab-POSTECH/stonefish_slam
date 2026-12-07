#!/usr/bin/env python3
"""Score the camera factors a replay added ([INSTR] camvo lines) against ground truth
(evaluation only): per-keyframe-pair error, z-scores with the logged sigmas (diagonal),
and the same for the dead-reckoning increment of the pair.

usage: ana_camvo.py <run_dir>   (reads launch.log and traj.npz written by run_sim_vo.sh)
"""
import re
import sys

import numpy as np

pat = re.compile(r'\[INSTR\] camvo key=(\d+) added=(\w+) (.*)')


def at(tr, t):
    return np.array([np.interp(t, tr[:, 0], tr[:, k]) for k in (1, 2)] +
                    [np.interp(t, tr[:, 0], np.unwrap(tr[:, 4]))])


def inc(tr, ta, tb):
    a, b = at(tr, ta), at(tr, tb)
    c, s = np.cos(a[2]), np.sin(a[2])
    d = b[:2] - a[:2]
    return np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], (b[2] - a[2] + np.pi) % (2 * np.pi) - np.pi])


def main():
    run = sys.argv[1]
    z = np.load(f'{run}/traj.npz')
    gt, dr = z['bluerov2__odometry'], z['dead_reck__odom']
    rows, why = [], {}
    for line in open(f'{run}/launch.log'):
        m = pat.search(line)
        if not m:
            continue
        kv = dict(re.findall(r"(\w+)=(\([^)]*\)|\S+)", m.group(3)))
        if m.group(2) != 'True':
            why[kv.get('why', '?')] = why.get(kv.get('why', '?'), 0) + 1
            continue
        ta, tb = float(kv['t_prev']), float(kv['t_kf'])
        zc = np.array([float(v) for v in re.findall(r'[-\d.eE+]+', kv['z'])][:3])
        sd = np.array([float(v) for v in re.findall(r'[-\d.eE+]+', kv['sd'])][:3])
        g = inc(gt, ta, tb)
        e = zc - g
        e[2] = (e[2] + np.pi) % (2 * np.pi) - np.pi
        ed = inc(dr, ta, tb) - g
        ed[2] = (ed[2] + np.pi) % (2 * np.pi) - np.pi
        rows.append(np.r_[e, e / sd, ed, np.linalg.norm(g[:2])])
    a = np.array(rows)
    print('camera factors added', len(a), 'not added', why)
    if len(a):
        print('camera err median |xy| %.3f m  |yaw| %.3f deg  (pair move median %.2f m)' % (
            np.median(np.linalg.norm(a[:, :2], axis=1)), np.degrees(np.median(np.abs(a[:, 2]))), np.median(a[:, 9])))
        print('camera z-score rms x %.2f y %.2f yaw %.2f  (1 = consistent)' % tuple(np.sqrt(np.mean(a[:, 3:6] ** 2, 0))))
        print('camera z-score median |.| x %.2f y %.2f yaw %.2f  (0.674 = consistent)' % tuple(np.median(np.abs(a[:, 3:6]), 0)))
        print('DR     err median |xy| %.3f m  |yaw| %.3f deg' % (
            np.median(np.linalg.norm(a[:, 6:8], axis=1)), np.degrees(np.median(np.abs(a[:, 8])))))


if __name__ == '__main__':
    main()
