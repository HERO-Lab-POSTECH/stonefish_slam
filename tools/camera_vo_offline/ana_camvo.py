#!/usr/bin/env python3
"""Score the camera factors a replay added ([INSTR] camvo lines) against ground truth
(evaluation only): per-keyframe-pair error, z-scores with the logged sigmas (diagonal),
and the same for the dead-reckoning increment of the pair. Also the GROUND-TRUTH-FREE
cov_scale from the same lines against the recorded dead reckoning (the deployment
calibration: eval.noise_calibration.icp_scale_from_innovation, nav = q^2 dt).

usage: ana_camvo.py <run_dir> [qx,qy,qyaw]   (reads launch.log and traj.npz written by run_sim_vo2.sh)
"""
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
from stonefish_slam.eval.noise_calibration import icp_scale_from_innovation, increment_error  # noqa: E402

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
    q = np.array([float(v) for v in (sys.argv[2] if len(sys.argv) > 2 else '6.708e-4,6.708e-4,2.47e-6').split(',')])
    z = np.load(f'{run}/traj.npz')
    gt, dr = z['bluerov2__odometry'], z['dead_reck__odom']
    rows, why, calib = [], {}, []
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
        if 'cov' in kv:                                   # no ground truth below this line
            c = [float(v) for v in re.findall(r'[-\d.eE+]+', kv['cov'])][:6]
            C = np.array([[c[0], c[1], c[2]], [c[1], c[3], c[4]], [c[2], c[4], c[5]]])
            calib.append((increment_error(inc(dr, ta, tb), zc), C, np.diag(q ** 2 * (tb - ta))))
    a = np.array(rows)
    print('camera factors added', len(a), 'not added', why)
    if len(a):
        print('camera err median |xy| %.3f m  |yaw| %.3f deg  (pair move median %.2f m)' % (
            np.median(np.linalg.norm(a[:, :2], axis=1)), np.degrees(np.median(np.abs(a[:, 2]))), np.median(a[:, 9])))
        print('camera z-score rms x %.2f y %.2f yaw %.2f  (1 = consistent)' % tuple(np.sqrt(np.mean(a[:, 3:6] ** 2, 0))))
        print('camera z-score median |.| x %.2f y %.2f yaw %.2f  (0.674 = consistent)' % tuple(np.median(np.abs(a[:, 3:6]), 0)))
        print('DR     err median |xy| %.3f m  |yaw| %.3f deg' % (
            np.median(np.linalg.norm(a[:, 6:8], axis=1)), np.degrees(np.median(np.abs(a[:, 8])))))
    if calib:
        nu, C, N = zip(*calib)
        print('GT-free: further scale on the logged covariance (already x cov_scale) = %.3g over %d pairs, q %s'
              % (icp_scale_from_innovation(list(nu), list(C), list(N)), len(nu), q.tolist()))


if __name__ == '__main__':
    main()
