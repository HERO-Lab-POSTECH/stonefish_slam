#!/usr/bin/env python3
"""Ground-truth-free calibration of the camera factor against dead reckoning.

Rebuilds the planar dead reckoning from the bag's IMU + DVL the way
`dead_reckoning_node` does (DVL body velocity, trapezoid in time, rotated by the IMU
yaw) and calibrates the two camera_vo constants from the camera increments of an
`eval_vo_bag.py` run, reading NO ground-truth topic:
  - time_offset tau: the image-time shift that best matches the camera's yaw
    increments to dead reckoning's (median absolute difference over a grid),
  - cov_scale alpha: median NIS of (camera - DR) under alpha * Sigma_cam + Sigma_dr
    equal to the chi2(3) median — the same estimator the fusion uses for the ICP
    scale (`stonefish_slam.eval.noise_calibration.icp_scale_from_innovation`,
    right-perturbation SE(2) error). Sigma_dr is the sensor-spec random walk
    q^2 * dt (pass --q; default = h2-sim-fuse.yaml's odom_noise_density).
The same procedure runs on a tank / sea recording with its own dead reckoning.

usage: calib_from_dr.py <db3> <stonefish_msgs/msg dir> <eval_vo_bag.json> [--variant stereo_oct] [--q qx,qy,qyaw]
"""
import argparse
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', '..'))
from scene_gt import Db3, stamp_s  # noqa: E402
from stonefish_slam.eval.noise_calibration import icp_scale_from_innovation, increment_error  # noqa: E402


def register(db, msg_dir):
    from rosbags.typesys import get_types_from_msg
    types = {}
    for name in ('DVLBeam', 'DVL'):
        types.update(get_types_from_msg(open(os.path.join(msg_dir, f'{name}.msg')).read(),
                                        f'stonefish_msgs/msg/{name}'))
    db.ts.register(types)


def yaw_of(q):
    return np.arctan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def dead_reckoning(db, dvl_rpy=(0.0, 0.0, 0.0), vehicle='bluerov2'):
    """Planar DR as dead_reckoning_node: DVL velocity rotated into the body by its mount
    (dvl_mount_rpy, Rz Ry Rx), IMU yaw; the IMU frame is taken as the body frame."""
    r, p, w = dvl_rpy
    Rx = np.array([[1, 0, 0], [0, np.cos(r), -np.sin(r)], [0, np.sin(r), np.cos(r)]])
    Ry = np.array([[np.cos(p), 0, np.sin(p)], [0, 1, 0], [-np.sin(p), 0, np.cos(p)]])
    Rz = np.array([[np.cos(w), -np.sin(w), 0], [np.sin(w), np.cos(w), 0], [0, 0, 1]])
    R_bd = Rz @ Ry @ Rx
    imu = np.array([(stamp_s(m.header), yaw_of(m.orientation)) for _, m in db.messages(f'/{vehicle}/imu')])
    imu = imu[np.argsort(imu[:, 0])]
    yaw_u = np.unwrap(imu[:, 1])
    rows, prev = [], None
    x = y = 0.0
    for _, m in db.messages(f'/{vehicle}/dvl'):
        t = stamp_s(m.header)
        v = (R_bd @ np.array([m.velocity.x, m.velocity.y, m.velocity.z]))[:2]
        yaw = float(np.interp(t, imu[:, 0], yaw_u))
        if prev is not None:
            dt = t - prev[0]
            d = 0.5 * (v + prev[1]) * dt
            c, s = np.cos(prev[2]), np.sin(prev[2])     # node: previous pose's yaw rotates the step
            x, y = x + c * d[0] - s * d[1], y + s * d[0] + c * d[1]
        rows.append((t, x, y, yaw))
        prev = (t, v, yaw)
    return np.array(rows)


def dr_increment(dr, ta, tb):
    pa = np.array([np.interp(ta, dr[:, 0], dr[:, k]) for k in (1, 2, 3)])
    pb = np.array([np.interp(tb, dr[:, 0], dr[:, k]) for k in (1, 2, 3)])
    c, s = np.cos(pa[2]), np.sin(pa[2])
    d = pb[:2] - pa[:2]
    return np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1],
                     (pb[2] - pa[2] + np.pi) % (2 * np.pi) - np.pi])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('db3')
    ap.add_argument('msg_dir')
    ap.add_argument('json')
    ap.add_argument('--variant', default='stereo_oct')
    ap.add_argument('--q', default='6.708e-4,6.708e-4,2.47e-6', help='DR noise density (m/sqrt(s), rad/sqrt(s)); '
                    'default = odom_noise_density of eval-loc h2-sim-fuse.yaml (bluerov2.scn spec)')
    ap.add_argument('--dvl-rpy', default='3.14,0,0', help='DVL mount (config/dead_reckoning.yaml dvl_mount_rpy)')
    ap.add_argument('--heading-sigma', type=float, default=0.0,
                    help='DR absolute heading noise (rad, white; sim_eval_fusion.yaml odom_heading_sigma). '
                         '> 0 replaces the yaw random walk of --q')
    a = ap.parse_args()
    q = np.array([float(v) for v in a.q.split(',')])
    db = Db3(a.db3)
    register(db, a.msg_dir)
    dr = dead_reckoning(db, [float(v) for v in a.dvl_rpy.split(',')])
    P = json.load(open(a.json))['pairs']
    mono = [(r['ta'], r['tb'], r['mono']['xyyaw'][2]) for r in P if r['mono']['ok']]
    taus = np.arange(-0.30, 0.3001, 0.005)

    def cost(tau):
        e = [(y - dr_increment(dr, ta + tau, tb + tau)[2] + np.pi) % (2 * np.pi) - np.pi for ta, tb, y in mono]
        return float(np.median(np.abs(e)))
    c = np.array([cost(t) for t in taus])
    tau = float(taus[int(np.argmin(c))])
    st = [(r['ta'], r['tb'], np.array(r[a.variant]['xyyaw']), np.array(r[a.variant]['cov']))
          for r in P if r[a.variant]['ok']]
    nu = [increment_error(dr_increment(dr, ta + tau, tb + tau), z) for ta, tb, z, _ in st]
    cams = [S for _, _, _, S in st]
    navs = [np.diag(q ** 2 * (tb - ta)) for ta, tb, _, _ in st]
    if a.heading_sigma > 0:      # absolute heading (white): an increment's yaw variance is 2 sigma^2
        for N in navs:
            N[2, 2] = 2.0 * a.heading_sigma ** 2
    alpha = icp_scale_from_innovation(nu, cams, navs)
    out = dict(source='dead reckoning rebuilt from IMU + DVL (no ground truth)', dr_samples=len(dr),
               tau_s=tau, mono_yaw_err_median_deg_at_tau=float(np.degrees(c.min())),
               mono_yaw_err_median_deg_at_0=float(np.degrees(cost(0.0))),
               variant=a.variant, n_pairs=len(nu), cov_scale=alpha,
               nis_median_at_1=float(np.median([v @ np.linalg.solve(C + N, v) for v, C, N in zip(nu, cams, navs)])),
               q=q.tolist(), dvl_rpy=a.dvl_rpy)
    print(json.dumps(out, indent=1))


if __name__ == '__main__':
    main()
