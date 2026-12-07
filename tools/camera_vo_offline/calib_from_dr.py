#!/usr/bin/env python3
"""Ground-truth-free calibration of the camera factor against dead reckoning.

Rebuilds the planar dead reckoning from the bag's IMU + DVL the way
`dead_reckoning_node` does (DVL body velocity, trapezoid in time, rotated by the IMU
yaw) and calibrates the two camera_vo constants from the camera increments of an
`eval_vo_bag.py` run, reading NO ground-truth topic:
  - time_offset tau: the image-time shift that best matches the camera's yaw
    increments to dead reckoning's (median absolute difference over a grid),
  - cov_scale alpha: median NIS of (camera - DR) under alpha * Sigma_cam + Sigma_dr
    equal to the chi2(3) median 2.366 (bisection; NIS falls monotonically in alpha).
    Sigma_dr is the sensor-spec random walk q^2 * dt (pass --q).
The same procedure runs on a tank / sea recording with its own dead reckoning.

usage: calib_from_dr.py <db3> <stonefish_msgs/msg dir> <eval_vo_bag.json> [--variant stereo_oct] [--q qx,qy,qyaw]
"""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from scene_gt import Db3, stamp_s  # noqa: E402

CHI2_3_MEDIAN = 2.366


def register(db, msg_dir):
    from rosbags.typesys import get_types_from_msg
    types = {}
    for name in ('DVLBeam', 'DVL'):
        types.update(get_types_from_msg(open(os.path.join(msg_dir, f'{name}.msg')).read(),
                                        f'stonefish_msgs/msg/{name}'))
    db.ts.register(types)


def yaw_of(q):
    return np.arctan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def dead_reckoning(db, vehicle='bluerov2'):
    imu = np.array([(stamp_s(m.header), yaw_of(m.orientation)) for _, m in db.messages(f'/{vehicle}/imu')])
    imu = imu[np.argsort(imu[:, 0])]
    yaw_u = np.unwrap(imu[:, 1])
    rows, prev = [], None
    x = y = 0.0
    for _, m in db.messages(f'/{vehicle}/dvl'):
        t = stamp_s(m.header)
        v = np.array([m.velocity.x, m.velocity.y])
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
    ap.add_argument('--q', default='0.0015,0.0015,1.7e-5', help='DR noise density (m/sqrt(s), rad/sqrt(s)); '
                    'default = the .scn DVL / gyro noise of the sim bag')
    a = ap.parse_args()
    q = np.array([float(v) for v in a.q.split(',')])
    db = Db3(a.db3)
    register(db, a.msg_dir)
    dr = dead_reckoning(db)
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
    nu = []
    for ta, tb, z, S in st:
        e = z - dr_increment(dr, ta + tau, tb + tau)
        e[2] = (e[2] + np.pi) % (2 * np.pi) - np.pi
        nu.append((e, S, np.diag(q ** 2 * (tb - ta))))

    def nis_median(alpha):
        return float(np.median([e @ np.linalg.solve(alpha * S + Sd, e) for e, S, Sd in nu]))
    lo, hi = 1e-3, 1e4
    for _ in range(60):
        mid = np.sqrt(lo * hi)
        lo, hi = (mid, hi) if nis_median(mid) > CHI2_3_MEDIAN else (lo, mid)
    alpha = float(np.sqrt(lo * hi))
    out = dict(source='dead reckoning rebuilt from IMU + DVL (no ground truth)', dr_samples=len(dr),
               tau_s=tau, mono_yaw_err_median_deg_at_tau=float(np.degrees(c.min())),
               mono_yaw_err_median_deg_at_0=float(np.degrees(cost(0.0))),
               variant=a.variant, n_pairs=len(nu), cov_scale=alpha,
               nis_median_at_1=nis_median(1.0), q=q.tolist())
    print(json.dumps(out, indent=1))


if __name__ == '__main__':
    main()
