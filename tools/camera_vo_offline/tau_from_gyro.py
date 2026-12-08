#!/usr/bin/env python3
"""Image-time offset correction from the gyro, WITHOUT ground truth.

A keyframe-pair camera measurement is carried from the image instants (header + tau) to the keyframe
stamps with the gyro. If the true image instant is header + tau + delta, the carried heading increment
is off by delta * (w_src - w_tgt) (w = yaw rate at the two image instants). The gyro-integrated yaw
increment between the keyframe stamps is nearly exact over a few seconds, so regressing
(camera yaw increment - gyro yaw increment) on (w_src - w_tgt) estimates delta; tau + delta is the
corrected offset. Robust fit: Cauchy IRLS (c = 2.3849, the 95 %-efficiency constant used elsewhere)
on residuals scaled by their MAD.

usage: tau_from_gyro.py <db3> <stonefish_msgs/msg dir> <camera.json from loop_pairs_offline.py> [--tau -0.05]
"""
import argparse
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from calib_from_dr import register  # noqa: E402
from loop_pairs_offline import Motion  # noqa: E402
from scene_gt import Db3  # noqa: E402

C = 2.3849


def irls(x, y, iters=50):
    A = np.c_[x, np.ones_like(x)]
    w = np.ones_like(y)
    for _ in range(iters):
        W = np.sqrt(w)
        coef = np.linalg.lstsq(A * W[:, None], y * W, rcond=None)[0]
        r = y - A @ coef
        s = 1.4826 * np.median(np.abs(r - np.median(r)))
        w = 1.0 / (1.0 + (r / (C * s)) ** 2)
    # standard error of the weighted fit
    W = np.sqrt(w)
    Aw = A * W[:, None]
    dof = max(len(y) - 2, 1)
    s2 = np.sum(w * r ** 2) / dof
    se = np.sqrt(np.diag(s2 * np.linalg.inv(Aw.T @ Aw)))
    return coef, se


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('db3')
    ap.add_argument('msg_dir')
    ap.add_argument('camera')
    ap.add_argument('--tau', type=float, default=-0.05)
    a = ap.parse_args()
    db = Db3(a.db3)
    register(db, a.msg_dir)
    mo = Motion(db)
    imu = mo.imu                                       # t, wx, wy, wz (IMU frame = body)
    pairs = [p for p in json.load(open(a.camera))['pairs'] if p['z'] is not None]
    x, y = [], []
    for p in pairs:
        T = mo(p['tgt_t'], p['src_t'])                 # gyro rotation between the keyframe stamps
        g = np.degrees(np.arctan2(T[1, 0], T[0, 0]))
        c = np.degrees(p['z'][2])
        # yaw rate at the image instants (keyframe stamp is within ~0.05 s of it; header + tau)
        w = [np.degrees(np.interp(t, imu[:, 0], imu[:, 3])) for t in (p['src_t'], p['tgt_t'])]
        x.append(w[0] - w[1])
        y.append((c - g + 180.0) % 360.0 - 180.0)
    x, y = np.array(x), np.array(y)
    coef, se = irls(x, y)
    print(json.dumps(dict(n_pairs=len(x), delta_s=float(coef[0]), delta_se_s=float(se[0]),
                          offset_deg=float(coef[1]), tau_in=a.tau, tau_corrected=a.tau + float(coef[0]),
                          about='camera - gyro keyframe yaw increment regressed on the yaw-rate difference at '
                                'the pair ends; no ground truth'), indent=1))


if __name__ == '__main__':
    main()
