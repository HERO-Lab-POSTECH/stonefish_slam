#!/usr/bin/env python3
"""Which left/right capture offset makes the stereo rows agree? (diagnostic, evaluation only)

For turning frames of the archived stereo bag, the row-residual noise sigma measured by
`stereo_rows` under T_rl = right_from_left(twist_motion(v, w, dt)) is scanned over dt.
The header stamps say dt = right - left = -32..-34 ms; if the images were rendered at
another offset, the rows agree best there. Twist from the GT track (stand-in for DR).

usage: fit_lr_offset.py <db3> [n_frames]
"""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', '..', 'stonefish_slam', 'core'))
from eval_vo_bag import CAMS, RPY, fetch, index, twist  # noqa: E402
from scene_gt import Db3, GtTrack, image_array, stamp_s  # noqa: E402
import visual_odometry as vom  # noqa: E402


def main():
    db = Db3(sys.argv[1])
    nmax = int(sys.argv[2]) if len(sys.argv) > 2 else 60
    gt = GtTrack(db)
    info = next(db.messages('/bluerov2/stereo/left/camera_info'))[1]
    rig = vom.CameraRig(info.k, info.width, info.height, CAMS, (RPY, RPY))
    vo = vom.VisualOdometry(rig)
    L, typ = index(db, '/bluerov2/stereo/left/image_color')
    Rr, _ = index(db, '/bluerov2/stereo/right/image_color')
    tL, tR = L[:, 1] * 1e-9, Rr[:, 1] * 1e-9
    dts = np.arange(-0.12, 0.0601, 0.01)
    S, hdr = [], []
    for il in range(0, len(L), 5):
        if len(S) >= nmax:
            break
        v, w = twist(gt, tL[il])
        if np.degrees(np.linalg.norm(w)) < 5.0:
            continue
        ir = int(np.argmin(np.abs(tR - tL[il])))
        ml, mr = fetch(db, L[il, 0], typ), fetch(db, Rr[ir, 0], typ)
        hdr.append(stamp_s(mr.header) - stamp_s(ml.header))
        pl, dl, sl = vo.features(image_array(ml))
        pr, dr, sr = vo.features(image_array(mr))
        a, b = vo._match(dl, dr)
        if len(a) < 30:
            continue
        row = []
        for dt in dts:
            T_rl = vom.right_from_left(rig.T_bc[0], rig.T_bc[1], vom.twist_motion(v, w, dt))
            row.append(vom.stereo_rows(pl[a], pr[b], rig.K, T_rl, sl[a], sr[b])[1])
        S.append(row)
    S = np.array(S)
    print('turning frames', len(S), 'header dt median %.4f' % np.median(hdr))
    rel = S / S[:, [int(np.argmin(np.abs(dts)))]]       # relative to dt = 0
    for dt, m in zip(dts, np.median(rel, 0)):
        print('dt %+.2f  median sigma / sigma(dt=0) %.3f' % (dt, m))
    print('best dt per frame: median %.3f' % np.median(dts[np.argmin(S, 1)]))


if __name__ == '__main__':
    main()
