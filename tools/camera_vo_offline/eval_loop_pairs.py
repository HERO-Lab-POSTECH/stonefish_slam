#!/usr/bin/env python3
"""Camera loop measurements on revisits of a recorded sim bag (evaluation only).

Keyframe-like stereo frames every `every` seconds; pairs (i, j) more than `min_gap`
seconds apart are measured the way `CameraVOInput.loop_measurement` does (stereo
frame i, the stereo-matched left features of j). The ground truth (PRIVILEGED) only
chooses which pairs to try and scores them:
  revisit pairs   GT distance < `near` m and |yaw difference| < 45 deg: success
                  rate, error, NEES with the calibrated covariance scale,
  far pairs       GT distance > `far` m (no common view): every "success" is a
                  false measurement the loop closure's chi-square / PCM must reject.
Image-time offset and covariance scale come from calib_from_dr.py (no ground truth).

usage: eval_loop_pairs.py <db3> <out.json> [--every 2] [--min-gap 30] [--near 3] [--far 15]
                          [--tau -0.065] [--cov-scale 7.95]
"""
import argparse
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', '..', 'stonefish_slam', 'core'))
from eval_vo_bag import CAMS, RPY, fetch, index, twist  # noqa: E402
from scene_gt import Db3, GtTrack, image_array, stamp_s  # noqa: E402
import visual_odometry as vom  # noqa: E402


def planar(gt, t):
    R, p = gt.pose(t)
    return np.array([p[0], p[1], np.arctan2(R[1, 0], R[0, 0])])


def between(a, b):
    c, s = np.cos(a[2]), np.sin(a[2])
    d = b[:2] - a[:2]
    return np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], (b[2] - a[2] + np.pi) % (2 * np.pi) - np.pi])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('db3')
    ap.add_argument('out')
    ap.add_argument('--every', type=float, default=2.0)
    ap.add_argument('--min-gap', type=float, default=30.0)
    ap.add_argument('--near', type=float, default=3.0)
    ap.add_argument('--far', type=float, default=15.0)
    ap.add_argument('--tau', type=float, default=-0.065)
    ap.add_argument('--cov-scale', type=float, default=7.95)
    ap.add_argument('--max-far', type=int, default=300)
    a = ap.parse_args()
    db = Db3(a.db3)
    gt = GtTrack(db)
    info = next(db.messages('/bluerov2/stereo/left/camera_info'))[1]
    rig = vom.CameraRig(info.k, info.width, info.height, CAMS, (RPY, RPY))
    vo = vom.VisualOdometry(rig)
    L, typ = index(db, '/bluerov2/stereo/left/image_color')
    Rr, _ = index(db, '/bluerov2/stereo/right/image_color')
    tL, tR = L[:, 1] * 1e-9, Rr[:, 1] * 1e-9
    frames = []
    t = tL[0] + 1.0
    while t < tL[-1]:
        il = int(np.argmin(np.abs(tL - t)))
        ir = int(np.argmin(np.abs(tR - tL[il])))
        t += a.every
        ml, mr = fetch(db, L[il, 0], typ), fetch(db, Rr[ir, 0], typ)
        tl, tr = stamp_s(ml.header), stamp_s(mr.header)
        v, w = twist(gt, tl + a.tau)
        T_rl = vom.right_from_left(rig.T_bc[0], rig.T_bc[1], vom.twist_motion(v, w, tr - tl))
        f = vo.stereo_frame(image_array(ml), image_array(mr), T_rl)
        if f is None:
            continue
        f.pop('left')                                   # loops use the stereo-matched left features
        frames.append((tl + a.tau, f, planar(gt, tl + a.tau)))
    print('frames', len(frames), flush=True)
    rng = np.random.default_rng(0)
    near, far = [], []
    for i in range(len(frames)):
        for j in range(len(frames)):
            if abs(frames[j][0] - frames[i][0]) < a.min_gap:
                continue
            g = between(frames[i][2], frames[j][2])
            dist = float(np.linalg.norm(g[:2]))
            if dist < a.near and abs(g[2]) < np.radians(45):
                near.append((i, j, g))
            elif dist > a.far:
                far.append((i, j, g))
    if len(far) > a.max_far:
        far = [far[k] for k in rng.choice(len(far), a.max_far, replace=False)]
    print('revisit pairs', len(near), 'far pairs', len(far), flush=True)
    out = {}
    for name, pairs in (('revisit', near), ('far', far)):
        rows = []
        for i, j, g in pairs:
            fi, fj = frames[i][1], frames[j][1]
            res = vo.frame_motion(fi, (fj['pl'], fj['des'], fj['sl']))
            rec = dict(i=i, j=j, ti=frames[i][0], tj=frames[j][0], gt=g.tolist(), ok=bool(res['ok']),
                       why=res.get('why', ''), n_matches=res.get('n_matches', 0))
            if res['ok']:
                e = np.asarray(res['xyyaw']) - g
                e[2] = (e[2] + np.pi) % (2 * np.pi) - np.pi
                C = a.cov_scale * np.asarray(res['cov'])
                rec.update(z=list(res['xyyaw']), err=e.tolist(), nees=float(e @ np.linalg.solve(C, e)),
                           n_inliers=res['n_inliers'])
            rows.append(rec)
        ok = [r for r in rows if r['ok']]
        s = dict(pairs=len(rows), ok=len(ok))
        if ok:
            E = np.array([r['err'] for r in ok])
            N = np.array([r['nees'] for r in ok])
            s.update(trans_err_median_m=float(np.median(np.linalg.norm(E[:, :2], axis=1))),
                     yaw_err_median_deg=float(np.degrees(np.median(np.abs(E[:, 2])))),
                     nees_median=float(np.median(N)), frac_nees_over_chi2_3_95=float(np.mean(N > 7.815)),
                     frac_trans_err_over_1m=float(np.mean(np.linalg.norm(E[:, :2], axis=1) > 1.0)))
        out[name] = dict(summary=s, rows=rows)
        print(name, json.dumps(s), flush=True)
    json.dump(dict(args=vars(a), **out), open(a.out, 'w'), indent=1)


if __name__ == '__main__':
    main()
