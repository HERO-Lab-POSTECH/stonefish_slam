#!/usr/bin/env python3
"""Camera footprint band per keyframe, from the keyframe's own stereo points (no ground truth).

For the loop-closure lane's camera candidate search: for each keyframe stamp, the
stereo frame of the image nearest (stamp - time_offset) — the same row-consistent
matches `VisualOdometry.stereo_frame` keeps — and of its points those whose depth is
positive at significance ALPHA (the VO's initial set), moved to the body frame (FRD)
with the mounts. Reported: forward distance 5 / 95 % and bearing atan2(y, x) 5 / 95 %
(rad, body FRD: positive = starboard). The right image is placed with the gyro + DR
motion between the two stamps, as at runtime.

usage: footprint_offline.py <db3> <stonefish_msgs/msg dir> <loop dump .pkl> <out.json> [--tau -0.05]
"""
import argparse
import json
import os
import pickle
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', '..', 'stonefish_slam', 'core'))
from calib_from_dr import register  # noqa: E402
from eval_vo_bag import CAMS, RPY, fetch, index  # noqa: E402
from loop_pairs_offline import Motion  # noqa: E402
from scene_gt import Db3, image_array, stamp_s  # noqa: E402
import visual_odometry as vom  # noqa: E402


def keyframe_stamps(pkl):
    """('keyframe', key, stamp, ...) records of a loop-lane dump (a stream of pickles)."""
    out = {}
    with open(pkl, 'rb') as f:
        while True:
            try:
                r = pickle.load(f)
            except EOFError:
                break
            if isinstance(r, tuple) and len(r) > 2 and r[0] == 'keyframe':
                out[int(r[1])] = float(r[2])
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('db3')
    ap.add_argument('msg_dir')
    ap.add_argument('dump')
    ap.add_argument('out')
    ap.add_argument('--tau', type=float, default=-0.05)
    a = ap.parse_args()
    stamps = keyframe_stamps(a.dump)
    db = Db3(a.db3)
    register(db, a.msg_dir)
    motion = Motion(db)
    info = next(db.messages('/bluerov2/stereo/left/camera_info'))[1]
    rig = vom.CameraRig(info.k, info.width, info.height, CAMS, (RPY, RPY))
    vo = vom.VisualOdometry(rig)
    L, typ = index(db, '/bluerov2/stereo/left/image_color')
    Rr, _ = index(db, '/bluerov2/stereo/right/image_color')

    def nearest(rows, t):
        best = None
        for rid, _ in rows[np.abs(rows[:, 1] * 1e-9 - t) < 0.4]:
            m = fetch(db, rid, typ)
            d = abs(stamp_s(m.header) - t)
            if best is None or d < best[0]:
                best = (d, m)
        return None if best is None else best[1]

    res = {}
    for key, t in sorted(stamps.items()):
        ml = nearest(L, t - a.tau)
        mr = None if ml is None else nearest(Rr, stamp_s(ml.header))
        if mr is None:
            res[key] = dict(stamp=t, band=None)
            continue
        T_rl = vom.right_from_left(rig.T_bc[0], rig.T_bc[1], motion(stamp_s(ml.header), stamp_s(mr.header)))
        f = vo.stereo_frame(image_array(ml), image_array(mr), T_rl)
        if f is None:
            res[key] = dict(stamp=t, band=None)
            continue
        th = vom.inverse_depth(f['pl'], f['pr'], rig.K, rig.baseline, T_rl)
        cov = vom.inverse_depth_cov(rig.K, rig.baseline, f['sigma'] * f['sl'], f['sigma'] * f['sr'])
        ok = th[:, 2] > np.sqrt(vom.CHI2_1 * cov[:, 2, 2])
        if ok.sum() < 6:
            res[key] = dict(stamp=t, band=None)
            continue
        P = np.c_[th[ok, :2], np.ones(ok.sum())] / th[ok, 2:3]
        B = P @ rig.T_bc[0][:3, :3].T + rig.T_bc[0][:3, 3]
        brg = np.arctan2(B[:, 1], B[:, 0])
        res[key] = dict(stamp=t, n_points=int(ok.sum()),
                        band=[float(np.percentile(B[:, 0], 5)), float(np.percentile(B[:, 0], 95)),
                              float(np.percentile(brg, 5)), float(np.percentile(brg, 95))])
    json.dump(dict(about='camera footprint band per keyframe (cam-a lane, tools/camera_vo_offline/footprint_offline.py), '
                         'no ground truth. band = [forward 5 %, forward 95 % (m), bearing 5 %, bearing 95 % (rad)] of '
                         'the keyframe stereo points in body FRD (bearing atan2(y, x), + = starboard); null = no stereo '
                         f'frame. time_offset {a.tau} s.', keyframes=res), open(a.out, 'w'), indent=1)
    n = sum(v['band'] is not None for v in res.values())
    print('keyframes', len(res), 'with band', n)


if __name__ == '__main__':
    main()
