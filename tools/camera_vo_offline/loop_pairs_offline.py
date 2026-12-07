#!/usr/bin/env python3
"""Camera loop measurements for a list of keyframe pairs, offline and WITHOUT ground truth.

For the loop-closure lane: the same measurement as `CameraVOInput.loop_measurement`
(stereo frame of the target keyframe, stereo-matched left features of the source
keyframe, two-view stereo BA), reproduced from the bag's sensor topics only:
images, CameraInfo, mounts, IMU angular rate, DVL + IMU dead reckoning. The image
nearest to (keyframe stamp - time_offset) is used, the right image is placed with the
gyro rotation + DR translation between the two stamps, and the increment is carried
from the image instants to the keyframe stamps the same way (covariance by Ad).

z = pose of the src keyframe in the tgt keyframe frame (keyframes[tgt].pose.between(
keyframes[src].pose)); cov = estimated covariance x cov_scale; z = null when there is
no measurement.

usage: loop_pairs_offline.py <db3> <stonefish_msgs/msg dir> <pairs.json> <out.json>
                             [--tau -0.05] [--cov-scale 16.6]
"""
import argparse
import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', '..', 'stonefish_slam', 'core'))
from calib_from_dr import dead_reckoning, register  # noqa: E402
from eval_vo_bag import CAMS, RPY, fetch, index  # noqa: E402
from scene_gt import Db3, image_array, stamp_s  # noqa: E402
import visual_odometry as vom  # noqa: E402


class Motion:
    """Short body motions from the IMU gyro (rotation) and dead reckoning (planar translation)."""

    def __init__(self, db):
        imu = np.array([(stamp_s(m.header), m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z)
                        for _, m in db.messages('/bluerov2/imu')])
        self.imu = imu[np.argsort(imu[:, 0])]
        w = self.imu[:, 1:]
        self.cum = np.r_[np.zeros((1, 3)), np.cumsum(0.5 * (w[1:] + w[:-1]) * np.diff(self.imu[:, 0])[:, None], 0)]
        self.dr = dead_reckoning(db, (3.14, 0.0, 0.0))     # t, x, y, yaw (IMU yaw unwrapped)

    def __call__(self, t0, t1):
        rv = np.array([np.interp(t1, self.imu[:, 0], self.cum[:, k]) - np.interp(t0, self.imu[:, 0], self.cum[:, k])
                       for k in range(3)])
        R, _ = cv2.Rodrigues(rv.reshape(3, 1))
        p0 = np.array([np.interp(t0, self.dr[:, 0], self.dr[:, k]) for k in (1, 2, 3)])
        p1 = np.array([np.interp(t1, self.dr[:, 0], self.dr[:, k]) for k in (1, 2)])
        c, s = np.cos(p0[2]), np.sin(p0[2])
        d = p1 - p0[:2]
        return vom.se3(R, np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], 0.0]))


def pose2(T):
    return np.array([T[0, 3], T[1, 3], np.arctan2(T[1, 0], T[0, 0])])


def compose(a, b):
    c, s = np.cos(a[2]), np.sin(a[2])
    return np.array([a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1],
                     (a[2] + b[2] + np.pi) % (2 * np.pi) - np.pi])


def inverse(a):
    c, s = np.cos(a[2]), np.sin(a[2])
    return np.array([-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]])


def adjoint(a):
    """Pose2 adjoint (gtsam ordering x, y, theta)."""
    c, s = np.cos(a[2]), np.sin(a[2])
    return np.array([[c, -s, a[1]], [s, c, -a[0]], [0, 0, 1.0]])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('db3')
    ap.add_argument('msg_dir')
    ap.add_argument('pairs')
    ap.add_argument('out')
    ap.add_argument('--tau', type=float, default=-0.05)
    ap.add_argument('--cov-scale', type=float, default=16.6)
    ap.add_argument('--no-desync', action='store_true')
    a = ap.parse_args()
    db = Db3(a.db3)
    register(db, a.msg_dir)
    motion = Motion(db)
    info = next(db.messages('/bluerov2/stereo/left/camera_info'))[1]
    rig = vom.CameraRig(info.k, info.width, info.height, CAMS, (RPY, RPY))
    vo = vom.VisualOdometry(rig)
    L, typ = index(db, '/bluerov2/stereo/left/image_color')
    Rr, _ = index(db, '/bluerov2/stereo/right/image_color')

    def nearest_by_header(rows, t):
        """Message whose header stamp is nearest t (bag times only narrow the search)."""
        cand = rows[np.abs(rows[:, 1] * 1e-9 - t) < 0.4]
        best = None
        for rid, _ in cand:
            m = fetch(db, rid, typ)
            d = abs(stamp_s(m.header) - t)
            if best is None or d < best[0]:
                best = (d, m)
        return None if best is None else best[1]

    pairs = json.load(open(a.pairs))['pairs']
    entries = {}
    for t_kf in sorted({p['src_t'] for p in pairs} | {p['tgt_t'] for p in pairs}):
        ml = nearest_by_header(L, t_kf - a.tau)
        if ml is None:
            entries[t_kf] = None
            continue
        tl = stamp_s(ml.header)
        mr = nearest_by_header(Rr, tl)
        if mr is None:
            entries[t_kf] = None
            continue
        tr = stamp_s(mr.header)
        # --no-desync (diagnosis only): treat the pair as simultaneous, the static rig
        T_rl = vom.right_from_left(rig.T_bc[0], rig.T_bc[1], np.eye(4) if a.no_desync else motion(tl, tr))
        f = vo.stereo_frame(image_array(ml), image_array(mr), T_rl)
        entries[t_kf] = None if f is None else dict(frame=f, D=pose2(motion(t_kf, tl + a.tau)), t_img=tl)
    out = []
    for p in pairs:
        et, es = entries.get(p['tgt_t']), entries.get(p['src_t'])
        rec = dict(src_key=p['src_key'], tgt_key=p['tgt_key'], src_t=p['src_t'], tgt_t=p['tgt_t'], z=None, cov=None)
        if et is None or es is None:
            rec['why'] = 'no_stereo_frame'
            out.append(rec)
            continue
        fs = es['frame']
        res = vo.frame_motion(et['frame'], (fs['pl'], fs['des'], fs['sl']))
        rec.update(why=res.get('why', ''), n_inliers=res.get('n_inliers', 0), n_matches=res.get('n_matches', 0))
        if res['ok']:
            z = compose(compose(et['D'], np.asarray(res['xyyaw'])), inverse(es['D']))
            Ad = adjoint(es['D'])
            cov = Ad @ (a.cov_scale * np.asarray(res['cov'])) @ Ad.T
            rec.update(z=z.tolist(), cov=cov.tolist(), var_factor=res['var_factor'])
        out.append(rec)
    n_ok = sum(r['z'] is not None for r in out)
    json.dump(dict(about='camera loop measurements (cam-a lane, tools/camera_vo_offline/loop_pairs_offline.py), '
                         'no ground truth: images, CameraInfo, mounts, IMU gyro, DVL+IMU dead reckoning. '
                         f'time_offset {a.tau} s, cov_scale {a.cov_scale} (GT-free, A-r1). z = tgt.between(src); '
                         'cov in the gtsam Pose2 tangent (x, y, theta).',
                   n_pairs=len(out), n_measured=n_ok, pairs=out), open(a.out, 'w'), indent=1)
    print('pairs', len(out), 'measured', n_ok)


if __name__ == '__main__':
    main()
