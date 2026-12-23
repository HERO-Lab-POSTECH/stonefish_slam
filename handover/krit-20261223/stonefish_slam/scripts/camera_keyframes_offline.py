#!/usr/bin/env python3
"""Per-keyframe camera inputs of a loop dump, as the node's camera loop input forms them — for
scripts/loop_closure_offline.py --camera.

usage: camera_keyframes_offline.py BAG DUMP.pkl OUT.pkl

For each dumped keyframe: the left image whose header stamp is nearest the keyframe stamp, the IMU
roll and pitch at that instant (the node takes them from the dead reckoning, whose attitude is the
IMU's), and D = the body at the image instant in the body at the keyframe instant, from the dumped
dead-reckoning poses (constant twist over the keyframe interval holding the image; the node
interpolates its dead-reckoning buffer). No ground truth is read.
"""
import argparse
import os
import pickle
import sys

import gtsam
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from camera_bag import attitude_at, scan  # noqa: E402

from stonefish_slam.core.camera_place_recognition import level_from_body  # noqa: E402


def load_keyframes(path):
    out = []
    with open(path, 'rb') as fh:
        while True:
            try:
                r = pickle.load(fh)
            except EOFError:
                break
            if r[0] == 'keyframe':
                out.append(r)
    return sorted(out, key=lambda r: r[1])


def image_motion(kfs, k, t_img):
    """D: keyframe k's body at t_img, from the dead-reckoning poses of the interval holding t_img."""
    t = [r[2] for r in kfs]
    a = k - 1 if (t_img < t[k] and k > 0) or k == len(kfs) - 1 else k
    a = max(a, 0)
    b = min(a + 1, len(kfs) - 1)
    if b == a:
        return gtsam.Pose2()
    Pa = gtsam.Pose2(*kfs[a][3])
    inc = gtsam.Pose2.Logmap(Pa.between(gtsam.Pose2(*kfs[b][3]))) / (t[b] - t[a])
    Pk = Pa.compose(gtsam.Pose2.Expmap(inc * (t[k] - t[a])))
    Pi = Pa.compose(gtsam.Pose2.Expmap(inc * (t_img - t[a])))
    return Pk.between(Pi)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('dump')
    ap.add_argument('out')
    ap.add_argument('--image-topic', default='/bluerov2/stereo/left/image_color')
    ap.add_argument('--info-topic', default='/bluerov2/stereo/left/camera_info')
    ap.add_argument('--imu-topic', default='/bluerov2/imu')
    a = ap.parse_args()
    kfs = load_keyframes(a.dump)
    tk = np.array([r[2] for r in kfs])

    def slot_of(t):
        k = int(np.argmin(np.abs(tk - t)))
        return k, abs(tk[k] - t)

    info, att, imgs = scan(a.bag, a.image_topic, slot_of, a.info_topic, a.imu_topic)
    out = dict(K=info['K'], width=info['width'], height=info['height'], key=[], t=[], t_img=[], gray=[],
               R_lb=[], D=[], altitude=[])
    for k, r in enumerate(kfs):
        if k not in imgs:
            continue
        ti, g = imgs[k]
        D = image_motion(kfs, k, ti)
        out['key'].append(int(r[1]))
        out['t'].append(float(r[2]))
        out['t_img'].append(float(ti))
        out['gray'].append(g)
        out['R_lb'].append(level_from_body(attitude_at(att, ti)))
        out['D'].append((D.x(), D.y(), D.theta()))
        out['altitude'].append(float(r[6]) if r[6] is not None else float('nan'))
    with open(a.out, 'wb') as fh:
        pickle.dump(out, fh, protocol=4)
    dt = np.abs(np.array(out['t_img']) - np.array(out['t']))
    print('keyframes', len(kfs), 'with image', len(out['t']), '|image - keyframe| s median / max',
          round(float(np.median(dt)), 3), round(float(dt.max()), 3), '->', a.out)


if __name__ == '__main__':
    main()
