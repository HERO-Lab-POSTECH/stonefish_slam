#!/usr/bin/env python3
"""Rebuild a SLAM run's pose graph from a ``loop.dump_path`` file and rerun loop closure offline.

The dump (core/loop_closure.py ``LoopClosure.dump``) holds every keyframe (stamp, odometry
pose, sonar points, altitude) and every pose factor the run pushed to ISAM2. Replaying it
gives loop-closure variants IDENTICAL input — the online run-to-run spread (thread timing,
dropped frames) does not enter an on/off comparison — at a fraction of a bag replay's cost.

usage:
  loop_closure_offline.py DUMP OUT.npz [--method off|probabilistic] [--try-interval N]
      [--confidence 0.99] [--min-pcm 4] [--pcm-window 10] [--source-frames 3] [--null-per-attempt 5]
      [--icp-config FILE] [--sonar TILT_DEG,VFOV_DEG,HFOV_DEG,RMIN,RMAX] [--noise ICP|ODOM|PRIOR sigmas]
      [--log OUT.log]

OUT.npz: t (keyframe stamps), pose (final x, y, theta per keyframe), online_pose (pose the run
had when the keyframe was dumped). No ground truth is read; score OUT.npz separately.
Loop factors of the dumped run (robust, keys not consecutive) are dropped — the point is to rerun
loop closure. A robust sequential factor (ssm.icp_robust_c) is rebuilt with its Cauchy kernel; dumps
written before the kernel was recorded kept no covariance for robust factors, so there every robust
factor is dropped.
"""
import argparse
import json
import pickle

import gtsam
import numpy as np

from stonefish_slam.core.factor_graph import FactorGraph
from stonefish_slam.core.localization import Localization
from stonefish_slam.core.loop_closure import LoopClosure
from stonefish_slam.utils.conversions import X


class _Keyframe:
    """The keyframe fields FactorGraph, Localization and LoopClosure read."""

    def __init__(self, t, dr, pose, points):
        self.time, self.dr_pose, self.pose = t, dr, pose
        self.points = points
        self.cov, self.constraints = None, []
        self.transf_points = self._transform(pose)

    def _transform(self, pose):
        c, s = np.cos(pose.theta()), np.sin(pose.theta())
        p = self.points
        return np.c_[pose.x() + c * p[:, 0] - s * p[:, 1], pose.y() + s * p[:, 0] + c * p[:, 1]].astype(np.float32)

    def update(self, new_pose, new_cov=None):
        self.pose = new_pose
        self.transf_points = self._transform(new_pose)
        if new_cov is not None:
            self.cov = new_cov


def load(path):
    kfs, factors = {}, []
    with open(path, 'rb') as fh:
        while True:
            try:
                r = pickle.load(fh)
            except EOFError:
                break
            if r[0] == 'keyframe':
                kfs[r[1]] = r
            else:
                factors.append(r)
    return kfs, factors


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dump')
    ap.add_argument('out')
    ap.add_argument('--method', default='probabilistic', choices=['off', 'probabilistic'])
    ap.add_argument('--try-interval', type=int, default=1)
    ap.add_argument('--confidence', type=float, default=0.99)
    ap.add_argument('--min-pcm', type=int, default=4)
    ap.add_argument('--pcm-window', type=int, default=10)
    ap.add_argument('--source-frames', type=int, default=3)
    ap.add_argument('--null-per-attempt', type=int, default=5)
    ap.add_argument('--icp-config', default='')
    ap.add_argument('--sonar', default='30,20,130,0.5,40')
    ap.add_argument('--prior', default='0.1,0.1,0.01')
    ap.add_argument('--odom', default='0.2,0.2,0.02')
    ap.add_argument('--icp', default='0.1,0.1,0.01')
    ap.add_argument('--robust-c', type=float, default=3.0)
    ap.add_argument('--point-resolution', type=float, default=0.5)
    ap.add_argument('--log', default='')
    ap.add_argument('--camera-table', default='',
                    help='JSON list of camera loop measurements {src_t, tgt_t, z: [x, y, theta], cov: 3x3}, '
                         'z = pose of the src keyframe in the tgt keyframe frame (as LoopClosure), looked up '
                         'by the two keyframe stamps; a missing pair = no camera measurement')
    ap.add_argument('--camera-footprint', default='',
                    help='JSON {keyframes: {key: {stamp, band: [range_min, range_max, bearing_min, bearing_max]}}}, '
                         'the per-keyframe camera footprint (keyframe frame), looked up by stamp: the camera '
                         'then gets its own candidates')
    ap.add_argument('--camera-log-pairs', default='',
                    help='with --camera-footprint and no --camera-table: write the camera candidate pairs '
                         'the run asks about to this JSON instead of measuring them')
    ap.add_argument('--base', default='dump', choices=['dump', 'odometry'],
                    help='dump = the run\'s own sequential factors; odometry = replace them by the '
                         'odometry increments with --odom sigmas (a graph without scan matching)')
    a = ap.parse_args()

    kfs, factors = load(a.dump)
    by_key, dropped = {}, 0
    for f in factors:
        _, kind, keys, meas, cov, robust = f
        if robust and (cov is None or abs(keys[-1] - keys[0]) != 1):
            dropped += 1  # loop factors of the dumped run
            continue
        by_key.setdefault(max(keys), []).append(f)

    sig = lambda s: np.array([float(v) for v in s.split(',')])  # noqa: E731
    fg = FactorGraph()
    fg.set_noise_models(gtsam.noiseModel.Diagonal.Sigmas(sig(a.prior)),
                        gtsam.noiseModel.Diagonal.Sigmas(sig(a.odom)),
                        gtsam.noiseModel.Diagonal.Sigmas(sig(a.icp)))
    fg.robust_loop_c = a.robust_c
    loc = Localization(fg)
    loc.point_resolution = a.point_resolution
    loc.icp_odom_sigmas = list(sig(a.icp))
    if a.icp_config:
        loc.icp.loadFromYaml(a.icp_config)
    tilt, vfov, hfov, rmin, rmax = sig(a.sonar)
    logf = open(a.log, 'w') if a.log else None
    lc = None
    camera = camera_band = None
    asked = []
    stamps = [round(kfs[k][2], 3) for k in sorted(kfs)]
    if a.camera_table:
        tab = {(round(r['src_t'], 3), round(r['tgt_t'], 3)): (gtsam.Pose2(*r['z']), np.asarray(r['cov'], float))
               for r in json.load(open(a.camera_table)) if r.get('z') is not None}
        camera = lambda i, j: tab.get((stamps[i], stamps[j]))  # noqa: E731
    if a.camera_footprint:
        fp = json.load(open(a.camera_footprint))['keyframes']
        by_t = {round(v['stamp'], 3): v['band'] for v in fp.values() if v.get('band')}
        camera_band = lambda k: by_t.get(stamps[k])  # noqa: E731
        if camera is None and a.camera_log_pairs:
            def camera(i, j):
                asked.append({'src_key': i, 'tgt_key': j, 'src_t': stamps[i], 'tgt_t': stamps[j]})
                return None
    if a.method == 'probabilistic':
        lc = LoopClosure(fg, loc, dict(horizontal_fov=np.radians(hfov), vertical_fov=np.radians(vfov),
                                       tilt=np.radians(tilt), range_min=rmin, range_max=rmax),
                         confidence=a.confidence, min_pcm=a.min_pcm, pcm_window=a.pcm_window,
                         source_frames=a.source_frames, null_per_attempt=a.null_per_attempt, camera=camera,
                         camera_band=camera_band,
                         log=(lambda s: print(s, file=logf, flush=True)) if logf else (lambda s: None))

    online = []
    for k in sorted(kfs):
        key, t, dr, pose, points, alt = kfs[k][1:7]  # [7] = sonar image (newer dumps)
        assert key == len(fg.keyframes), f'keyframe {key} out of order'
        init = gtsam.Pose2(*pose) if not fg.keyframes else \
            fg.keyframes[-1].pose.compose(gtsam.Pose2(*kfs[k - 1][3]).between(gtsam.Pose2(*dr)))
        kf = _Keyframe(t, gtsam.Pose2(*dr), init, points)
        for _, kind, keys, meas, cov, robust in by_key.get(key, []):
            # 1-D = precisions of a diagonal model with a free direction (odom_heading_sigma)
            model = gtsam.noiseModel.Diagonal.Precisions(np.asarray(cov)) if np.ndim(cov) == 1 else \
                gtsam.noiseModel.Gaussian.Covariance(cov)
            if robust:  # sequential matching under its Cauchy kernel (value recorded in the dump)
                model = gtsam.noiseModel.Robust.Create(gtsam.noiseModel.mEstimator.Cauchy.Create(robust), model)
            if kind == 'PriorFactorPose2':
                fg.graph.add(gtsam.PriorFactorPose2(X(keys[0]), gtsam.Pose2(*meas), model))
            elif a.base == 'dump':
                fg.graph.add(gtsam.BetweenFactorPose2(X(keys[0]), X(keys[1]), gtsam.Pose2(*meas), model))
        if a.base == 'odometry' and key > 0:
            fg.graph.add(gtsam.BetweenFactorPose2(
                X(key - 1), X(key), gtsam.Pose2(*kfs[k - 1][3]).between(gtsam.Pose2(*dr)), fg.odom_model))
        fg.values.insert(X(key), init)
        fg.update_graph(kf)
        online.append(pose)
        if lc is not None:
            lc.on_keyframe(attempt=(fg.current_key % a.try_interval == 0), altitude=alt)

    est = fg.isam.calculateEstimate()
    P = np.array([[est.atPose2(X(k)).x(), est.atPose2(X(k)).y(), est.atPose2(X(k)).theta()]
                  for k in range(len(fg.keyframes))])
    np.savez(a.out, t=np.array([kfs[k][2] for k in sorted(kfs)]), pose=P, online_pose=np.array(online),
             counters=str(lc.counters if lc else {}))
    print('keyframes', len(P), 'dropped_robust_factors', dropped, 'counters', lc.counters if lc else {})
    if a.camera_log_pairs:
        json.dump({'pairs': asked}, open(a.camera_log_pairs, 'w'), indent=1)


if __name__ == '__main__':
    main()
