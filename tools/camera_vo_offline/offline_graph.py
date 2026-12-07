#!/usr/bin/env python3
"""Offline keyframe graph with and without the camera factor (a preview of V5; evaluation only).

Two steps, two environments:
  export  (venv with rosbags):  offline_graph.py export <db3> <stonefish_msgs/msg dir> <out.npz>
          dead reckoning rebuilt from IMU + DVL (calib_from_dr.dead_reckoning, DVL mount 3.14)
          and the ground-truth track (evaluation only) on a 20 Hz grid.
  solve   (container with gtsam): offline_graph.py solve <export.npz> <eval_vo_bag chain json>
          nodes = the camera pairs' image instants + tau; factors as sim_eval_fusion.yaml builds
          them: DR increment between consecutive nodes (position only, random walk q), DR absolute
          heading unary (0.25 deg), first-node prior; the 'on' graph adds the camera increments
          (covariance x cov_scale, Cauchy 2.3849). No sonar ICP here. Scores with eval.trajectory.
"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', '..'))

Q = (1.12e-3, 1.0e-3)          # sim_eval_fusion.yaml odom_noise_density x, y (m/sqrt(s))
HEADING_SIGMA = 4.36e-3        # sim_eval_fusion.yaml odom_heading_sigma (rad)
ROBUST_C = 2.3849
TAU = -0.05                    # camera_vo_evala.yaml (ground-truth-free)
COV_SCALE = 16.6


def export(db3, msg_dir, out):
    from calib_from_dr import dead_reckoning, register
    from scene_gt import Db3, GtTrack
    db = Db3(db3)
    register(db, msg_dir)
    dr = dead_reckoning(db, (3.14, 0.0, 0.0))
    gt = GtTrack(db)
    t = np.arange(max(dr[0, 0], gt.t[0]), min(dr[-1, 0], gt.t[-1]), 0.05)
    g = []
    for s in t:
        R, p = gt.pose(s)
        g.append((s, p[0], p[1], p[2], np.arctan2(R[1, 0], R[0, 0])))
    np.savez(out, dr=dr, gt=np.array(g))
    print('exported', len(dr), 'DR samples,', len(g), 'GT grid rows')


def solve(npz, js):
    import gtsam
    from gtsam.symbol_shorthand import X
    from stonefish_slam.eval.trajectory import evaluate, improvement_over_reference
    z = np.load(npz)
    dr, gt = z['dr'], z['gt']
    pairs = [p for p in json.load(open(js))['pairs'] if p['stereo_oct']['ok']]
    times = np.unique(np.round(np.array([[p['ta'], p['tb']] for p in pairs]).ravel() + TAU, 3))
    times = times[(times > dr[0, 0]) & (times < dr[-1, 0])]
    idx = {t: k for k, t in enumerate(times)}
    yaw_u = np.unwrap(dr[:, 3])
    P = np.stack([np.interp(times, dr[:, 0], dr[:, 1]), np.interp(times, dr[:, 0], dr[:, 2]),
                  np.interp(times, dr[:, 0], yaw_u)], 1)
    poses = [gtsam.Pose2(*p) for p in P]

    def graph(camera):
        g = gtsam.NonlinearFactorGraph()
        v = gtsam.Values()
        g.add(gtsam.PriorFactorPose2(X(0), poses[0], gtsam.noiseModel.Diagonal.Sigmas([1e-3, 1e-3, 1e-3])))
        hn = gtsam.noiseModel.Diagonal.Sigmas([1e3, 1e3, HEADING_SIGMA])
        for k, p in enumerate(poses):
            v.insert(X(k), p)
            if k:
                dt = times[k] - times[k - 1]
                n = gtsam.noiseModel.Diagonal.Sigmas([Q[0] * np.sqrt(dt), Q[1] * np.sqrt(dt), 1e3])
                g.add(gtsam.BetweenFactorPose2(X(k - 1), X(k), poses[k - 1].between(p), n))
                g.add(gtsam.PriorFactorPose2(X(k), p, hn))
        n_cam = 0
        if camera:
            for q in pairs:
                a, b = np.round(q['ta'] + TAU, 3), np.round(q['tb'] + TAU, 3)
                if a not in idx or b not in idx or idx[a] == idx[b]:
                    continue
                C = COV_SCALE * np.array(q['stereo_oct']['cov'])
                n = gtsam.noiseModel.Robust.Create(gtsam.noiseModel.mEstimator.Cauchy.Create(ROBUST_C),
                                                   gtsam.noiseModel.Gaussian.Covariance(C))
                g.add(gtsam.BetweenFactorPose2(X(idx[a]), X(idx[b]), gtsam.Pose2(*q['stereo_oct']['xyyaw']), n))
                n_cam += 1
        r = gtsam.LevenbergMarquardtOptimizer(g, v).optimize()
        est = np.array([(t, r.atPose2(X(k)).x(), r.atPose2(X(k)).y(), 0.0, r.atPose2(X(k)).theta())
                        for k, t in enumerate(times)])
        return est, n_cam

    raw = np.c_[times, P[:, 0], P[:, 1], np.zeros(len(times)), P[:, 2]]
    gy = np.unwrap(gt[:, 4])
    gyaw = np.interp(times, gt[:, 0], gy)

    def node_yaw_rmse(est):
        """Heading error at the nodes themselves (first node aligned), degrees."""
        e = (est[:, 4] - gyaw) - (est[0, 4] - gyaw[0])
        e = (e + np.pi) % (2 * np.pi) - np.pi
        return float(np.degrees(np.sqrt(np.mean(e ** 2))))
    out = {}
    m_raw = evaluate(raw, gt)['first']
    for name, cam in (('graph_off', False), ('graph_on', True)):
        est, n_cam = graph(cam)
        m = evaluate(est, gt)['first']
        out[name] = dict(n_camera_factors=n_cam, impr_vs_dr=improvement_over_reference(m, m_raw),
                         node_yaw_rmse_deg=node_yaw_rmse(est),
                         **{k: m[k] for k in ('ate_rmse', 'ate_mean', 'yaw_rmse_deg', 'N1_final_over_gtlen_pct',
                                              'N2_mean_pct', 'Rloc_0.25')})
    out['dr'] = {k: m_raw[k] for k in ('ate_rmse', 'ate_mean', 'yaw_rmse_deg', 'N1_final_over_gtlen_pct',
                                       'N2_mean_pct', 'Rloc_0.25')}
    out['dr']['node_yaw_rmse_deg'] = node_yaw_rmse(raw)
    out['nodes'] = len(times)
    print(json.dumps(out, indent=1))


if __name__ == '__main__':
    if sys.argv[1] == 'export':
        export(*sys.argv[2:5])
    else:
        solve(*sys.argv[2:4])
