#!/usr/bin/env python3
"""Rebuild a SLAM run's pose graph from a ``loop.dump_path`` file and rerun loop closure offline.

The dump (core/loop_closure.py ``LoopClosure.dump``) holds every keyframe (stamp, odometry
pose, sonar points, altitude) and every pose factor the run pushed to ISAM2. Replaying it
gives loop-closure variants IDENTICAL input — the online run-to-run spread (thread timing,
dropped frames) does not enter an on/off comparison — at a fraction of a bag replay's cost.

usage:
  loop_closure_offline.py DUMP OUT.npz [--method off|probabilistic] [--try-interval N]
      [--confidence 0.99] [--min-pcm K] [--pcm-window 20] [--source-frames 5] [--null-per-attempt 5]
      [--icp-config FILE] [--sonar TILT_DEG,VFOV_DEG,HFOV_DEG,RMIN,RMAX] [--prior|--odom|--icp sigmas]
      [--base dump|odometry] [--nav-bias MODE:K --nav-dr TRAJ.npz] [--cov-scale S] [--log OUT.log]
      [--calibrate CAL.json] [--camera CAM.pkl [--camera-calibrate CAMCAL.json] [--camera-* ...]]

OUT.npz: t (keyframe stamps), pose (final x, y, theta per keyframe), online_pose (pose the run
had when the keyframe was dumped). No ground truth is read; score OUT.npz separately.

--calibrate fits the loop covariance scale (loop.covariance_scale) without ground truth: the
module attempts as usual — its null pool decides which registrations count — but inserts nothing,
so the graph stays the loop-free one and nothing depends on the scale being fitted. Every
keyframe is also registered against the nearest keyframe whose data it does not share
(LoopClosure.short_baseline). The innovation of that registration against the navigation alone
(the dump's non-robust factors: increments, heading and start priors — no sonar data) with that
graph's joint-marginal covariance gives the records; fit_cov_scale solves median NIS = median
chi2_3 over the pairs that pass the null test. CAL.json holds the records and the fit.
--camera adds the camera loop source (core/camera_place_recognition.py) as the node does, from the
per-keyframe camera inputs of scripts/camera_keyframes_offline.py (left image, roll and pitch, D),
matched to the dump's keyframes by stamp. --camera-calibrate writes what its numbers are fitted from,
without ground truth: loop.camera.ground_sigma first (consecutive keyframes, the dumped navigation's
relative pose, EM); with that gate the run's own null draws (no prior pool) and the relative scales of the
camera candidates the run met (for loop.camera.scale_sigma), and every keyframe registered against the
previous one with the two covariance parts apart (for loop.camera.covariance_scale:
innovation against the navigation alone as above, median NIS = median chi2_3 over the pairs whose
inlier count passes the camera null). Nothing is inserted while calibrating.
Loop factors of the dumped run (robust, keys not consecutive) are dropped — the point is to rerun
loop closure. A robust sequential factor (ssm.icp_robust_c) is rebuilt with its Cauchy kernel; dumps
written before the kernel was recorded kept no covariance for robust factors, so there every robust
factor is dropped.

Where the rebuild can differ from the run: every robust factor is read back as Cauchy (both
branches use Cauchy only — another kernel would be rebuilt wrongly without notice); landmark
factors are not dumped (a run with the semantic map on is a different graph); a non-robust
factor between non-consecutive keys is kept. Like the node, an ISAM2 update follows every
keyframe whose loop factors went in.
"""
import argparse
import json
import os
import pickle

import gtsam
import numpy as np

from stonefish_slam.core.factor_graph import FactorGraph
from stonefish_slam.core.localization import Localization
from stonefish_slam.core.camera_place_recognition import (CameraPlaceRecognition, Vocabulary, em_sigma,
                                                           fit_camera_covariance, ground_residuals, load_null_prior)
from stonefish_slam.core.loop_closure import LoopClosure, between_cov, fit_cov_scale
from stonefish_slam.core.scan_match_covariance import random_walk_covariance
from stonefish_slam.core.visual_odometry import CameraRig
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
    ap.add_argument('--min-pcm', type=int, default=None, help='override; default = derived from the window and confidence')
    ap.add_argument('--pcm-window', type=int, default=20)
    ap.add_argument('--source-frames', type=int, default=5)   # the node's loop.source_frames
    ap.add_argument('--null-per-attempt', type=int, default=5)
    ap.add_argument('--cov-scale', type=float, default=0.041)   # the node's loop.covariance_scale
    ap.add_argument('--calibrate', default='', help='CAL.json: fit the covariance scale (see the module doc)')
    ap.add_argument('--icp-config', default='')
    ap.add_argument('--sonar', default='30,20,130,0.5,40')
    ap.add_argument('--prior', default='0.1,0.1,0.01')
    ap.add_argument('--odom', default='0.2,0.2,0.02')
    ap.add_argument('--icp', default='0.1,0.1,0.01')
    ap.add_argument('--robust-c', type=float, default=3.0)
    ap.add_argument('--point-resolution', type=float, default=0.5)
    ap.add_argument('--log', default='')
    ap.add_argument('--camera', default='', help='per-keyframe camera inputs (scripts/camera_keyframes_offline.py): '
                                                 'the camera loop source joins, as in the node')
    ap.add_argument('--camera-vocabulary', default='', help="'' = the package's config/camera_vocabulary.npz")
    ap.add_argument('--camera-ground-sigma', type=float, default=0.503)   # the node's loop.camera.ground_sigma
    ap.add_argument('--camera-cov-scale', type=float, default=0.0369)     # the node's loop.camera.covariance_scale
    ap.add_argument('--camera-scale-sigma', type=float, default=0.129)    # the node's loop.camera.scale_sigma
    ap.add_argument('--camera-tolerance', type=float, default=1.0)        # the node's loop.camera.tolerance
    ap.add_argument('--camera-null-prior', default='', help="'' = the package's config/camera_null_prior.npz (the node's "
                                                            "loop.camera.null_prior), 'none' = no prior pool")
    ap.add_argument('--camera-top-k', type=int, default=5)                # the node's loop.camera.top_k
    ap.add_argument('--camera-xyz', default='0.30,-0.06,0.0')             # the node's loop.camera.camera_xyz
    ap.add_argument('--camera-rpy', default='1.0472,0.0,1.571')           # the node's loop.camera.camera_rpy
    ap.add_argument('--odom-noise-density', default='',
                    help="x,y,yaw — the node's odom_noise_density, D's covariance per entry ('' = the package's "
                         "config/slam.yaml; a run under a profile that overrides it, e.g. "
                         "config/v2_7_scenario_overrides.yaml, passes that profile's value)")
    ap.add_argument('--camera-calibrate', default='', help='CAMCAL.json: fit the camera\'s ground_sigma (gates the '
                                                           'run with --camera-ground-sigma 0) and covariance scale')
    ap.add_argument('--nav-bias', default='',
                    help='MODE:K — put realisation K of the eval-loc nav_bias MODE (constant | deviation, n 4, '
                         'seed 0) into the dumped navigation: odometry increments, heading priors, start prior '
                         'and initial values (fused graph: sequential ICP factors are the robust ones). Needs --nav-dr')
    ap.add_argument('--nav-dr', default='', help='npz with the run\'s recorded dead reckoning, key dead_reck__odom '
                                                 '(rows t x y z yaw)')
    ap.add_argument('--base', default='dump', choices=['dump', 'odometry'],
                    help='dump = the run\'s own sequential factors; odometry = replace them by the '
                         'odometry increments with --odom sigmas (a graph without scan matching)')
    a = ap.parse_args()
    assert not (a.calibrate or a.camera_calibrate) or (a.method == 'probabilistic' and not a.nav_bias
                                                       and a.base == 'dump'), \
        '--calibrate fits on the recorded navigation and the dumped graph'
    assert not a.camera_calibrate or a.camera, '--camera-calibrate needs --camera'

    kfs, factors = load(a.dump)
    by_key, dropped = {}, 0
    for f in factors:
        _, kind, keys, meas, cov, robust = f
        if robust and (cov is None or abs(keys[-1] - keys[0]) != 1):
            dropped += 1  # loop factors of the dumped run
            continue
        by_key.setdefault(max(keys), []).append(f)

    # Navigation as the graph sees it: the dumped keyframe poses, or the same with a bias realisation
    ks = sorted(kfs)
    assert all(kfs[k][1] == k for k in ks), 'dump keyframes indexed by their graph key'
    tk = {k: kfs[k][2] for k in ks}
    nav = {k: tuple(kfs[k][3]) for k in ks}
    bias_inc = bias_yaw = None
    if a.nav_bias:
        from stonefish_slam.eval import nav_bias as nb  # feat/eval-localization (this branch stacks on it)
        if a.base == 'dump':  # the only non-robust sequential factor of a key must be its navigation increment
            for fs in by_key.values():
                n = sum(1 for f in fs if f[1] != 'PriorFactorPose2' and not f[5] and abs(f[2][-1] - f[2][0]) == 1)
                assert n <= 1, 'non-robust sequential factors besides navigation: use --base odometry'
        mode, kk = a.nav_bias.split(':')
        traj_dr = np.asarray(np.load(a.nav_dr)['dead_reck__odom'], float)
        traj_b = nb.apply_nav_bias(traj_dr, nb.realisations(mode, 4, seed=0)[int(kk)])
        bias_yaw = lambda t: float(nb.wrap_angle(nb._pose_at(traj_b, t)[2] - nb._pose_at(traj_dr, t)[2]))  # noqa: E731
        bias_inc = lambda z, t0, t1: tuple(nb.biased_increment(z, traj_dr, traj_b, t0, t1))  # noqa: E731
        gap = max(np.hypot(*(np.asarray(kfs[k][3][:2]) - nb._pose_at(traj_dr, tk[k])[:2])) for k in ks)
        print('nav_bias', a.nav_bias, nb.realisations(mode, 4, seed=0)[int(kk)],
              'max |keyframe DR - nav-dr| %.3f m' % gap, flush=True)
        x0, y0, th0 = nav[ks[0]]
        nav = {ks[0]: (x0, y0, th0 + bias_yaw(tk[ks[0]]))}
        for a_, b_ in zip(ks[:-1], ks[1:]):
            z = gtsam.Pose2(*kfs[a_][3]).between(gtsam.Pose2(*kfs[b_][3]))
            zb = gtsam.Pose2(*bias_inc((z.x(), z.y(), z.theta()), tk[a_], tk[b_]))
            p = gtsam.Pose2(*nav[a_]).compose(zb)
            nav[b_] = (p.x(), p.y(), p.theta())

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
    camera, cam_cal = None, None
    if a.camera and a.method == 'probabilistic':
        camera, cam_cal = camera_source(a, kfs, nav, sig)
    if a.method == 'probabilistic':
        lc = LoopClosure(fg, loc, dict(horizontal_fov=np.radians(hfov), vertical_fov=np.radians(vfov),
                                       tilt=np.radians(tilt), range_min=rmin, range_max=rmax),
                         confidence=a.confidence,
                         min_pcm=10 ** 9 if a.calibrate or a.camera_calibrate else a.min_pcm,   # calibration: nothing goes in
                         pcm_window=a.pcm_window,
                         source_frames=a.source_frames, null_per_attempt=a.null_per_attempt,
                         cov_scale=a.cov_scale, camera=camera,
                         log=(lambda s: print(s, file=logf, flush=True)) if logf else (lambda s: None))

    def model_of(cov, robust):
        # 1-D = precisions of a diagonal model with a free direction (odom_heading_sigma)
        model = gtsam.noiseModel.Diagonal.Precisions(np.asarray(cov)) if np.ndim(cov) == 1 else \
            gtsam.noiseModel.Gaussian.Covariance(cov)
        if robust:  # sequential matching under its Cauchy kernel (value recorded in the dump)
            model = gtsam.noiseModel.Robust.Create(gtsam.noiseModel.mEstimator.Cauchy.Create(robust), model)
        return model

    online, causal, pairs = [], [], []  # causal = each keyframe's estimate right after its own update (real time)
    for k in sorted(kfs):
        key, t, dr, pose, points, alt = kfs[k][1:7]  # [7] = sonar image (newer dumps)
        assert key == len(fg.keyframes), f'keyframe {key} out of order'
        dr = nav[k]
        init = (gtsam.Pose2(*pose) if bias_inc is None else gtsam.Pose2(*dr)) if not fg.keyframes else \
            fg.keyframes[-1].pose.compose(gtsam.Pose2(*nav[k - 1]).between(gtsam.Pose2(*dr)))
        kf = _Keyframe(t, gtsam.Pose2(*dr), init, points)
        for _, kind, keys, meas, cov, robust in by_key.get(key, []):
            model = model_of(cov, robust)
            if bias_inc is not None and kind == 'PriorFactorPose2':
                # start prior -> the biased start; heading-only priors -> the biased heading
                meas = nav[keys[0]] if keys[0] == 0 else (meas[0], meas[1], meas[2] + bias_yaw(tk[keys[0]]))
            elif bias_inc is not None and not robust and abs(keys[-1] - keys[0]) == 1:
                meas = bias_inc(meas, tk[min(keys)], tk[max(keys)])  # a navigation increment
            if kind == 'PriorFactorPose2':
                fg.graph.add(gtsam.PriorFactorPose2(X(keys[0]), gtsam.Pose2(*meas), model))
            elif a.base == 'dump':
                fg.graph.add(gtsam.BetweenFactorPose2(X(keys[0]), X(keys[1]), gtsam.Pose2(*meas), model))
        if a.base == 'odometry' and key > 0:
            fg.graph.add(gtsam.BetweenFactorPose2(
                X(key - 1), X(key), gtsam.Pose2(*nav[k - 1]).between(gtsam.Pose2(*dr)), fg.odom_model))
        fg.values.insert(X(key), init)
        fg.update_graph(kf)
        online.append(pose)
        if lc is not None:
            if lc.on_keyframe(attempt=(fg.current_key % a.try_interval == 0), altitude=alt):
                fg.update_graph()   # as slam.py does after loop factors went in
            if a.calibrate:
                pr = lc.short_baseline(key, rng=np.random.default_rng(key))   # seeded: a rerun is identical
                if pr is not None:
                    pairs.append((key,) + pr)
        p = fg.keyframes[-1].pose
        causal.append((p.x(), p.y(), p.theta()))

    est = fg.isam.calculateEstimate()
    P = np.array([[est.atPose2(X(k)).x(), est.atPose2(X(k)).y(), est.atPose2(X(k)).theta()]
                  for k in range(len(fg.keyframes))])
    np.savez(a.out, t=np.array([kfs[k][2] for k in sorted(kfs)]), pose=P, online_pose=np.array(online),
             nav_pose=np.array([nav[k] for k in sorted(kfs)]), causal_pose=np.array(causal), nav_bias=a.nav_bias,
             counters=str(lc.counters if lc else {}))
    print('keyframes', len(P), 'dropped_robust_factors', dropped, 'counters', lc.counters if lc else {})
    if a.calibrate:
        calibrate(a.calibrate, lc, pairs, by_key, nav, tk, model_of)
    if a.camera_calibrate:
        calibrate_camera(a.camera_calibrate, camera, cam_cal, by_key, nav, tk, model_of)


def camera_source(a, kfs, nav, sig):
    """The camera loop source with every keyframe's entry (the node adds each at its keyframe; an
    entry is only read once its keyframe is the newest or older). With --camera-calibrate the floor-point
    noise is fitted here first (EM); it gates the run when --camera-ground-sigma is 0, otherwise that
    value does (one pooled over recordings), and the covariance scale is 1 (fitted afterwards). Each entry's
    D carries the navigation increment's covariance over |image - keyframe| (the node's odom_noise_density:
    --odom-noise-density, else the package's config/slam.yaml)."""
    C = pickle.load(open(a.camera, 'rb'))
    path = a.camera_vocabulary or os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config',
                                               'camera_vocabulary.npz')
    if a.odom_noise_density:
        density = sig(a.odom_noise_density)
    else:
        import yaml
        with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'slam.yaml')) as fh:
            density = yaml.safe_load(fh)['/**']['ros__parameters']['odom_noise_density']
    cam = CameraPlaceRecognition(Vocabulary.load(path), a.camera_ground_sigma,
                                 1.0 if a.camera_calibrate else a.camera_cov_scale,
                                 confidence=a.confidence, top_k=a.camera_top_k,
                                 scale_sigma=0.0 if a.camera_calibrate else a.camera_scale_sigma,
                                 tolerance=a.camera_tolerance, mount=[*sig(a.camera_xyz), *sig(a.camera_rpy)])
    if not a.camera_calibrate and a.camera_null_prior != 'none':   # calibration: the run's own draws only
        prior, why = load_null_prior(a.camera_null_prior or os.path.join(
            os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'camera_null_prior.npz'), cam)
        if prior is None:
            print('camera null prior not used:', why, flush=True)
        cam.use_null_prior(prior)
    cam.set_camera(C['K'], CameraRig(C['K'], C['width'], C['height'], [sig(a.camera_xyz)],
                                     [sig(a.camera_rpy)]).T_bc[0])
    by_t = {round(t, 3): n for n, t in enumerate(C['t'])}
    for k in sorted(kfs):
        n = by_t.get(round(kfs[k][2], 3))
        if n is not None:
            cam.add(k, C['gray'][n], C['altitude'][n], np.asarray(C['R_lb'][n]), gtsam.Pose2(*C['D'][n]),
                    random_walk_covariance(density, abs(C['t_img'][n] - C['t'][n])))
    print('camera entries', len(cam.entries), 'of', len(kfs), 'keyframes', 'null prior', len(cam.null_prior), flush=True)
    cal = None
    if a.camera_calibrate:
        ks, res = sorted(cam.entries), []
        for p, q in zip(ks[:-1], ks[1:]):
            if q != p + 1:
                continue
            ea, eb = cam.entries[p], cam.entries[q]
            z = ea['D'].inverse().compose(gtsam.Pose2(*nav[p]).between(gtsam.Pose2(*nav[q]))).compose(eb['D'])
            res.append(ground_residuals(ea['floor'], eb['floor'], np.array([z.x(), z.y(), z.theta()])))
        r = np.concatenate(res)
        sigma, share = em_sigma(r)
        cam.set_ground_sigma(a.camera_ground_sigma if a.camera_ground_sigma > 0 else sigma)
        cam.trace = []      # the relative scales of the candidates the module measures during the run
        cal = dict(ground_sigma_em=sigma, match_share=share, residuals=int(len(r)), pairs=len(res),
                   ground_sigma=cam.ground_sigma)
        print('CAMERA ground_sigma', json.dumps(cal), flush=True)
    return cam, cal


def nav_marginals(by_key, nav, model_of):
    """Marginals of the navigation alone: the dump's non-robust factors (no sonar data)."""
    g, v = gtsam.NonlinearFactorGraph(), gtsam.Values()
    for k, p in nav.items():
        v.insert(X(k), gtsam.Pose2(*p))
    for fs in by_key.values():
        for _, kind, keys, meas, cov, robust in fs:
            if robust:
                continue   # sonar (sequential matching): not navigation
            model = model_of(cov, robust)
            if kind == 'PriorFactorPose2':
                g.add(gtsam.PriorFactorPose2(X(keys[0]), gtsam.Pose2(*meas), model))
            else:
                g.add(gtsam.BetweenFactorPose2(X(keys[0]), X(keys[1]), gtsam.Pose2(*meas), model))
    return gtsam.Marginals(g, v)


def nav_prediction(marg, nav, j, i):
    """Navigation-alone prediction of keyframe i in keyframe j's frame and its joint-marginal covariance."""
    kv = gtsam.KeyVector()
    kv.append(X(j))
    kv.append(X(i))
    jm = marg.jointMarginalCovariance(kv)
    pred = gtsam.Pose2(*nav[j]).between(gtsam.Pose2(*nav[i]))
    return pred, between_cov(pred, jm.at(X(j), X(j)), jm.at(X(i), X(i)), jm.at(X(j), X(i)))


def calibrate(path, lc, pairs, by_key, nav, tk, model_of):
    """Records of the short-baseline pairs against the navigation alone, and the fitted scale."""
    marg = nav_marginals(by_key, nav, model_of)
    recs = []
    for i, j, z, ov, H, cov_rel, start in pairs:
        pred, cov_pred = nav_prediction(marg, nav, j, i)
        nu = gtsam.Pose2.Logmap(pred.between(gtsam.Pose2(*z)))
        recs.append(dict(key=int(i), tgt=int(j), src_t=float(tk[i]), tgt_t=float(tk[j]), ov=float(ov),
                         significant=bool(lc.significant(ov)), z=[float(x) for x in z],
                         start=[float(x) for x in start],
                         pred=[pred.x(), pred.y(), pred.theta()], nu=[float(x) for x in nu],
                         H=np.asarray(H).tolist(), cov_prior=np.asarray(cov_rel).tolist(),
                         cov_pred=np.asarray(cov_pred).tolist()))
    use = [(r['nu'], r['H'], r['cov_prior'], r['cov_pred']) for r in recs if r['significant']]
    res = dict(pairs=len(recs), significant=len(use), null_distinct=lc.null_distinct(), null_min=lc.null_min)
    if use:
        s, med, pred_only = fit_cov_scale(use, lc.box_k)
        res.update(scale=s, median_nis_at_scale=med, median_nis_prediction_only=pred_only)
    print('CALIBRATE', json.dumps(res), flush=True)
    res['records'] = recs
    with open(path, 'w') as fh:
        json.dump(res, fh, indent=1)


def calibrate_camera(path, cam, cal, by_key, nav, tk, model_of):
    """What the camera covariance's numbers are fitted from (scripts/camera_calibration_pool.py pools the
    recordings, core/camera_place_recognition.fit_camera_covariance): the run's own null draws; the camera
    candidates the module registered during the run and each keyframe against the previous one, each with its
    relative scale, the covariance's two parts apart and its innovation against the navigation alone. The fit
    printed here is this recording alone, against its own null."""
    traced = sorted({(i, j) for i, j, _, _ in (cam.trace or [])})
    cam.trace = None
    marg = nav_marginals(by_key, nav, model_of)

    def record(i, j):
        m = cam.measure_parts(i, j)
        if m is None:
            return None
        z, U, F, n, s = m
        pred, cov_pred = nav_prediction(marg, nav, j, i)
        nu = gtsam.Pose2.Logmap(pred.between(z))
        return dict(key=int(i), tgt=int(j), src_t=float(tk[i]), tgt_t=float(tk[j]), inliers=int(n), scale=float(s),
                    z=[z.x(), z.y(), z.theta()], pred=[pred.x(), pred.y(), pred.theta()], nu=[float(x) for x in nu],
                    cov_fit=(cam.ground_sigma ** 2 * U).tolist(), cov_split=np.asarray(F).tolist(),
                    cov_pred=np.asarray(cov_pred).tolist())
    recs = [r for r in (record(i, i - 1) for i in sorted(cam.entries) if i - 1 in cam.entries) if r is not None]
    candidates = [r for r in (record(i, j) for i, j in traced) if r is not None]   # the run's loop registrations
    res = dict(cal or {}, pairs=len(recs), null=len(cam.null), null_min=cam.null_min, alpha=cam.alpha,
               confidence=cam.confidence, conditions=cam.null_conditions(), candidates_measured=len(candidates))
    if len(cam.null) >= cam.null_min:
        sk, k, crit, steps = fit_camera_covariance(recs, candidates, list(cam.null), cam.alpha, cam.confidence)
        res.update(scale_sigma=sk, covariance_scale=k, critical=crit, steps=steps)
    print('CALIBRATE_CAMERA', json.dumps(res), flush=True)
    res.update(null_draws=[int(v) for v in cam.null], candidates=candidates, records=recs)
    with open(path, 'w') as fh:
        json.dump(res, fh, indent=1)


if __name__ == '__main__':
    main()
