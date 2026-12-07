#!/usr/bin/env python3
"""Offline variant comparison (lock-policy.md rule 1): re-solve an online run's keyframe record
with and without the camera factor, the way the node does it (evaluation only).

  pairs  resolve_with_camera.py pairs <run>/kf.txt <out pairs.json>
         consecutive keyframe pairs (tgt = k-1, src = k) of the eval-loc lane's [INSTR] kf
         record, in the loop_pairs_offline.py format — its output gives the camera increment
         z = keyframes[k-1].pose.between(keyframes[k].pose) with covariance, ground-truth-free.
  solve  resolve_with_camera.py solve <run dir> <camera.json> [--alpha 756.4]
         (container: gtsam, rosbag2_py) the eval-loc node emulation 'L7n' of sim_eval_fusion.yaml —
         per keyframe ONE Gauss-Newton step from the navigation prediction with the position-only
         navigation increment (random walk q), the sequential ICP factor (point-to-line covariance
         x alpha, Cauchy 2.3849) and the absolute navigation heading unary (0.25 deg) — and the same
         plus the camera increment (its covariance x cov_scale, Cauchy 2.3849), and the camera's
         marginal heading only (the mono path's form). Keyframes without a record are filled from the
         navigation trajectory as ana_kf.py does. Scored against the ground truth with eval.trajectory
         (first-pose alignment, densified like publish_pose), full window and second half; the
         camera and navigation increment errors against the ground truth are printed (evaluation only).

Limits of the emulation: the online node's ISAM2 also relinearises and smooths older keyframes;
both arms are emulated the same way, so the comparison is like for like.
"""
import json
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))

Q = np.array([1.12e-3, 1.0e-3])     # sim_eval_fusion.yaml odom_noise_density x, y
HEADING_SIGMA = 4.36e-3             # sim_eval_fusion.yaml odom_heading_sigma
ROBUST_C = 2.3849
PAT = re.compile(r'(\w+)=([^ ]+)')


def read_kf(path):
    recs = []
    for line in open(path):
        d = dict(PAT.findall(line))
        if 'src' not in d:
            continue

        def v3(k):
            return np.array([float(x) for x in d[k].split(',')])

        def c6(k):
            c = [float(x) for x in d[k].split(',')]
            if not np.all(np.isfinite(c)):
                return None
            return np.array([[c[0], c[1], c[2]], [c[1], c[3], c[4]], [c[2], c[4], c[5]]])
        recs.append(dict(src=int(d['src']), tgt=int(d['tgt']), t_src=int(d['t_src']) * 1e-9,
                         t_tgt=int(d['t_tgt']) * 1e-9, nav=v3('nav'), icp=v3('icp'), acc=int(d['accepted']),
                         lcov=c6('lcov')))
    return sorted(recs, key=lambda r: r['src'])


def pairs(kf, out):
    recs = read_kf(kf)
    json.dump(dict(about=f'consecutive keyframe pairs of {kf}',
                   pairs=[dict(src_key=r['src'], tgt_key=r['tgt'], src_t=r['t_src'], tgt_t=r['t_tgt']) for r in recs]),
              open(out, 'w'), indent=1)
    print('pairs', len(recs))


def solve(run, cam_json, alpha):
    import gtsam
    from stonefish_slam.eval.bag_io import read_trajectories
    from stonefish_slam.eval.trajectory import evaluate, improvement_over_reference, wrap_angle
    recs = read_kf(f'{run}/kf.txt')
    cam = {(p['tgt_key'], p['src_key']): p for p in json.load(open(cam_json))['pairs']}
    tr = read_trajectories(f'{run}/bag', ['/bluerov2/odometry', '/dead_reck/odom'])
    gt = tr['/bluerov2/odometry'][np.argsort(tr['/bluerov2/odometry'][:, 0])]
    nav = tr['/dead_reck/odom'][np.argsort(tr['/dead_reck/odom'][:, 0])]
    nyaw = np.unwrap(nav[:, 4])

    def nav_pose(t):
        return gtsam.Pose2(float(np.interp(t, nav[:, 0], nav[:, 1])), float(np.interp(t, nav[:, 0], nav[:, 2])),
                           float(np.interp(t, nav[:, 0], nyaw)))

    # a keyframe whose scan-match initialisation failed logs no record; the node then adds the
    # navigation factor alone — fill it from the navigation trajectory as ana_kf.py does
    stamp = {}
    for r in recs:
        stamp[r['src']], stamp[r['tgt']] = r['t_src'], r['t_tgt']
    have = {r['src'] for r in recs}
    for k in range(recs[0]['tgt'] + 1, recs[-1]['src'] + 1):
        if k not in have and k in stamp and (k - 1) in stamp:
            z = nav_pose(stamp[k - 1]).between(nav_pose(stamp[k]))
            recs.append(dict(src=k, tgt=k - 1, t_src=stamp[k], t_tgt=stamp[k - 1], nav=np.array([z.x(), z.y(), z.theta()]),
                             icp=np.full(3, np.nan), acc=0, lcov=None))
    recs.sort(key=lambda r: r['src'])
    ks = [recs[0]['tgt']] + [r['src'] for r in recs]
    assert ks == list(range(ks[0], ks[-1] + 1)), 'missing keyframe records (no stamp to fill from)'

    def p2(v):
        return gtsam.Pose2(float(v[0]), float(v[1]), float(v[2]))

    def cauchy_w(r, I):
        return ROBUST_C ** 2 / (ROBUST_C ** 2 + r @ I @ r)

    def live(use_cam, yaw_only=False):
        rows = [(recs[0]['t_tgt'], 0.0, 0.0, 0.0, 0.0)]
        pose = gtsam.Pose2()
        h0 = nav_pose(recs[0]['t_tgt']).theta()
        n_cam = 0
        for r in recs:
            zn = p2(r['nav'])
            has_icp = r['acc'] and np.all(np.isfinite(r['icp'])) and r['lcov'] is not None
            c = cam.get((r['tgt'], r['src']))
            has_cam = use_cam and c is not None and c['z'] is not None
            if not (has_icp or has_cam):                  # as ana_kf.py L7n: navigation alone
                pose = pose.compose(zn)
                rows.append((r['t_src'], pose.x(), pose.y(), 0.0, pose.theta()))
                continue
            d0 = zn                                       # new keyframe starts at the navigation prediction
            In = np.diag([1.0 / (Q[0] ** 2 * (r['t_src'] - r['t_tgt'])),
                          1.0 / (Q[1] ** 2 * (r['t_src'] - r['t_tgt'])), 0.0])   # position-only increment
            rn = np.asarray(gtsam.Pose2.Logmap(zn.between(d0)))
            A, b = In.copy(), In @ rn
            if has_icp:
                zi = p2(r['icp'])
                Ii = np.linalg.inv(alpha * r['lcov'])
                ri = np.asarray(gtsam.Pose2.Logmap(zi.between(d0)))
                w = cauchy_w(ri, Ii)
                A, b = A + w * Ii, b + w * Ii @ ri
            if has_cam:
                zc = p2(c['z'])
                Ic = np.linalg.inv(np.array(c['cov']))
                if yaw_only:                              # the mono path's form: marginal heading only
                    Ic = np.diag([0.0, 0.0, 1.0 / c['cov'][2][2]])
                rc = np.asarray(gtsam.Pose2.Logmap(zc.between(d0)))
                w = cauchy_w(rc, Ic)
                A, b = A + w * Ic, b + w * Ic @ rc
                n_cam += 1
            h_k = nav_pose(r['t_src']).theta() - h0          # absolute heading unary (chain starts at identity)
            rh = float(wrap_angle(pose.theta() + d0.theta() - h_k))
            A = A + np.diag([0.0, 0.0, 1.0 / HEADING_SIGMA ** 2])
            b = b + np.array([0.0, 0.0, rh / HEADING_SIGMA ** 2])
            xi = -np.linalg.solve(A, b)
            pose = pose.compose(d0.compose(gtsam.Pose2.Expmap(xi)))
            rows.append((r['t_src'], pose.x(), pose.y(), 0.0, pose.theta()))
        return np.array(rows), n_cam

    def densify(kf):
        out = []
        for i in range(len(kf)):
            t0 = kf[i][0]
            t1 = kf[i + 1][0] if i + 1 < len(kf) else t0 + 1e-9
            xk = gtsam.Pose2(kf[i][1], kf[i][2], kf[i][4])
            n0 = nav_pose(t0)
            for t in np.arange(t0, t1, 0.1):
                p = xk.compose(n0.between(nav_pose(t)))
                out.append((t, p.x(), p.y(), 0.0, p.theta()))
        return np.array(out)

    gy = np.unwrap(gt[:, 4])

    def kf_yaw(kf):
        e = np.array([wrap_angle(k[4] - np.interp(k[0], gt[:, 0], gy)) for k in kf])
        return float(np.degrees(np.sqrt(np.mean(wrap_angle(e - e[0]) ** 2))))

    keys = ('N1_final_over_gtlen_pct', 'ate_rmse', 'ate_mean', 'yaw_rmse_deg', 'rte_10', 'N2_mean_pct', 'Rloc_0.5', 'Rloc_1.0')
    t_mid = recs[len(recs) // 2]['t_tgt']        # second half, as the eval-loc table reports it
    m_nav = evaluate(nav, gt)['first']           # same windows as ana_kf.py (recorded nav at full rate)
    m_nav2 = evaluate(nav, gt, t0=t_mid)['first']
    out = {'dr_input': {k: m_nav[k] for k in keys}, 'dr_input_2nd': {k: m_nav2[k] for k in keys}}
    for name, use, yaw_only in (('L7n_base', False, False), ('L7n_camera', True, False),
                                ('L7n_camera_yaw', True, True)):
        kf, n_cam = live(use, yaw_only)
        m = evaluate(densify(kf), gt)['first']
        m2 = evaluate(densify(kf), gt, t0=t_mid)['first']
        out[name] = dict(n_camera_factors=n_cam, kf_yaw_rmse_deg=kf_yaw(kf),
                         improvement_over_dr=improvement_over_reference(m, m_nav), **{k: m[k] for k in keys})
        out[name + '_2nd'] = dict(improvement_over_dr=improvement_over_reference(m2, m_nav2), **{k: m2[k] for k in keys})
    # evaluation only: camera and navigation increments against the ground-truth increment
    def gt_pose(t):
        return gtsam.Pose2(float(np.interp(t, gt[:, 0], gt[:, 1])), float(np.interp(t, gt[:, 0], gt[:, 2])),
                           float(np.interp(t, gt[:, 0], gy)))
    ec, en, nees = [], [], []
    for r in recs:
        c = cam.get((r['tgt'], r['src']))
        zt = gt_pose(r['t_tgt']).between(gt_pose(r['t_src']))
        en.append(np.asarray(gtsam.Pose2.Logmap(zt.between(p2(r['nav'])))))
        if c is not None and c['z'] is not None:
            e = np.asarray(gtsam.Pose2.Logmap(zt.between(p2(c['z']))))
            ec.append(e)
            nees.append(float(e @ np.linalg.solve(np.array(c['cov']), e)))
    ec, en = np.array(ec), np.array(en)

    def stats(e, f):
        return [float(f(e[:, 0])), float(f(e[:, 1])), float(np.degrees(f(e[:, 2])))]
    rms = lambda v: np.sqrt(np.mean(v ** 2))  # noqa: E731
    out['increment_error_gt'] = dict(camera_mean_x_y_deg=stats(ec, np.mean), camera_rms_x_y_deg=stats(ec, rms),
                                     camera_nees_median=float(np.median(nees)), nav_rms_x_y_deg=stats(en, rms),
                                     nav_mean_x_y_deg=stats(en, np.mean))
    out.update(run=run, n_keyframe_pairs=len(recs), alpha=alpha,
               camera_measured=sum(1 for p in cam.values() if p['z'] is not None))
    print(json.dumps(out, indent=1))


if __name__ == '__main__':
    if sys.argv[1] == 'pairs':
        pairs(sys.argv[2], sys.argv[3])
    else:
        alpha = float(sys.argv[sys.argv.index('--alpha') + 1]) if '--alpha' in sys.argv else 756.4
        solve(sys.argv[2], sys.argv[3], alpha)
