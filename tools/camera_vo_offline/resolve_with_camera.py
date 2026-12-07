#!/usr/bin/env python3
"""Offline variant comparison (lock-policy.md rule 1): re-solve an online run's keyframe record
with and without the camera factor, the way the node does it (evaluation only).

  pairs  resolve_with_camera.py pairs <run>/kf.txt <out pairs.json>
         consecutive keyframe pairs (tgt = k-1, src = k) of the eval-loc lane's [INSTR] kf
         record, in the loop_pairs_offline.py format — its output gives the camera increment
         z = keyframes[k-1].pose.between(keyframes[k].pose) with covariance, ground-truth-free.
  solve  resolve_with_camera.py solve <run dir> <camera.json> [--alpha 756.4]
                                      [--bias constant,deviation --n-bias 4 --nav-bias-file F]
         (container: gtsam, rosbag2_py) the eval-loc node emulation 'L7n' of sim_eval_fusion.yaml —
         per keyframe ONE Gauss-Newton step from the navigation prediction with the position-only
         navigation increment (random walk q), the sequential ICP factor (point-to-line covariance
         x alpha, Cauchy 2.3849) and the absolute navigation heading unary (0.25 deg) — and the same
         plus the camera increment (its covariance x cov_scale, Cauchy 2.3849), and the camera's
         marginal heading only (the mono path's form). Keyframes without a record are filled from the
         navigation trajectory as ana_kf.py does. Scored against the ground truth with eval.trajectory
         (first-pose alignment, densified like publish_pose), full window and second half; the
         camera and navigation increment errors against the ground truth are printed (evaluation only).
         --bias: the same arms on the recorded navigation with the eval-loc lane's injected
         datasheet errors (stonefish_slam.eval.nav_bias, seed 0): every use of dead reckoning — the
         increments, the heading unary, the initial values and the poses between keyframes — takes
         the biased trajectory; improvement is against the biased dead reckoning of the same
         realisation.
         --outage 30,60 [--n-outage 4]: DVL bottom-lock loss as a test condition (dvl_outage: the
         node holds the last body velocity, IMU heading continues), start uniform over the keyframe
         window with seed 0. Arms: DR + camera (no sonar), DR + ICP, DR + ICP + camera with the
         profile's fixed navigation q, and
         the same with the navigation increments of the outage keyframes carrying no position
         information ('aware' — the node would need the DVL validity from dead reckoning). Scored on
         the full window and inside the outage (aligned at its start).

Limits of the emulation: the online node's ISAM2 also relinearises and smooths older keyframes;
both arms are emulated the same way, so the comparison is like for like. With --bias the ICP and
camera measurements (and their acceptance) are those of the unbiased recording.
"""
import importlib.util
import json
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))

Q = np.array([1.12e-3, 1.0e-3])     # sim_eval_fusion.yaml odom_noise_density x, y
HEADING_SIGMA = 4.36e-3             # sim_eval_fusion.yaml odom_heading_sigma
ROBUST_C = 2.3849
NO_INFO_VAR = 1e6                   # visual_odometry.NO_INFO_VAR
PAT = re.compile(r'(\w+)=([^ ]+)')
KEYS = ('N1_final_over_gtlen_pct', 'ate_rmse', 'ate_mean', 'yaw_rmse_deg', 'rte_10', 'rte_50', 'N2_mean_pct',
        'Rloc_0.5', 'Rloc_1.0')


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


def load_nav_bias(path):
    """stonefish_slam.eval.nav_bias (eval-loc lane); from a file until that branch is merged here."""
    try:
        from stonefish_slam.eval import nav_bias
        return nav_bias
    except ImportError:
        spec = importlib.util.spec_from_file_location('nav_bias', path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return mod


def dvl_outage(nav, t_start, length):
    """Our dead-reckoning node with the DVL invalid over [t_start, t_start + length] (lost bottom
    lock): it keeps the last valid body velocity (core/dead_reckoning.py send_odometry, the
    over-range branch) while the IMU heading keeps updating; afterwards the recorded increments
    resume from the displaced position. nav rows (t, x, y, z, yaw), increments rotated by the
    previous sample's heading as the node does."""
    nav = nav[np.r_[True, np.diff(nav[:, 0]) > 0]]
    t, psi = nav[:, 0], nav[:, 4]
    d = np.diff(nav[:, 1:3], axis=0)
    c, s = np.cos(psi[:-1]), np.sin(psi[:-1])
    body = np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]], 1)   # node's local step
    dt = np.diff(t)
    inside = (t[1:] > t_start) & (t[1:] <= t_start + length)
    j = np.argmax(inside) - 1                     # last step before the outage
    v = body[j] / dt[j]
    body[inside] = v * dt[inside, None]
    step = np.stack([c * body[:, 0] - s * body[:, 1], s * body[:, 0] + c * body[:, 1]], 1)
    out = nav.copy()
    out[1:, 1:3] = nav[0, 1:3] + np.cumsum(step, 0)
    return out


def solve(run, cam_json, alpha, bias_modes=(), n_bias=4, nav_bias_file=None, outages=(), n_outage=4):
    import gtsam
    from stonefish_slam.eval.bag_io import read_trajectories
    from stonefish_slam.eval.trajectory import evaluate, improvement_over_reference, wrap_angle
    recs = read_kf(f'{run}/kf.txt')
    cam = {(p['tgt_key'], p['src_key']): p for p in json.load(open(cam_json))['pairs']}
    tr = read_trajectories(f'{run}/bag', ['/bluerov2/odometry', '/dead_reck/odom'])
    gt = tr['/bluerov2/odometry'][np.argsort(tr['/bluerov2/odometry'][:, 0])]
    nav0 = tr['/dead_reck/odom'][np.argsort(tr['/dead_reck/odom'][:, 0])]

    def pose_fn(nav):
        nyaw = np.unwrap(nav[:, 4])

        def f(t):
            return gtsam.Pose2(float(np.interp(t, nav[:, 0], nav[:, 1])), float(np.interp(t, nav[:, 0], nav[:, 2])),
                               float(np.interp(t, nav[:, 0], nyaw)))
        return f

    # a keyframe whose scan-match initialisation failed logs no record; the node then adds the
    # navigation factor alone — fill it from the navigation trajectory as ana_kf.py does
    nav_pose0 = pose_fn(nav0)
    stamp = {}
    for r in recs:
        stamp[r['src']], stamp[r['tgt']] = r['t_src'], r['t_tgt']
    have = {r['src'] for r in recs}
    for k in range(recs[0]['tgt'] + 1, recs[-1]['src'] + 1):
        if k not in have and k in stamp and (k - 1) in stamp:
            z = nav_pose0(stamp[k - 1]).between(nav_pose0(stamp[k]))
            recs.append(dict(src=k, tgt=k - 1, t_src=stamp[k], t_tgt=stamp[k - 1], nav=np.array([z.x(), z.y(), z.theta()]),
                             icp=np.full(3, np.nan), acc=0, lcov=None))
    recs.sort(key=lambda r: r['src'])
    ks = [recs[0]['tgt']] + [r['src'] for r in recs]
    assert ks == list(range(ks[0], ks[-1] + 1)), 'missing keyframe records (no stamp to fill from)'

    def p2(v):
        return gtsam.Pose2(float(v[0]), float(v[1]), float(v[2]))

    def cauchy_w(r, I):
        return ROBUST_C ** 2 / (ROBUST_C ** 2 + r @ I @ r)

    def live(nav_pose, nav_inc, use_cam, yaw_only=False, no_info=(), use_icp=True):
        """no_info: record indices whose navigation increment carries no position information
        (the DVL was invalid inside the keyframe interval and the node is told so)."""
        rows = [(recs[0]['t_tgt'], 0.0, 0.0, 0.0, 0.0)]
        pose = gtsam.Pose2()
        h0 = nav_pose(recs[0]['t_tgt']).theta()
        n_cam = 0
        for i, (r, zv) in enumerate(zip(recs, nav_inc)):
            zn = p2(zv)
            has_icp = use_icp and r['acc'] and np.all(np.isfinite(r['icp'])) and r['lcov'] is not None
            c = cam.get((r['tgt'], r['src']))
            has_cam = use_cam and c is not None and c['z'] is not None
            if not (has_icp or has_cam):                  # as ana_kf.py L7n: navigation alone
                pose = pose.compose(zn)
                rows.append((r['t_src'], pose.x(), pose.y(), 0.0, pose.theta()))
                continue
            d0 = zn                                       # new keyframe starts at the navigation prediction
            In = np.diag([1.0 / (Q[0] ** 2 * (r['t_src'] - r['t_tgt'])),
                          1.0 / (Q[1] ** 2 * (r['t_src'] - r['t_tgt'])), 0.0])   # position-only increment
            if i in no_info:                              # NO_INFO_VAR of visual_odometry (the mono path)
                In = np.diag([1.0 / NO_INFO_VAR, 1.0 / NO_INFO_VAR, 0.0])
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

    def densify(kf, nav_pose):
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

    def kf_yaw_split(kf, n=21):
        """Keyframe heading error split into its slow part (moving mean over n keyframes, ~40 s)
        and the rest, RMS in degrees: the slow part is what rotates the stacked displacements."""
        e = np.degrees(wrap_angle(np.array([k[4] - np.interp(k[0], gt[:, 0], gy) for k in kf])))
        e = e - e[0]
        slow = np.convolve(e, np.ones(n) / n, mode='same')
        return [float(np.sqrt(np.mean(slow ** 2))), float(np.sqrt(np.mean((e - slow) ** 2)))]

    t_mid = recs[len(recs) // 2]['t_tgt']        # second half, as the eval-loc table reports it
    arms = (('L7n_base', False, False), ('L7n_camera', True, False), ('L7n_camera_yaw', True, True))

    def run_arms(nav, nav_inc, halves=True):
        nav_pose = pose_fn(nav)
        m_nav = evaluate(nav, gt)['first']       # same windows as ana_kf.py (recorded nav at full rate)
        res = {'dr_input': {k: m_nav[k] for k in KEYS}}
        if halves:
            m_nav2 = evaluate(nav, gt, t0=t_mid)['first']
            res['dr_input_2nd'] = {k: m_nav2[k] for k in KEYS}
        for name, use, yaw_only in arms:
            kf, n_cam = live(nav_pose, nav_inc, use, yaw_only)
            traj = densify(kf, nav_pose)
            m = evaluate(traj, gt)['first']
            res[name] = dict(n_camera_factors=n_cam, kf_yaw_rmse_deg=kf_yaw(kf), kf_yaw_slow_fast_deg=kf_yaw_split(kf),
                             improvement_over_dr=improvement_over_reference(m, m_nav), **{k: m[k] for k in KEYS})
            if halves:
                m2 = evaluate(traj, gt, t0=t_mid)['first']
                res[name + '_2nd'] = dict(improvement_over_dr=improvement_over_reference(m2, m_nav2),
                                          **{k: m2[k] for k in KEYS})
        return res

    out = run_arms(nav0, [r['nav'] for r in recs])

    if bias_modes:
        nb = load_nav_bias(nav_bias_file)
        out['bias'] = {}
        for mode in bias_modes:
            per = []
            for k, b in enumerate(nb.realisations(mode, n_bias, seed=0)):
                nav_b = nb.apply_nav_bias(nav0, b)
                inc_b = [nb.biased_increment(r['nav'], nav0, nav_b, r['t_tgt'], r['t_src']) for r in recs]
                res = run_arms(nav_b, inc_b, halves=False)
                res['realisation'] = b
                per.append(res)
            summ = {}
            for arm in ('dr_input',) + tuple(a[0] for a in arms):
                cols = KEYS + (('improvement_over_dr', 'kf_yaw_rmse_deg') if arm != 'dr_input' else ())
                summ[arm] = {c: [float(np.mean([p[arm][c] for p in per])), float(np.min([p[arm][c] for p in per])),
                                 float(np.max([p[arm][c] for p in per]))] for c in cols}
            out['bias'][mode] = dict(mean_min_max=summ, realisations=per)

    if outages:
        nb = load_nav_bias(nav_bias_file)            # its biased_increment carries any trajectory change
        t0, t1 = recs[0]['t_tgt'], recs[-1]['t_src']
        out['outage'] = {}
        # (name, camera, camera heading only, outage-aware navigation, sonar ICP)
        o_arms = (('DR_camera', True, False, False, False), ('DR_camera_aware', True, False, True, False),
                  ('DR_ICP', False, False, False, True), ('DR_ICP_camera', True, False, False, True),
                  ('DR_ICP_aware', False, False, True, True), ('DR_ICP_camera_aware', True, False, True, True),
                  ('DR_ICP_camera_yaw_aware', True, True, True, True))
        for L in outages:
            starts = np.random.default_rng(0).uniform(t0, t1 - L, n_outage)   # test condition, seed 0
            per = []
            for ts in starts:
                nav_o = dvl_outage(nav0, ts, L)
                inc_o = [nb.biased_increment(r['nav'], nav0, nav_o, r['t_tgt'], r['t_src']) for r in recs]
                no_info = {i for i, r in enumerate(recs) if r['t_src'] > ts and r['t_tgt'] < ts + L}
                nav_pose = pose_fn(nav_o)
                m_nav = evaluate(nav_o, gt)['first']
                w_nav = evaluate(nav_o, gt, ts, ts + L)['first']   # drift grown inside the outage (aligned at its start)
                res = dict(t_start=float(ts - t0), n_keyframes_in_outage=len(no_info),
                           dr_input={k: m_nav[k] for k in KEYS}, dr_input_outage={k: w_nav[k] for k in KEYS})
                for name, use, yaw_only, aware, icp in o_arms:
                    kf, n_cam = live(nav_pose, inc_o, use, yaw_only, no_info if aware else (), icp)
                    traj = densify(kf, nav_pose)
                    m = evaluate(traj, gt)['first']
                    w = evaluate(traj, gt, ts, ts + L)['first']
                    res[name] = dict(improvement_over_dr=improvement_over_reference(m, m_nav),
                                     improvement_in_outage=improvement_over_reference(w, w_nav),
                                     outage_ate_mean=w['ate_mean'], **{k: m[k] for k in KEYS})
                per.append(res)
            summ = {}
            for arm in ('dr_input',) + tuple(a[0] for a in o_arms):
                cols = KEYS + (('improvement_over_dr', 'improvement_in_outage', 'outage_ate_mean')
                               if arm != 'dr_input' else ())
                summ[arm] = {c: [float(np.mean([p[arm][c] for p in per])), float(np.min([p[arm][c] for p in per])),
                                 float(np.max([p[arm][c] for p in per]))] for c in cols}
            summ['dr_input_outage_ate_mean'] = [float(np.mean([p['dr_input_outage']['ate_mean'] for p in per]))]
            out['outage'][str(L)] = dict(mean_min_max=summ, realisations=per)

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
    print(json.dumps(out, indent=1, default=float))


def _opt(name, default):
    return sys.argv[sys.argv.index(name) + 1] if name in sys.argv else default


if __name__ == '__main__':
    if sys.argv[1] == 'pairs':
        pairs(sys.argv[2], sys.argv[3])
    else:
        modes = tuple(m for m in _opt('--bias', '').split(',') if m)
        outs = tuple(float(v) for v in _opt('--outage', '').split(',') if v)
        solve(sys.argv[2], sys.argv[3], float(_opt('--alpha', 756.4)), modes, int(_opt('--n-bias', 4)),
              _opt('--nav-bias-file', None), outs, int(_opt('--n-outage', 4)))
