#!/usr/bin/env python3
"""V4 of tracks/cam-a.md Part B: camera VO against ground truth on a recorded sim bag.

PRIVILEGED (evaluation only): ground-truth odometry and the scene mesh are read here
to score the runtime module `stonefish_slam/core/visual_odometry.py`, which itself
sees only images, CameraInfo and the camera mounts.

For keyframe pairs (A, B = A + gap seconds, A every `every` seconds):
  - stereo VO (left+right at A, left at B) and mono yaw (left A, left B),
  - ground-truth body increment from /bluerov2/odometry (world_ned <- body FRD),
  - error, NEES (3-DoF stereo, 1-DoF mono yaw), scale ratio |t_vo| / |t_gt|,
  - stereo disparity against the mesh-raycast disparity at A (depth/scale bias check),
  - left/right header-stamp offset and the body speed (desync effect),
  - 'stereo_comp': the same stereo VO with the right camera placed where it was at the
    right image's stamp (`right_from_left`). The twist here comes from the GT track as
    a stand-in for dead reckoning's (this bag's DR is GT-grade: DVL noise 0.0015 m/s);
    the runtime node takes it from DR.
  - 'stereo_oct': 'stereo_comp' with ORB per-octave noise scales (the runtime default).

usage: eval_vo_bag.py <db3> <scene mesh .obj | world_ned .ply> <out.json> [gap_s=1.5] [every_s=3.0]
"""
import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', '..', 'stonefish_slam', 'core'))
from scene_gt import Db3, GtTrack, Raycaster, image_array, load_scene_mesh, stamp_s  # noqa: E402
import visual_odometry as vom  # noqa: E402

CAMS = ((0.30, -0.06, 0.0), (0.30, 0.06, 0.0))      # bluerov2.scn stereo left, right
RPY = (1.0472, 0.0, 1.571)
SCENE = dict(scale=1.5, xyz=(0.0, 0.0, 10.0))       # world_infrastructure.scn <static>
VARIANTS = ('stereo', 'stereo_comp', 'stereo_oct')   # plain / + desync / + desync + octave weights


def index(db, topic):
    tid, typ = db.topics[topic]
    rows = np.array(list(db.con.execute(
        'select id, timestamp from messages where topic_id=? order by timestamp', (tid,))), np.int64)
    return rows, typ


def fetch(db, row_id, typ):
    d = next(db.con.execute('select data from messages where id=?', (int(row_id),)))[0]
    return db.ts.deserialize_cdr(d, typ)


def gt_increment(gt, ta, tb):
    Ra, pa = gt.pose(ta)
    Rb, pb = gt.pose(tb)
    R = Ra.T @ Rb
    t = Ra.T @ (pb - pa)
    return np.array([t[0], t[1], np.arctan2(R[1, 0], R[0, 0])])


def twist(gt, t, h=0.025):
    """Body-frame linear and angular velocity from the GT track (stand-in for DR's twist)."""
    R0, p0 = gt.pose(t - h)
    R1, p1 = gt.pose(t + h)
    Rm, _ = gt.pose(t)
    w, _ = cv2.Rodrigues(R0.T @ R1)
    return Rm.T @ (p1 - p0) / (2 * h), w.ravel() / (2 * h)


def depth_check(vo, rc, gt, left, right, ts, K, baseline, T_rl):
    """Measured disparity against the raycast disparity for row-consistent stereo
    matches at A: synchronous rectified prediction, and the prediction with the right
    camera where it was at the right image's stamp (T_rl)."""
    pl, dl, _ = vo.features(left)
    pr, dr, _ = vo.features(right)
    il, ir = vo._match(dl, dr)
    if len(il) < 6:
        return None
    keep, sigma = vom.stereo_rows(pl[il], pr[ir])
    ul, ur = pl[il[keep]], pr[ir[keep]]
    R_wb, p_wb = gt.pose(ts)
    R_bc = vom.rpy_matrix(*RPY)
    ray = np.c_[(ul - K[:2, 2]) / [K[0, 0], K[1, 1]], np.ones(len(ul))]
    norm = np.linalg.norm(ray, axis=1)
    o = p_wb + R_wb @ np.asarray(CAMS[0])
    t_hit, _ = rc.cast(np.broadcast_to(o, ray.shape).copy(), (ray / norm[:, None]) @ (R_wb @ R_bc).T)
    z = t_hit / norm
    ok = np.isfinite(z) & (z > 0)
    if not ok.any():
        return None
    d_meas = ul[ok, 0] - ur[ok, 0]
    d_gt = K[0, 0] * baseline / z[ok]
    Pr = (ray[ok] * z[ok, None]) @ T_rl[:3, :3].T + T_rl[:3, 3]
    d_desync = ul[ok, 0] - (K[0, 0] * Pr[:, 0] / Pr[:, 2] + K[0, 2])

    def mad(x):
        return float(1.4826 * np.median(np.abs(x - np.median(x))))
    return dict(n=int(ok.sum()), sigma_px=sigma,
                ratio_median=float(np.median(d_meas / d_gt)),
                diff_median_px=float(np.median(d_meas - d_gt)), diff_mad_px=mad(d_meas - d_gt),
                diff_desync_median_px=float(np.median(d_meas - d_desync)),
                diff_desync_mad_px=mad(d_meas - d_desync),
                z_median=float(np.median(z[ok])))


def main():
    db_path, mesh, out = sys.argv[1:4]
    gap = float(sys.argv[4]) if len(sys.argv) > 4 else 1.5
    every = float(sys.argv[5]) if len(sys.argv) > 5 else 3.0
    db = Db3(db_path)
    gt = GtTrack(db)
    if mesh.endswith('.ply'):          # eval dataset ground truth: already in world_ned
        import open3d as o3d
        m = o3d.io.read_triangle_mesh(mesh)
        V, F = np.asarray(m.vertices, np.float64), np.asarray(m.triangles, np.int64)
    else:                              # archived bag: the Stonefish <static> mesh and its placement
        V, F = load_scene_mesh(mesh, SCENE['scale'], SCENE['xyz'])
    rc = Raycaster(V, F)
    info = next(db.messages('/bluerov2/stereo/left/camera_info'))[1]
    rig = vom.CameraRig(info.k, info.width, info.height, CAMS, (RPY, RPY))
    vo = vom.VisualOdometry(rig, octave_weights=False)
    vo_oct = vom.VisualOdometry(rig, octave_weights=True)
    mono = vom.CameraRig(info.k, info.width, info.height, [CAMS[0]], [RPY])
    vo_mono = vom.VisualOdometry(mono)
    L, typ = index(db, '/bluerov2/stereo/left/image_color')
    Rr, _ = index(db, '/bluerov2/stereo/right/image_color')
    tL = L[:, 1] * 1e-9
    tR = Rr[:, 1] * 1e-9
    rows = []
    a = tL[0] + 1.0
    while a + gap < tL[-1]:
        ia = int(np.argmin(np.abs(tL - a)))
        ib = int(np.argmin(np.abs(tL - (tL[ia] + gap))))
        ir = int(np.argmin(np.abs(tR - tL[ia])))
        a += every
        ma, mb, mr = fetch(db, L[ia, 0], typ), fetch(db, L[ib, 0], typ), fetch(db, Rr[ir, 0], typ)
        ta, tb, tr = stamp_s(ma.header), stamp_s(mb.header), stamp_s(mr.header)
        la, lb, ra = image_array(ma), image_array(mb), image_array(mr)
        truth = gt_increment(gt, ta, tb)
        v_body, w_body = twist(gt, ta)
        T_rl = vom.right_from_left(rig.T_bc[0], rig.T_bc[1], vom.twist_motion(v_body, w_body, tr - ta))
        rec = dict(ta=ta, tb=tb, dt_lr=tr - ta, gt=truth.tolist(), v_body=v_body.tolist(),
                   w_body=w_body.tolist())
        for key, v_, T in (('stereo', vo, None), ('stereo_comp', vo, T_rl), ('stereo_oct', vo_oct, T_rl)):
            s = v_.stereo_motion(la, ra, lb, T)
            rec[key] = {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in s.items()}
            if s['ok']:
                e = s['xyyaw'] - truth
                e[2] = (e[2] + np.pi) % (2 * np.pi) - np.pi
                rec[key].update(err=e.tolist(), nees=float(e @ np.linalg.solve(s['cov'], e)),
                                scale=float(np.linalg.norm(s['xyyaw'][:2]) / max(np.linalg.norm(truth[:2]), 1e-9)))
        m = vo_mono.mono_motion(la, lb)
        rec['mono'] = {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in m.items()}
        if m['ok']:
            ey = (m['xyyaw'][2] - truth[2] + np.pi) % (2 * np.pi) - np.pi
            rec['mono'].update(err_yaw=float(ey), nees=float(ey ** 2 / m['cov'][2, 2]))
        rec['depth'] = depth_check(vo, rc, gt, la, ra, ta, rig.K, rig.baseline, T_rl)
        rows.append(rec)
        if len(rows) % 25 == 0:
            print(len(rows), 'pairs', flush=True)
    summary = summarize(rows)
    summary['time_offset'] = time_offset(rows, gt)
    json.dump(dict(summary=summary, gap=gap, every=every, pairs=rows), open(out, 'w'), indent=1)
    print(json.dumps(summary, indent=1))


def time_offset(rows, gt):
    """Image-stamp offset tau against the GT track: the tau for which the camera's yaw
    increments best match GT over (ta + tau, tb + tau); then the stereo scores again
    with the shifted truth. A camera that is rendered or stamped late shows up here."""
    taus = np.arange(-0.30, 0.3001, 0.005)
    mono = [(r['ta'], r['tb'], r['mono']['xyyaw'][2]) for r in rows if r['mono']['ok']]
    if len(mono) < 5:
        return None

    def cost(tau):
        e = [(y - gt_increment(gt, a + tau, b + tau)[2] + np.pi) % (2 * np.pi) - np.pi for a, b, y in mono]
        return float(np.median(np.abs(e)))
    c = np.array([cost(x) for x in taus])
    tau = float(taus[int(np.argmin(c))])
    out = dict(tau_s=tau, mono_yaw_err_median_deg_at_tau=float(np.degrees(c.min())),
               mono_yaw_err_median_deg_at_0=float(np.degrees(cost(0.0))))
    for key in VARIANTS:
        E, N = [], []
        for r in rows:
            s = r[key]
            if not s['ok']:
                continue
            e = np.array(s['xyyaw']) - gt_increment(gt, r['ta'] + tau, r['tb'] + tau)
            e[2] = (e[2] + np.pi) % (2 * np.pi) - np.pi
            E.append(e)
            N.append(float(e @ np.linalg.solve(np.array(s['cov']), e)))
        if E:
            E = np.array(E)
            out[key] = dict(trans_err_median_m=float(np.median(np.linalg.norm(E[:, :2], axis=1))),
                            yaw_err_median_deg=float(np.degrees(np.median(np.abs(E[:, 2])))),
                            nees_mean=float(np.mean(N)), nees_median=float(np.median(N)),
                            nees_frac_over_chi2_3_997=float(np.mean(np.array(N) > 13.93)))
    return out


def summarize(rows):
    mo = [r['mono'] for r in rows if r['mono']['ok']]
    out = dict(pairs=len(rows), mono_ok=len(mo))
    for key in VARIANTS:
        out[key] = summarize_stereo(rows, key)
    if mo:
        ey = np.array([m['err_yaw'] for m in mo])
        out['mono'] = dict(yaw_err_median_deg=float(np.degrees(np.median(np.abs(ey)))),
                           nees_mean=float(np.mean([m['nees'] for m in mo])),
                           nees_median=float(np.median([m['nees'] for m in mo])))
    dc = [r['depth'] for r in rows if r['depth']]
    if dc:
        out['depth'] = {k: float(np.median([d[k] for d in dc])) for k in dc[0] if k != 'n'}
    out['dt_lr_median_s'] = float(np.median([r['dt_lr'] for r in rows]))
    out['dt_lr_absmax_s'] = float(np.max(np.abs([r['dt_lr'] for r in rows])))
    return out


def summarize_stereo(rows, key):
    st = [r[key] for r in rows if r[key]['ok']]
    why = {}
    for r in rows:
        if not r[key]['ok']:
            why[r[key]['why']] = why.get(r[key]['why'], 0) + 1
    out = dict(ok=len(st), fail=why)
    if st:
        E = np.array([s['err'] for s in st])
        G = np.array([r['gt'] for r in rows if r[key]['ok']])
        nees = np.array([s['nees'] for s in st])
        out.update(
            trans_err_median_m=float(np.median(np.linalg.norm(E[:, :2], axis=1))),
            trans_err_p90_m=float(np.percentile(np.linalg.norm(E[:, :2], axis=1), 90)),
            gt_trans_median_m=float(np.median(np.linalg.norm(G[:, :2], axis=1))),
            yaw_err_median_deg=float(np.degrees(np.median(np.abs(E[:, 2])))),
            mean_err=E.mean(0).tolist(),
            scale_median=float(np.median([s['scale'] for s in st])),
            nees_mean=float(nees.mean()), nees_median=float(np.median(nees)),
            nees_frac_over_chi2_3_997=float(np.mean(nees > 13.93)),
            var_factor_median=float(np.median([s['var_factor'] for s in st])),
            sigma_px_median=float(np.median([s['sigma_px'] for s in st])),
            n_inliers_median=float(np.median([s['n_inliers'] for s in st])))
    return out


if __name__ == '__main__':
    main()
