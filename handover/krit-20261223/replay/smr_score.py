"""EVALUATION ONLY (reads ground truth). Scores one smr live replay (runs/<tag>/): the two confirmed plan rows ① and ④;
everything else is a diagnostic kept in score.json only.

THE TWO REPORTED VALUES (krit 02_work/2026-12-17_sdd-code-alignment/PLAN.md "확정 지표", operator decision; set here before
any smr run was launched -- no smr result existed; Mac clock 12-19 14:36 - 14:42 for ① / ④'s formulas, 14:47 - 15:xx for
④'s estimate, lead 14:4x: "the result after every loop optimisation has finished" cannot be a re-solve that misses the
last keyframe's loops):
  ① nav error rate (%)      = 100 x mean_i e_i / L on the CAUSAL estimate (real-time solution). Target < 10 %.
  ④ SLAM absolute accuracy  = 1 - mean_i e_i / L on the NODE'S FINAL estimate = the last /stonefish_slam/slam/traj message
                              the node published (slam.py publish_trajectory: every keyframe pose in keyframe order, sent
                              after each keyframe's graph AND loop updates, so the last one holds every loop the node
                              inserted). Target >= 0.80.
  score.json: metrics.m1_nav_err_pct, metrics.m4_slam_acc; m4_slam_acc null with metrics.m4_missing = the reason:
    'TRAJ_KF_MISMATCH ...'  the last traj message does not hold exactly the dump's keyframes (stop mark: not scored);
    'TRAJ_ORDER ...'        its index column is not 0 .. n-1;   'no /stonefish_slam/slam/traj ...'  topic absent.
  Earlier sets of this file (none was used on a result): 11:4x N1 = end-point error / L and P_slam on the causal estimate;
  14:4x ④ on the batch re-solve of the dump.

usage: smr_score.py RUN_DIR [RUN_DIR ...]      -> RUN_DIR/score.json each (and one line per run on stdout)

Inputs of a run (written by smr_inner.sh = e6_inner.sh + the traj topic): bag/bag_0.db3 (/bluerov2/odometry = ground truth,
/dead_reck/odom, /stonefish_slam/slam/traj), loop_dump.pkl (keyframes and the factors pushed to ISAM2), launch.log
([LOOP] insert lines, [INSTR] counters).

Estimates:
  causal      each keyframe's pose as dumped = right after its own graph update, before its loop attempt and before later
              keyframes (the node's real-time knowledge; loop_closure.py dump() runs at the start of each keyframe's loop
              step). -> ①.
  node_final  the last traj message, x y yaw of point i = keyframe i, keyframe stamps from the dump (same index). -> ④.
  batch_final DIAGNOSTIC: the batch solution (gtsam Levenberg-Marquardt from the causal poses) of every factor the dump holds
              (noise models as dumped) -- misses the loops found at the last keyframe and the node's own pose-refresh
              window (factor_graph.py pose_refresh_window). Without gtsam it is absent (batch_final_missing), nothing stops.
  node_vs_batch DIAGNOSTIC: per-keyframe |node_final - batch_final| (xy mean / max, m; yaw max, deg) and ④ on batch_final.
Per-estimate values (krit server_jobs/score_h1/h1_pslam.py pslam_score, copied unchanged below):
  ground truth interpolated at the keyframe stamps (yaw unwrapped), one SE(2) alignment on the first pose,
  e_i = horizontal position error of keyframe i (m), L = ground-truth horizontal path between the first and the last keyframe,
  e_mean (-> ① and ④ above), and the diagnostics N1_pct = 100 e_end / L (end point, NOT ①), P_mean, P_max, P_end, e_max, e_end.
Diagnostic, wrong loops: every `[LOOP] insert key=i tgt=j src_t tgt_t z=x,y,theta source=s` line; ground-truth relative pose
  G(tgt_t)^-1 G(src_t) against z; wrong = horizontal error > 1.0 m or heading error > 5 deg (the replay evaluation's correct-loop
  definition, PLAN 2.1 tau; test_loop_closure.py). Counted per source (sonar, camera).
No dead-reckoning-relative number is computed (operator 12-18: beating dead reckoning is not a goal).
"""
import json
import math
import pickle
import re
import sqlite3
import struct
import sys

import numpy as np


def read_odom(db, topic):
    """(t, x, y, z, yaw) rows of a nav_msgs/Odometry topic in a rosbag2 sqlite file (CDR), sorted, unique stamps.
    Copy of m18/orig/_pose_err_head.py read_odom (unchanged)."""
    c = sqlite3.connect(db)
    tid = c.execute('select id from topics where name=?', (topic,)).fetchone()[0]
    out = []
    for (d,) in c.execute('select data from messages where topic_id=? order by timestamp', (tid,)):
        d = d[4:]  # CDR alignment is relative to the start after the 4-byte encapsulation header
        o = 0
        sec, nsec = struct.unpack_from('<iI', d, o); o += 8
        n, = struct.unpack_from('<I', d, o); o += 4 + n; o = (o + 3) & ~3
        n, = struct.unpack_from('<I', d, o); o += 4 + n; o = (o + 7) & ~7
        x, y, z, qx, qy, qz, qw = struct.unpack_from('<7d', d, o)
        yaw = np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        out.append((sec + nsec * 1e-9, x, y, z, yaw))
    a = np.array(out)
    a = a[np.argsort(a[:, 0], kind='stable')]
    _, i = np.unique(a[:, 0], return_index=True)
    return a[i]


def pslam_score(t, P, g, dr):
    """t (n,) s; P (n, 3) x y yaw; g (m, 5) gt rows t x y z yaw; dr (k, 5) /dead_reck/odom rows t x y z yaw.
    Copy of score_h1/h1_pslam.py pslam_score (unchanged)."""
    g = g[np.argsort(g[:, 0], kind='stable')]
    gy = np.unwrap(g[:, 4])
    gi = lambda tt, c: np.interp(tt, g[:, 0], g[:, c])  # noqa: E731
    assert t[0] >= g[0, 0] and t[-1] <= g[-1, 0], 'keyframes outside the gt span'
    G = np.stack([gi(t, 1), gi(t, 2), np.interp(t, g[:, 0], gy)], -1)
    m = (g[:, 0] >= t[0]) & (g[:, 0] <= t[-1])
    seg = np.vstack([[gi(t[0], 1), gi(t[0], 2), gi(t[0], 3)], g[m][:, 1:4], [gi(t[-1], 1), gi(t[-1], 2), gi(t[-1], 3)]])
    L = float(np.hypot(*np.diff(seg[:, :2], axis=0).T).sum())
    L3 = float(np.linalg.norm(np.diff(seg, axis=0), axis=1).sum())
    th = G[0, 2] - P[0, 2]
    c, s = np.cos(th), np.sin(th)
    R = np.array([[c, -s], [s, c]])
    A = (R @ P[:, :2].T).T + (G[0, :2] - R @ P[0, :2])
    e = np.hypot(*(A - G[:, :2]).T)
    zg = gi(t, 3)
    ze = np.interp(t, dr[:, 0], dr[:, 3])
    dz = (ze + (zg[0] - ze[0])) - zg
    e3 = np.sqrt(e ** 2 + dz ** 2)
    dyaw = np.degrees(np.angle(np.exp(1j * (P[:, 2] + th - G[:, 2]))))
    return dict(n_kf=int(len(t)), window_s=float(t[-1] - t[0]), L=L, L3=L3,
                e_mean=float(e.mean()), e_max=float(e.max()), e_end=float(e[-1]), e_median=float(np.median(e)),
                P_mean=1 - float(e.mean()) / L, P_max=1 - float(e.max()) / L, P_end=1 - float(e[-1]) / L,
                N1_pct=100 * float(e[-1]) / L,
                e3_mean=float(e3.mean()), P3_mean=1 - float(e3.mean()) / L3, dz_first_raw=float(zg[0] - ze[0]),
                dz_abs_mean=float(np.abs(dz).mean()), dz_abs_max=float(np.abs(dz).max()),
                heading_rms_deg=float(np.sqrt((dyaw ** 2).mean())))


def read_dump(path):
    """Keyframe records (first per key) and factor records of a loop_dump.pkl (core/loop_closure.py dump())."""
    kfs, facs = {}, []
    with open(path, 'rb') as fh:
        while True:
            try:
                r = pickle.load(fh)
            except EOFError:
                break
            if r[0] == 'keyframe':
                kfs.setdefault(r[1], r)
            elif r[0] == 'factor':
                facs.append(r)
    keys = sorted(kfs)
    assert keys == list(range(len(keys))), 'dump keyframes are not 0..n-1'
    t = np.array([kfs[k][2] for k in keys], float)
    P = np.array([kfs[k][4] for k in keys], float)
    return t, P, facs


def final_solve(P, facs):
    """Batch solution of the dumped factors from the causal poses; None without gtsam. Returns (poses, skipped)."""
    try:
        import gtsam
    except ImportError:
        return None, None
    X = lambda k: gtsam.symbol('x', int(k))  # noqa: E731
    graph, init, skipped = gtsam.NonlinearFactorGraph(), gtsam.Values(), 0
    for k, p in enumerate(P):
        init.insert(X(k), gtsam.Pose2(*p))
    for _, kind, keys, meas, cov, robust in facs:
        if cov is None or any(k >= len(P) for k in keys):
            skipped += 1
            continue
        cov = np.asarray(cov, float)
        if cov.ndim == 1:
            model = gtsam.noiseModel.Diagonal.Precisions(cov)
        elif np.all(np.isfinite(cov)):
            model = gtsam.noiseModel.Gaussian.Covariance(cov)
        else:
            skipped += 1
            continue
        if robust is not True and robust:   # a Cauchy constant (loop_closure.robust_parts)
            model = gtsam.noiseModel.Robust.Create(gtsam.noiseModel.mEstimator.Cauchy.Create(float(robust)), model)
        if kind == 'PriorFactorPose2':
            graph.add(gtsam.PriorFactorPose2(X(keys[0]), gtsam.Pose2(*meas), model))
        elif kind == 'BetweenFactorPose2':
            graph.add(gtsam.BetweenFactorPose2(X(keys[0]), X(keys[1]), gtsam.Pose2(*meas), model))
        else:
            skipped += 1
    est = gtsam.LevenbergMarquardtOptimizer(graph, init).optimize()
    return np.array([[est.atPose2(X(k)).x(), est.atPose2(X(k)).y(), est.atPose2(X(k)).theta()] for k in range(len(P))]), skipped


LOOP_RE = re.compile(r'\[LOOP\] insert key=(\d+) tgt=(\d+) src_t=([\d.]+) tgt_t=([\d.]+) z=([-\d.e]+),([-\d.e]+),([-\d.e]+)'
                     r'(?: source=(\w+))?')


def se2(x, y, th):
    c, s = math.cos(th), math.sin(th)
    return np.array([[c, -s, x], [s, c, y], [0.0, 0.0, 1.0]])


def wrong_loops(log_text, g, tol_m=1.0, tol_deg=5.0):
    gy = np.unwrap(g[:, 4])
    at = lambda tt: se2(np.interp(tt, g[:, 0], g[:, 1]), np.interp(tt, g[:, 0], g[:, 2]), np.interp(tt, g[:, 0], gy))  # noqa: E731
    rows = []
    for m in LOOP_RE.finditer(log_text):
        i, j, ts, tt, zx, zy, zt, src = m.groups()
        rel = np.linalg.inv(at(float(tt))) @ at(float(ts))
        err = np.linalg.inv(rel) @ se2(float(zx), float(zy), float(zt))
        exy, eth = float(np.hypot(err[0, 2], err[1, 2])), float(abs(np.degrees(math.atan2(err[1, 0], err[0, 0]))))
        rows.append(dict(key=int(i), tgt=int(j), source=src or 'sonar', err_m=exy, err_deg=eth,
                         wrong=bool(exy > tol_m or eth > tol_deg)))
    out = dict(inserted=len(rows), wrong=sum(r['wrong'] for r in rows), rows=rows)
    for s in ('sonar', 'camera'):
        out[f'inserted_{s}'] = sum(r['source'] == s for r in rows)
        out[f'wrong_{s}'] = sum(r['source'] == s and r['wrong'] for r in rows)
    return out


def counters(log_text):
    last = re.findall(r'\[INSTR\] counters .*', log_text)
    if not last:
        return {}
    kv = dict(re.findall(r'(\w+)=([-\w.]+)', last[-1]))
    out = {k: kv.get(k) for k in ('factor_icp', 'factor_odom', 'icp_attempted', 'icp_converged', 'ssm_init_failed', 'pcm_accepted')}
    try:
        fi, fo = int(out['factor_icp']), int(out['factor_odom'])
        out['icp_factor_share'] = fi / (fi + fo) if fi + fo else None
    except (TypeError, ValueError):
        pass
    return out


TRAJ_TOPIC = '/stonefish_slam/slam/traj'
PF_DTYPE = {7: 'f4', 8: 'f8'}   # sensor_msgs/PointField FLOAT32, FLOAT64


def parse_pointcloud2(blob):
    """One CDR sensor_msgs/msg/PointCloud2 -> (n_points, {name: (offset, datatype)}, point_step, data, is_bigendian).
    XCDR1 little endian (header bytes 00 01); alignment counts from after the 4-byte encapsulation header."""
    if bytes(blob[:2]) != b'\x00\x01':
        raise ValueError(f'not little-endian CDR: header {bytes(blob[:4]).hex()}')
    d = memoryview(blob)[4:]

    def u32(o):
        o = (o + 3) & ~3
        return struct.unpack_from('<I', d, o)[0], o + 4

    def string(o):
        n, o = u32(o)                               # the length counts the closing NUL
        return bytes(d[o:o + max(n - 1, 0)]).decode(), o + n

    o = 8                                           # header.stamp: int32 sec, uint32 nanosec
    _, o = string(o)                                # header.frame_id
    height, o = u32(o)
    width, o = u32(o)
    nf, o = u32(o)
    fields = {}
    for _ in range(nf):
        name, o = string(o)
        off, o = u32(o)
        dt = d[o]
        o += 1
        _, o = u32(o)                               # count
        fields[name] = (off, dt)
    big = bool(d[o])
    o += 1
    step, o = u32(o)
    _, o = u32(o)                                   # row_step
    n, o = u32(o)
    return height * width, fields, step, bytes(d[o:o + n]), big


def read_last_traj(db):
    """The last /stonefish_slam/slam/traj message of a rosbag2 sqlite file (bag time order) -> dict(n, P (n, 3) x y yaw,
    index (n,) or None, n_msgs, bag_ns); None when the topic is absent or empty."""
    c = sqlite3.connect(db)
    row = c.execute('select id from topics where name=?', (TRAJ_TOPIC,)).fetchone()
    if row is None:
        return None
    n_msgs = c.execute('select count(*) from messages where topic_id=?', (row[0],)).fetchone()[0]
    last = c.execute('select timestamp, data from messages where topic_id=? order by timestamp desc, id desc limit 1',
                     (row[0],)).fetchone()
    if last is None:
        return None
    n, fields, step, data, big = parse_pointcloud2(last[1])
    if big:
        raise ValueError('big-endian point data')
    if len(data) < n * step:
        raise ValueError(f'point data {len(data)} B < {n} x {step}')

    def col(name):
        off, dt = fields[name]
        return np.ndarray((n,), dtype='<' + PF_DTYPE[dt], buffer=data, offset=off, strides=(step,)).astype(float)

    P = np.stack([col('x'), col('y'), col('yaw')], -1) if n else np.zeros((0, 3))
    return dict(n=int(n), P=P, index=col('i') if 'i' in fields else None, n_msgs=int(n_msgs), bag_ns=int(last[0]))


def plan_metrics(causal, node_final):
    """The two confirmed plan rows (module docstring): ① on the causal estimate, ④ on the node's last trajectory."""
    return dict(m1_nav_err_pct=100.0 * causal['e_mean'] / causal['L'],
                m4_slam_acc=None if node_final is None else 1.0 - node_final['e_mean'] / node_final['L'])


def node_final_of(db, n_kf):
    """(P, None, info) from the last traj message when it holds exactly the dump's keyframes in order, else (None, reason,
    info)."""
    tr = read_last_traj(db)
    if tr is None:
        return None, f'no {TRAJ_TOPIC} in the output bag', None
    info = dict(traj_messages=tr['n_msgs'], traj_last_keyframes=tr['n'], dump_keyframes=n_kf, traj_last_bag_ns=tr['bag_ns'])
    if tr['n'] != n_kf:
        return None, f"TRAJ_KF_MISMATCH last traj message holds {tr['n']} keyframes, the dump {n_kf}", info
    if tr['index'] is not None and not np.array_equal(tr['index'], np.arange(n_kf, dtype=float)):
        return None, 'TRAJ_ORDER the last traj message index column is not 0 .. n-1', info
    return tr['P'], None, info


def node_vs_batch(Pn, Pb, node_final, batch_final):
    dxy = np.hypot(Pn[:, 0] - Pb[:, 0], Pn[:, 1] - Pb[:, 1])
    dyaw = np.degrees(np.abs(np.angle(np.exp(1j * (Pn[:, 2] - Pb[:, 2])))))
    return dict(dxy_mean_m=float(dxy.mean()), dxy_max_m=float(dxy.max()), dyaw_max_deg=float(dyaw.max()),
                m4_node=1.0 - node_final['e_mean'] / node_final['L'], m4_batch=1.0 - batch_final['e_mean'] / batch_final['L'])


def score_run(R):
    db = f'{R}/bag/bag_0.db3'
    g = read_odom(db, '/bluerov2/odometry')
    dr = read_odom(db, '/dead_reck/odom')
    t, P, facs = read_dump(f'{R}/loop_dump.pkl')
    log = open(f'{R}/launch.log', errors='replace').read()
    out = dict(run=R, causal=pslam_score(t, P, g, dr))
    try:
        Pn, missing, info = node_final_of(db, len(t))
    except Exception as e:      # a traj message this reader cannot parse: that run's ④ only
        Pn, missing, info = None, f'traj read raised {type(e).__name__}: {e}', None
    if info:
        out['traj'] = info
    if Pn is not None:
        out['node_final'] = pslam_score(t, Pn, g, dr)
    out['metrics'] = plan_metrics(out['causal'], out.get('node_final'))
    if missing:
        out['metrics']['m4_missing'] = missing
    try:                        # diagnostic only
        Pb, skipped = final_solve(P, facs)
        if Pb is None:
            out['batch_final_missing'] = 'gtsam not importable'
    except Exception as e:
        Pb, skipped = None, None
        out['batch_final_missing'] = f'batch solve raised {type(e).__name__}: {e}'
    if Pb is not None:
        out['batch_final'] = pslam_score(t, Pb, g, dr)
        out['batch_final_skipped_factors'] = skipped
        if Pn is not None:
            out['node_vs_batch'] = node_vs_batch(Pn, Pb, out['node_final'], out['batch_final'])
    out['loops'] = wrong_loops(log, g)
    out['counters'] = counters(log)
    mode = re.search(r'SSM sequential: (\w+)', log)
    out['mode_logged'] = mode.group(1) if mode else None
    return out


def main(argv):
    for R in argv:
        o = score_run(R.rstrip('/'))
        with open(f'{R}/score.json', 'w') as fh:
            json.dump(o, fh, indent=1)
        m, c = o['metrics'], o['causal']
        m4 = '%.5f' % m['m4_slam_acc'] if m['m4_slam_acc'] is not None else 'n/a (%s)' % m.get('m4_missing')
        print(f"{R} mode={o['mode_logged']} n_kf={c['n_kf']} L={c['L']:.1f} ①={m['m1_nav_err_pct']:.3f}% ④={m4}")
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
