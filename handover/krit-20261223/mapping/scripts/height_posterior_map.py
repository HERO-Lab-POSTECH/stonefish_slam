#!/usr/bin/env python3
"""Column-height posterior map, offline (krit sdd/sonar_prob_map_design.md section 5, report section 1).

Two steps, so the image work and the inference can run in different environments:

prep   sensor data folder -> rays file (npz). The set-up lines of camera_sonar_map.build (imported, not edited):
       poses (gt | slam | dr), 1 Hz frames, calibrate_models (stereo noise, EchoModel, prior, beam stride). Then the
       FLS images and body poses of the sonar frames, the stereo rays of the camera frames (StereoDepth.measure, one
       ray per endpoint voxel, world frame), and the floor depth under each sonar frame from depth + DVL altitude
       (the run-time floor of the geometric coverage G). Needs cv2 (camera_sonar_map's environment).
fit    rays file -> map (npz + json). Start from the first returns, ICM to a fixed point with rho (unexplained echo
       share) by EM between ICM runs, exact column conditionals, the pass-block bootstrap magnitude k per sensor
       (design 5.5 (c)), and per column the posterior median, p_c = P(|h - median| <= 0.3 m) and E|h - median|.
       numpy / scipy; numba when installed (the same code runs uncompiled otherwise, slowly).

Fixed numbers: 200 elevation rays per beam (re-registered, report 1.3), height step = height_step(geometry)
(report 1.2), pass break 2 s (1 and 4 s beside), 200 bootstrap replicates, show p_c >= 0.5. No ground truth is read.
--lobe [L1|L2]: the Stonefish elevation lobe in the sonar likelihood; --lobe alone or --lobe L1 = the lobe weight as
the chance the echo is seen (docs/height_posterior_lobe_L1.md), --lobe L2 = the lobe as an intensity scale of the fitted
echo (docs/height_posterior_lobe_L2.md); off = as before.
--depth-bound derived (default): the deepest top of the height grid is hp.depth_bound = the deepest sonar depth of the
recording + range_max sin(depression + vertical_fov / 2), so the deepest values mean "no top within the sonar's reach"
(krit sdd/sonar_prob_map_lobe_report.md 7.1 (ga)); file = the rays file's box top (--upper 13 m, before).
"""
import argparse
import json
import os
import sys
import time

import numpy as np

N_PHI = 200
GAPS = (1.0, 2.0, 4.0)
MAIN_GAP = 2.0
N_BOOT = 200
DELTA = 0.3
HALF = 0.3


def _log(msg):
    print(time.strftime('%H:%M:%S'), msg, flush=True)


# ----------------------------------------------------------------------------------------------- prep
def prep(args):
    import cv2
    import stonefish_slam
    from stonefish_slam.core import camera_ism
    from stonefish_slam.core.stereo_depth import StereoDepth, body_motion
    sys.path.insert(0, os.path.join(os.path.dirname(list(stonefish_slam.__path__)[0]), 'scripts'))
    import camera_sonar_map as csm

    data = args.data
    # ---- set-up as camera_sonar_map.build / sc_build.build (1530828) ----
    odom = np.load(os.path.join(data, 'odom.npy'))
    gt = csm.Trajectory(odom[:, 0], np.array([csm.matrix_from(r[1:4], r[4:8]) for r in odom]))
    if args.slam_bag:
        kf_times, kf_poses, dr = csm.read_slam_bag(args.slam_bag)
    elif args.poses == 'gt':
        kf_times, kf_poses, dr = np.empty(0), np.empty((0, 4, 4)), None
    else:
        raise ValueError('--slam-bag is needed for --poses slam | dr')
    poses = csm.PoseSource(args.poses, gt, kf_times, kf_poses, dr, *csm.sensor_attitude_depth(data, args.pressure_reference))
    left_t, left_files = csm.stamps_of(os.path.join(data, 'left'))
    right_t, right_files = csm.stamps_of(os.path.join(data, 'right'))
    fls_t, fls_files = csm.stamps_of(os.path.join(data, 'fls'))
    frame_times = np.arange(max(fls_t[0], left_t[0]), min(fls_t[-1], left_t[-1]), 1.0 / float(args.frames))
    fls_idx = sorted({csm.nearest(fls_t, t) for t in frame_times})
    cam_idx = sorted({csm.nearest(left_t, t) for t in frame_times})
    imu = np.load(os.path.join(data, 'imu.npy'))
    dvl = [json.loads(line) for line in open(os.path.join(data, 'dvl.jsonl'))]
    dvl_t = np.array([d['_t'] for d in dvl])
    dvl_v = np.array([[d['velocity']['x'], -d['velocity']['y'], -d['velocity']['z']] for d in dvl])
    altitude = np.load(os.path.join(data, 'altitude.npy'))

    def motion(t_left, t_right):
        w = [np.interp(t_left, imu[:, 0], imu[:, 5 + k]) for k in range(3)]
        v = [np.interp(t_left, dvl_t, dvl_v[:, k]) for k in range(3)]
        return body_motion(w, v, t_right - t_left)

    def right_of(i):
        j = csm.nearest(right_t, left_t[i])
        return right_t[j], right_files[j]

    caminfo = json.load(open(os.path.join(data, 'caminfo.json')))
    K = np.array(caminfo['left']['k']).reshape(3, 3)
    size = (caminfo['left']['width'], caminfo['left']['height'])
    T_bl = csm.scn_sensor_origin(args.scn, 'camera_left')
    T_br = csm.scn_sensor_origin(args.scn, 'camera_right')
    stereo = StereoDepth(K, size, T_bl, T_br, min_range=float(np.percentile(altitude[:, 1], 1)))
    geom = csm.scn_fls_geometry(args.scn)
    meta = csm.calibrate_models(args, stereo, geom, cam_idx, fls_idx, left_t, left_files, fls_files, right_of, motion)
    # ---- end of the set-up ----
    _log(f'calibrated: prior {meta["prior"]:.5f} stride {meta["beam_stride"]} sigma_d {meta["sigma_d"]:.4f}')
    s_poses = np.array([poses.at(fls_t[i]) for i in fls_idx])
    s_times = np.array([fls_t[i] for i in fls_idx])
    imgs = np.array([cv2.imread(fls_files[i], cv2.IMREAD_GRAYSCALE) for i in fls_idx])
    floor = s_poses[:, 2, 3] + np.interp(s_times, altitude[:, 0], altitude[:, 1])
    origins, dirs, rr, sg, ep, cnt, c_times = [], [], [], [], [], [], []
    for n, i in enumerate(cam_idx, 1):
        tr, fr = right_of(i)
        m = stereo.measure(cv2.imread(left_files[i]), cv2.imread(fr), motion(left_t[i], tr))
        T_wc = poses.at(left_t[i]) @ T_bl
        d = m['directions'] @ T_wc[:3, :3].T
        o = T_wc[:3, 3]
        keep = camera_ism.one_ray_per_voxel(o + d * m['ranges'][:, None], m['eps'], args.resolution)
        origins.append(o)
        dirs.append(d[keep].astype(np.float32))
        rr.append(m['ranges'][keep].astype(np.float32))
        sg.append(m['sigmas'][keep].astype(np.float32))
        ep.append(m['eps'][keep].astype(np.float32))
        cnt.append(len(keep))
        c_times.append(left_t[i])
        if n % 100 == 0:
            _log(f'camera {n}/{len(cam_idx)}')
    np.savez(args.out, imgs=imgs, poses=s_poses, times=s_times, floor=floor,
             geom=np.array([np.degrees(geom.bearings[-1] - geom.bearings[0]), np.degrees(geom.vertical_fov),
                            geom.num_beams, geom.num_bins, geom.range_min, geom.range_max]),
             T_base_sonar=geom.T_base_sonar, echo=json.dumps(meta['echo']), prior=meta['prior'],
             stride=meta['beam_stride'], cam_origin=np.array(origins), cam_dirs=np.concatenate(dirs),
             cam_r=np.concatenate(rr), cam_sig=np.concatenate(sg), cam_eps=np.concatenate(ep), cam_n=np.array(cnt),
             cam_times=np.array(c_times), cam_R=stereo.max_range(), lower=np.array(args.lower),
             upper=np.array(args.upper), resolution=args.resolution, meta=json.dumps(meta, default=float))
    _log(f'prep written {args.out}: sonar frames {len(fls_idx)}, camera frames {len(cam_idx)}, camera rays {sum(cnt)}')


# ----------------------------------------------------------------------------------------------- fit
def _modules():
    here = os.path.dirname(os.path.abspath(__file__))
    import importlib.util
    mods = {}
    for name in ('height_posterior', 'sonar_ism', 'evidence_grid'):
        spec = importlib.util.spec_from_file_location(f'_{name}', os.path.join(here, '..', 'stonefish_slam', 'core',
                                                                               f'{name}.py'))
        mod = importlib.util.module_from_spec(spec)
        sys.modules[f'_{name}'] = mod
        spec.loader.exec_module(mod)
        mods[name] = mod
    return mods['height_posterior'], mods['sonar_ism'], mods['evidence_grid']


def sonar_depths(z):
    """Depth (NED z) of the sonar origin of every sonar frame in the rays file: body pose @ T_base_sonar."""
    return np.array([(np.asarray(T, dtype=float) @ z['T_base_sonar'])[2, 3] for T in z['poses']])


def load_rays(path, depth_bound='derived'):
    """depth_bound: 'derived' = the grid's deepest top is hp.depth_bound (the sonar's reach from the deepest sonar
    depth of this recording; lobe report 7.1 (ga)); 'file' = the rays file's box top (--upper of prep, before)."""
    hp, sonar_ism, eg = _modules()
    z = np.load(path)
    g = z['geom']
    geom = sonar_ism.FlsGeometry(g[0], g[1], int(g[2]), int(g[3]), g[4], g[5], 0.0)
    geom.T_base_sonar = z['T_base_sonar']
    echo = sonar_ism.EchoModel(**json.loads(str(z['echo'])))
    vg = eg.VoxelGrid(z['lower'], z['upper'], float(z['resolution']))
    if depth_bound == 'derived':
        z_hi = hp.depth_bound(geom, sonar_depths(z))
    elif depth_bound == 'file':
        z_hi = None
    else:
        raise ValueError(f'depth_bound must be derived or file, not {depth_bound!r}')
    grid = hp.HeightGrid.from_voxel_grid(vg, hp.height_step(geom), z_hi)
    _log(f'height grid: z_lo {grid.z_lo:.4f} z_hi {grid.z_hi:.4f} ({depth_bound}), dh {grid.dh:.6f}, n_h {grid.n_h}')
    return hp, sonar_ism, z, geom, echo, grid


def camera_data(hp, z, grid, off=False):
    n = np.concatenate([[0], np.cumsum(z['cam_n'])])
    frames = [dict(origin=z['cam_origin'][f], dirs=z['cam_dirs'][n[f]:n[f + 1]].astype(float),
                   ranges=z['cam_r'][n[f]:n[f + 1]].astype(float), sigmas=z['cam_sig'][n[f]:n[f + 1]].astype(float),
                   eps=z['cam_eps'][n[f]:n[f + 1]].astype(float)) for f in range(len(z['cam_n']))]
    return hp.CameraData(grid, frames, float(z['cam_R']), z['cam_times'], off=off)


def geometric_cover(hp, son, floor, grid, delta=DELTA):
    """Design 6.2 G: columns the lower-edge ray of some used beam passes within delta above the frame's floor."""
    rs = son.rays
    n_f, n_b = len(rs.origins), son.B
    d = rs.dirs.reshape(n_f, n_b, son.n_phi, 3)
    low = np.argmax(d[..., 2], axis=2)
    dl = np.take_along_axis(d, low[..., None, None], axis=2)[:, :, 0, :]
    o = rs.origins
    t_end = son.range_max - son.kmin * son.w
    marked = np.zeros(grid.n_cols, bool)
    step = grid.resolution / 20
    for f in range(n_f):
        if not np.isfinite(floor[f]):
            continue
        t1 = (floor[f] - delta - o[f, 2]) / dl[f, :, 2]
        t2 = np.minimum((floor[f] - o[f, 2]) / dl[f, :, 2], t_end[f])
        for b in np.nonzero(t2 > t1)[0]:
            t = np.arange(t1[b], t2[b], step)
            p = o[f] + t[:, None] * dl[f, b]
            col, ins = grid.column_of(p[:, 0], p[:, 1])
            marked[col[ins]] = True
    return marked


def run_fit(hp, sonar_ism, grid, geom, echo, poses, imgs, times, stride, camera=None, threads=1, log=_log, tag='map',
            lobe=False):
    """Start, ICM / rho alternation, conditionals with pass rows. Returns (post, cols, C, info)."""
    son = hp.SonarData(grid, geom, poses, imgs, echo, stride, N_PHI, times, float(echo.weights[1] + echo.weights[2]),
                       lobe=lobe)
    fr = np.array([sonar_ism.first_return_ranges(im, echo, geom)[son.beams] for im in imgs])
    post = hp.HeightPosterior(grid, son, camera)
    post.threads = threads
    # report 3.2: the sensor origins are water (a camera that is off contributes no observation)
    origins = son.rays.origins if (camera is None or camera.off) else np.concatenate([son.rays.origins,
                                                                                       camera.rays.origins])
    post.m_min = hp.sensor_min_height(grid, origins)
    # report 3.1: start from the first returns, else the frame floors; rho0 by EM on that start
    post.set_state(np.maximum(hp.first_return_start(grid, son, fr), post.m_min))
    rho0, _ = hp.fit_rho(post)
    son.set_rho(rho0)
    cols = np.nonzero(post.columns_seen())[0]
    log(f'{tag}: frames {len(imgs)}, sonar rays {len(son.rays)}, camera rays '
        f'{len(camera.rays) if camera is not None else 0}, columns seen {len(cols)}, rho0 {son.rho:.5f}, '
        f'start log lik {post.sonar_loglik():.0f}')
    rhos, sweeps = [son.rho], []
    while True:
        sweeps.append(hp.icm(post, cols, log=log))
        rho, n_dark = hp.fit_rho(post)
        se = float(np.sqrt(rho * (1 - rho) / max(n_dark, 1)))
        log(f'{tag}: rho {son.rho:.6f} -> {rho:.6f} (se {se:.2e}, dark pixels {n_dark})')
        done = abs(rho - son.rho) <= se
        rhos.append(rho)
        son.set_rho(rho)
        if done:
            break
    C = hp.column_passes(post, cols, GAPS, son.times, camera.times if camera is not None else None)
    return post, cols, C, dict(rhos=rhos, icm_sweeps=sweeps, columns_seen=int(len(cols)))


def k_table(hp, C, cols, grid, key, post, seed=0):
    """Report 3.3: k = 2 sum d / sum P s^2 (log-likelihood-ratio form) per pass gap and by pass count; the old
    variance-ratio k beside."""
    rng = np.random.default_rng(seed)
    n3 = int(round(HALF / grid.dh))
    out = {}
    for g in GAPS:
        sel = [int(c) for c in cols if g in C[int(c)][f'{key}_pass']]
        rows = [C[c][f'{key}_pass'][g] for c in sel]
        mh, mm = post.m[sel], post.m_min[sel]
        r = hp.k_llr(rows, mh, mm, n3)
        P = np.array([len(L) for L in rows])
        by = {}
        for lo, hi in ((2, 3), (4, 6), (7, 10), (11, 999)):
            m = (P >= lo) & (P <= hi)
            rb = hp.k_llr([rows[i] for i in np.nonzero(m)[0]], mh[m], mm[m], n3)
            by[f'{lo}-{hi}'] = dict(columns=int(m.sum()), k=float(rb['k']), pairs_informative=rb['pairs_informative'])
        out[str(g)] = dict(k=float(r['k']), pairs=r['pairs'], pairs_informative=r['pairs_informative'],
                           by_passes=by, old_variance_ratio_k=float(hp.k_bootstrap(rows, grid, N_BOOT, rng)['k']))
    return out


def finish(hp, post, cols, C, grid, k_s, k_c):
    """Posterior per seen column with the powers and the sensor-in-water term; unseen columns keep the prior."""
    q = np.zeros((len(cols), grid.n_h))
    for i, c in enumerate(cols):
        son, cam = C[int(c)]['son'], C[int(c)]['cam']
        q[i] = hp.posterior(hp.combine(son, cam, k_s, k_c) + post.log_prior(int(c)))
    med, p, e = hp.summaries(q, grid, HALF)
    prior = np.full(grid.n_h, 1.0 / grid.n_h)
    pm, pp, pe = hp.summaries(prior, grid, HALF)
    full = {k: np.full(grid.n_cols, v[0]) for k, v in (('med', pm), ('p', pp), ('e', pe))}
    full['med'][cols], full['p'][cols], full['e'][cols] = med, p, e
    return q, full


def predictive_check(post, sonar_ism, imgs, echo, geom):
    """Design 6.1 (e) / 6.3: per frame and used beam, the model's nearest lit row on the fitted state vs the observed
    first return (EchoModel decision); differences in metres (+ = the model's first echo is farther)."""
    son = post.sonar
    n_f = len(imgs)
    lit = post.predicted_echo().reshape(n_f, son.K, son.B)          # lobe: lit and mean lobe weight >= 0.5
    pred = np.where(lit, np.arange(son.K)[None, :, None], -1).max(axis=1)
    fr = np.array([sonar_ism.first_return_ranges(im, echo, geom)[son.beams] for im in imgs])
    obs = np.where(np.isfinite(fr), np.rint((son.range_max - np.where(np.isfinite(fr), fr, 0.0)) / son.w), -1).astype(int)
    ok = (pred >= 0) & (obs >= son.kmin) & (obs >= 0)
    diff = (obs[ok] - pred[ok]) * son.w
    return dict(beams=int(ok.sum()), median_m=float(np.median(diff)), p25_m=float(np.percentile(diff, 25)),
                p75_m=float(np.percentile(diff, 75)), within_1bin=float((np.abs(diff) <= son.w + 1e-9).mean()),
                bin_m=son.w, model_silent_beams=int(((pred < 0) & (obs >= son.kmin)).sum()))


OUT_SUFFIX = {'llr': '', 'param': '_kparam'}


def k_param(hp, C, cols, grid, post, camera, seed=0):
    """Report 4.3: the parametric k at the main pass gap (sonar, and camera when on)."""
    keys = ('son', 'cam') if camera is not None and not camera.off else ('son',)
    r = hp.k_parametric(post, cols, C, MAIN_GAP, int(round(HALF / grid.dh)), np.random.default_rng(seed),
                        post.sonar.times, camera.times if camera is not None else None, keys=keys, log=_log)
    return {k: (dict(v, gap=MAIN_GAP) if isinstance(v, dict) else v) for k, v in r.items()}


def finalize(hp, sonar_ism, z, n, geom, echo, grid, post, cols, C, camera, info, kdefs, out, t0):
    """From the k = 1 fixed point (post's state, C its conditionals): per k definition the powers, the ICM again with
    them when the camera is on (the joint mode moves with k_s / k_c), the posterior, the predictive check and G;
    writes out + OUT_SUFFIX[kdef] .npz / .json. Report 3.3 k (llr) is always computed and kept beside."""
    m_k1 = post.m.copy()
    info = dict(info)
    info['k_s'] = k_table(hp, C, cols, grid, 'son', post)
    if camera is not None and not camera.off:
        info['k_c'] = k_table(hp, C, cols, grid, 'cam', post)
    for kdef in kdefs:
        if not np.array_equal(post.m, m_k1):
            post.set_state(m_k1)                     # every definition starts from the k = 1 fixed point
        row = dict(info, k_definition=kdef)
        if kdef == 'param':
            row['k_param'] = k_param(hp, C, cols, grid, post, camera)
            k_s = row['k_param']['son']['k']
            k_c = row['k_param']['cam']['k'] if 'cam' in row['k_param'] else 1.0
        else:
            k_s = info['k_s'][str(MAIN_GAP)]['k']
            k_c = info['k_c'][str(MAIN_GAP)]['k'] if 'k_c' in info else 1.0
        path = out + OUT_SUFFIX[kdef]
        if not (np.isfinite(k_s) and np.isfinite(k_c)):
            row.update(k_s_used=k_s, k_c_used=k_c, STOP=f'k undefined ({kdef}): no posterior written')
            json.dump(row, open(path + '.json', 'w'), indent=1, default=float)
            _log(f'STOP: k undefined ({kdef}: k_s {k_s}, k_c {k_c})')
            continue
        Ck = C
        if camera is not None and not camera.off and (k_s != 1.0 or k_c != 1.0):
            post.set_state(m_k1)
            row['icm_with_k'] = hp.icm(post, cols, k_s, k_c, log=_log)
            Ck = hp.column_passes(post, cols, GAPS, post.sonar.times, camera.times)
        q, full = finish(hp, post, cols, Ck, grid, k_s, k_c)
        row['predictive'] = predictive_check(post, sonar_ism, z['imgs'][:n], echo, geom)
        G = geometric_cover(hp, post.sonar, z['floor'][:n], grid)
        row.update(k_s_used=k_s, k_c_used=k_c, seconds=time.time() - t0, n_phi=N_PHI, dh=grid.dh, n_h=grid.n_h,
                   z_lo=grid.z_lo, z_hi=grid.z_hi, lobe=post.sonar.lobe_mode)
        np.savez_compressed(path + '.npz', m=post.m, cols=cols, q=q.astype(np.float32), med=full['med'], p=full['p'],
                            e=full['e'], son=np.array([Ck[int(c)]['son'] for c in cols]),
                            cam=np.array([Ck[int(c)]['cam'] for c in cols]), G=G, key_min=grid.key_min,
                            shape=np.array(grid.shape), resolution=grid.resolution, z_lo=grid.z_lo, dh=grid.dh)
        json.dump(row, open(path + '.json', 'w'), indent=1, default=float)
        _log(f'fit written {path}.npz / .json ({kdef}), k_s {k_s} k_c {k_c}, {time.time() - t0:.0f} s')


def depth_bound_info(hp, z, geom, grid, mode):
    d = sonar_depths(z)
    return dict(mode=mode, deepest_sonar_depth=float(d.max()), formula_z_hi=hp.depth_bound(geom, d),
                file_upper_z=float(z['upper'][2]), grid_z_hi=grid.z_hi, n_h=grid.n_h,
                rule='z_hi = max sonar depth + range_max sin(depression + vertical_fov / 2) (lobe report 7.1 (ga))')


def _kdefs(arg):
    return ('llr', 'param') if arg == 'both' else (arg,)


def fit(args):
    hp, sonar_ism, z, geom, echo, grid = load_rays(args.rays, args.depth_bound)
    camera = None
    if args.camera != 'none':
        camera = camera_data(hp, z, grid, off=(args.camera == 'off'))
    t0 = time.time()
    n = args.smoke_frames or len(z['times'])
    post, cols, C, info = run_fit(hp, sonar_ism, grid, geom, echo, z['poses'][:n], z['imgs'][:n], z['times'][:n],
                                  int(z['stride']), camera, args.threads, tag=os.path.basename(args.out), lobe=args.lobe)
    info['depth_bound'] = depth_bound_info(hp, z, geom, grid, args.depth_bound)
    # the k = 1 fixed point: another k definition can start from here (refit-k) without the ICM again
    np.savez_compressed(args.out + '_k1.npz', m=post.m, rho=post.sonar.rho, rhos=np.array(info['rhos']))
    finalize(hp, sonar_ism, z, n, geom, echo, grid, post, cols, C, camera, info, _kdefs(args.kdef), args.out, t0)


def refit_k(args):
    """Posterior with other k definitions from a saved k = 1 fixed point (fit's OUT_k1.npz, or a sonar-only fit's
    npz, whose state is that fixed point) and its rho: the same data, m_min, columns and conditionals as fit."""
    hp, sonar_ism, z, geom, echo, grid = load_rays(args.rays, args.depth_bound)
    camera = None
    if args.camera != 'none':
        camera = camera_data(hp, z, grid, off=(args.camera == 'off'))
    t0 = time.time()
    n = len(z['times'])
    src = np.load(args.start + '.npz')
    if 'rho' in src.files:
        rho, rhos = float(src['rho']), [float(v) for v in src['rhos']]
    else:
        if camera is not None and not camera.off:
            raise SystemExit('a fit npz holds the k = 1 state only for a sonar-only fit; give OUT_k1')
        rhos = json.load(open(args.start + '.json'))['rhos']
        rho = float(rhos[-1])
    son = hp.SonarData(grid, geom, z['poses'], z['imgs'], echo, int(z['stride']), N_PHI, z['times'], rho, lobe=args.lobe)
    post = hp.HeightPosterior(grid, son, camera)
    post.threads = args.threads
    origins = son.rays.origins if (camera is None or camera.off) else np.concatenate([son.rays.origins,
                                                                                       camera.rays.origins])
    post.m_min = hp.sensor_min_height(grid, origins)
    post.set_state(src['m'])
    cols = np.nonzero(post.columns_seen())[0]
    C = hp.column_passes(post, cols, GAPS, son.times, camera.times if camera is not None else None)
    info = dict(rhos=rhos, columns_seen=int(len(cols)), started_from=args.start,
                depth_bound=depth_bound_info(hp, z, geom, grid, args.depth_bound))
    _log(f'refit-k from {args.start}: columns {len(cols)}, rho {rho}, conditionals {time.time() - t0:.0f} s')
    finalize(hp, sonar_ism, z, n, geom, echo, grid, post, cols, C, camera, info, _kdefs(args.kdef), args.out, t0)


DEPTH_BOUND_HELP = ("deepest top of the height grid: derived = hp.depth_bound (the sonar's reach, lobe report 7.1 (ga)); "
                    "file = the rays file's --upper z (before)")


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest='cmd', required=True)
    a = sub.add_parser('prep')
    a.add_argument('--data', required=True)
    a.add_argument('--scn', required=True)
    a.add_argument('--poses', choices=('slam', 'dr', 'gt'), required=True)
    a.add_argument('--slam-bag')
    a.add_argument('--frames', default='1.0')
    a.add_argument('--resolution', type=float, default=0.3)
    a.add_argument('--lower', type=float, nargs=3, default=(-45.0, -45.0, -1.0))
    a.add_argument('--upper', type=float, nargs=3, default=(45.0, 45.0, 13.0))
    a.add_argument('--calibration-frames', type=int, default=60)
    a.add_argument('--pressure-reference', choices=('gauge', 'absolute'), default='gauge')
    a.add_argument('--out', required=True)
    b = sub.add_parser('fit')
    b.add_argument('--rays', required=True)
    b.add_argument('--camera', choices=('on', 'off', 'none'), default='on')
    b.add_argument('--threads', type=int, default=1)
    b.add_argument('--smoke-frames', type=int, default=0, help='pipeline test only: the first N sonar frames')
    b.add_argument('--kdef', choices=('llr', 'param', 'both'), default='llr',
                   help='k definition: llr = report 3.3, param = report 4.3 (output OUT_kparam), both')
    b.add_argument('--lobe', nargs='?', const='L1', choices=('L1', 'L2'), default=None,
                   help='elevation lobe in the sonar likelihood: L1 (also --lobe alone) or L2')
    b.add_argument('--depth-bound', choices=('derived', 'file'), default='derived', help=DEPTH_BOUND_HELP)
    b.add_argument('--out', required=True, help='output path without extension')
    r = sub.add_parser('refit-k', help='posterior with other k definitions from a saved k = 1 fixed point')
    r.add_argument('--rays', required=True)
    r.add_argument('--camera', choices=('on', 'off', 'none'), default='on')
    r.add_argument('--threads', type=int, default=1)
    r.add_argument('--start', required=True, help='OUT_k1 of a fit, or a sonar-only fit OUT (without extension)')
    r.add_argument('--kdef', choices=('llr', 'param', 'both'), default='param')
    r.add_argument('--lobe', nargs='?', const='L1', choices=('L1', 'L2'), default=None,
                   help='elevation lobe in the sonar likelihood: L1 (also --lobe alone) or L2')
    r.add_argument('--depth-bound', choices=('derived', 'file'), default='derived', help=DEPTH_BOUND_HELP)
    r.add_argument('--out', required=True, help='output path without extension')
    args = p.parse_args(argv)
    {'prep': prep, 'fit': fit, 'refit-k': refit_k}[args.cmd](args)


if __name__ == '__main__':
    main()
