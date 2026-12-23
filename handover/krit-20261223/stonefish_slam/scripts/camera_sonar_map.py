#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Seungmin Kim
#
# SPDX-License-Identifier: GPL-3.0-or-later
"""Offline camera and sonar 3D maps of a recorded sim run, integrated and scored.

    build     sensor frames at the SLAM keyframes + a pose source ->
              camera, sonar (new FLS model) and deployed-sonar (SonarMapping3D) maps
    evaluate  maps -> M1a/M1b, T1, T2 and 2D metrics against the scene mesh
    scene     a Stonefish world file -> terrain meshes + known objects with volumes
              (the --scene truth of evaluate; evaluation only)

Inputs of `build`:
    --data      frames extracted from the bag: left/ right/ fls/ (PNG named by
                header stamp), pairs.npy, imu.npy, dvl.jsonl, altitude.npy,
                caminfo.json, and odom.npy (ground truth — read only for
                --poses gt and for the first-pose alignment)
    --slam-bag  rosbag2 recorded from slam_node run on dead reckoning:
                /stonefish_slam/slam/traj and /dead_reck/odom

Pose sources:
    slam  optimised keyframe poses; between keyframes the dead-reckoning
          increment from the nearest keyframe (the SLAM node's own scheme)
    dr    dead reckoning alone
    gt    simulator ground truth — evaluation reference (T2) only

Ground truth in the slam and dr maps: none in their content. One rigid SE(2)
transform from the first keyframe (ground truth at that stamp vs estimate at
that stamp) expresses them in world_ned so the scene mesh can score them — the
first-pose alignment of PLAN 2.1. Map contents do not depend on it.
"""
import argparse
import glob
import json
import os
import sqlite3
import time
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import yaml
from scipy.spatial.transform import Rotation, Slerp

from stonefish_slam.core import camera_ism, sonar_ism
from stonefish_slam.core.evidence_grid import (EvidenceGrid, SignedDistanceGrid, fuse, fuse_signed_distance,
                                               prior_from_ranges)
from stonefish_slam.core.stereo_depth import StereoDepth, body_motion, transform

# Map representation of `build` when --channels is not given (tracks/map-m1.md 14.5): signed-distance (TSDF) is the
# default; log-odds (the earlier default) stays selectable with --representation logodds.
DEFAULT_REPRESENTATION = 'tsdf'
CHANNEL_PRESETS = {'tsdf': 'camera_sdf,sonar_sdf,deployed',
                   'logodds': 'camera,sonar,deployed,sonar_seq,fused_seq'}

# ----------------------------------------------------------------------------- inputs


def stamps_of(folder):
    files = sorted(glob.glob(os.path.join(folder, '*.png')))
    return np.array([float(os.path.basename(f)[:-4]) for f in files]), files


def scn_sensor_origin(scn_path, name):
    """<origin xyz rpy> of a sensor in a Stonefish robot file — the camera mounting source."""
    root = ET.parse(scn_path).getroot()
    for sensor in root.iter('sensor'):
        if sensor.get('name') == name:
            origin = sensor.find('origin')
            return transform([float(v) for v in origin.get('xyz').split()],
                             [float(v) for v in origin.get('rpy').split()])
    raise KeyError(f"sensor {name!r} not in {scn_path}")


def scn_fls_geometry(scn_path, name='fls'):
    """FLS beam layout and mounting from a Stonefish robot file (<specs>, <settings>, <origin>)."""
    root = ET.parse(scn_path).getroot()
    for sensor in root.iter('sensor'):
        if sensor.get('name') == name:
            specs, settings = sensor.find('specs'), sensor.find('settings')
            return sonar_ism.FlsGeometry.from_mounting(
                float(specs.get('horizontal_fov')), float(specs.get('vertical_fov')),
                int(specs.get('beams')), int(specs.get('bins')),
                float(settings.get('range_min')), float(settings.get('range_max')),
                scn_sensor_origin(scn_path, name))
    raise KeyError(f"sensor {name!r} not in {scn_path}")


def ros_params(path):
    with open(path) as fh:
        doc = yaml.safe_load(fh)
    return next(iter(doc.values()))['ros__parameters']


def matrix_from(position, quaternion):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
    T[:3, 3] = position
    return T


class Trajectory:
    """Time-stamped 4x4 poses with linear / slerp interpolation."""

    def __init__(self, times, poses):
        order = np.argsort(times)
        t, keep = np.unique(np.asarray(times)[order], return_index=True)
        self.times, self.poses = t, np.asarray(poses)[order][keep]
        self._slerp = Slerp(self.times, Rotation.from_matrix(self.poses[:, :3, :3]))

    def at(self, t):
        t = float(np.clip(t, self.times[0], self.times[-1]))
        T = np.eye(4)
        T[:3, :3] = self._slerp([t]).as_matrix()[0]
        T[:3, 3] = [np.interp(t, self.times, self.poses[:, k, 3]) for k in range(3)]
        return T


def read_slam_bag(path):
    """Keyframe poses (last /slam/traj) with their stamps, and the /dead_reck/odom trajectory."""
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    from sensor_msgs_py import point_cloud2
    db = glob.glob(os.path.join(path, '*.db3'))[0]
    con = sqlite3.connect(db)
    topics = {r[1]: (r[0], r[2]) for r in con.execute('SELECT id, name, type FROM topics')}

    def messages(name):
        tid, ttype = topics[name]
        cls = get_message(ttype)
        for (data,) in con.execute('SELECT data FROM messages WHERE topic_id = ? ORDER BY timestamp', (tid,)):
            yield deserialize_message(data, cls)

    counts, stamps, last = [], [], None
    for msg in messages('/stonefish_slam/slam/traj'):
        counts.append(msg.width * msg.height)
        stamps.append(msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec)
        last = msg
    rows = np.array([list(p) for p in point_cloud2.read_points(last, field_names=('x', 'y', 'z', 'roll', 'pitch', 'yaw'))],
                    dtype=float)
    counts, stamps = np.array(counts), np.array(stamps)
    # Keyframe i was added in the first traj message that holds i + 1 poses.
    kf_times = np.array([stamps[np.argmax(counts >= i + 1)] for i in range(len(rows))])
    kf_poses = np.array([transform(r[:3], (0.0, 0.0, 0.0)) for r in rows])
    for T, r in zip(kf_poses, rows):
        T[:3, :3] = Rotation.from_euler('ZYX', [r[5], r[4], r[3]]).as_matrix()
    dr_t, dr_T = [], []
    for msg in messages('/dead_reck/odom'):
        p, o = msg.pose.pose.position, msg.pose.pose.orientation
        dr_t.append(msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec)
        dr_T.append(matrix_from([p.x, p.y, p.z], [o.x, o.y, o.z, o.w]))
    return kf_times, kf_poses, Trajectory(np.array(dr_t), np.array(dr_T))


class PoseSource:
    """Body pose in world_ned at any stamp for one of slam / dr / gt.

    slam and dr estimate the planar part (x, y, yaw) — the factor graph is 2D.
    Depth and roll / pitch come straight from the pressure sensor and the IMU
    attitude, as in the 2.5D keyframe (types.Keyframe), but converted here:
    on the simulator the dead-reckoning node's own z is about 10 m off (it
    subtracts atmospheric pressure from a gauge reading) and its roll 90 deg
    off (a fixed IMU mounting offset the simulated IMU does not have).
    """

    def __init__(self, kind, gt, kf_times, kf_poses, dr, attitude=None, depth=None):
        self.kind, self.kf_times, self.kf_poses, self.dr, self.gt = kind, kf_times, kf_poses, dr, gt
        self.attitude, self.depth = attitude, depth            # Trajectory of IMU rotations; (t, z) arrays
        self.align = np.eye(4)
        if kind != 'gt':
            t0 = kf_times[0]
            est, ref = self._raw(t0), gt.at(t0)
            dyaw = np.arctan2(ref[1, 0], ref[0, 0]) - np.arctan2(est[1, 0], est[0, 0])
            self.align[:3, :3] = Rotation.from_euler('z', dyaw).as_matrix()
            self.align[:2, 3] = ref[:2, 3] - (self.align[:3, :3] @ est[:3, 3])[:2]

    def _planar(self, t):
        if self.kind == 'dr':
            return self.dr.at(t)
        k = int(np.argmin(np.abs(self.kf_times - t)))
        return self.kf_poses[k] @ np.linalg.inv(self.dr.at(self.kf_times[k])) @ self.dr.at(t)

    def _raw(self, t):
        if self.kind == 'gt':
            return self.gt.at(t)
        P = self._planar(t)
        yaw = np.arctan2(P[1, 0], P[0, 0])
        _, pitch, roll = Rotation.from_matrix(self.attitude.at(t)[:3, :3]).as_euler('ZYX')
        T = np.eye(4)
        T[:3, :3] = Rotation.from_euler('ZYX', [yaw, pitch, roll]).as_matrix()
        T[:2, 3] = P[:2, 3]
        T[2, 3] = np.interp(t, self.depth[0], self.depth[1])
        return T

    def at(self, t):
        return self.align @ self._raw(t)


def sensor_attitude_depth(data, pressure_reference):
    """IMU attitude (Trajectory of rotations) and pressure depth ((t, z) arrays), sensor readings only.

    The Stonefish pressure sensor reports gauge pressure (0 at the surface);
    a real absolute sensor needs the atmosphere removed: --pressure-reference.
    """
    from stonefish_slam.core.depth import G, P_ATM_PA, RHO_SEAWATER
    imu = np.load(os.path.join(data, 'imu.npy'))
    rot = np.tile(np.eye(4), (len(imu), 1, 1))
    rot[:, :3, :3] = Rotation.from_quat(imu[:, 1:5]).as_matrix()
    pressure = np.load(os.path.join(data, 'pressure.npy'))
    offset = P_ATM_PA if pressure_reference == 'absolute' else 0.0
    return Trajectory(imu[:, 0], rot), (pressure[:, 0], (pressure[:, 1] - offset) / (RHO_SEAWATER * G))


def nearest(stamps, t):
    return int(np.argmin(np.abs(stamps - t)))


def box_exit_distance(origin, directions, lower, upper):
    """Distance along each ray from `origin` (inside the box) to the box boundary (slab method)."""
    d = np.where(np.abs(directions) < 1e-12, 1e-12, directions)
    t1, t2 = (np.asarray(lower) - origin) / d, (np.asarray(upper) - origin) / d
    return np.min(np.maximum(t1, t2), axis=1)

# ----------------------------------------------------------------------------- build


def build(args):
    t_start = time.time()
    data = args.data
    os.makedirs(args.out, exist_ok=True)
    odom = np.load(os.path.join(data, 'odom.npy'))
    gt = Trajectory(odom[:, 0], np.array([matrix_from(r[1:4], r[4:8]) for r in odom]))
    if args.slam_bag:
        kf_times, kf_poses, dr = read_slam_bag(args.slam_bag)
        if args.keyframes:      # an offline re-solve of the same record: its keyframes, the record's dead reckoning
            kf = np.loadtxt(args.keyframes, ndmin=2)
            kf_times = kf[:, 0]
            kf_poses = np.array([transform((x, y, z), (0.0, 0.0, yaw)) for _, x, y, z, yaw in kf])
    elif args.poses == 'gt' and args.frames != 'keyframes':
        kf_times, kf_poses, dr = np.empty(0), np.empty((0, 4, 4)), None
    else:
        raise ValueError('--slam-bag is needed for --poses slam | dr and for --frames keyframes')
    poses = PoseSource(args.poses, gt, kf_times, kf_poses, dr, *sensor_attitude_depth(data, args.pressure_reference))

    left_t, left_files = stamps_of(os.path.join(data, 'left'))
    right_t, right_files = stamps_of(os.path.join(data, 'right'))
    fls_t, fls_files = stamps_of(os.path.join(data, 'fls'))
    if args.frames == 'keyframes':
        frame_times = kf_times
    else:                               # a fixed rate (Hz) over the whole run
        frame_times = np.arange(max(fls_t[0], left_t[0]), min(fls_t[-1], left_t[-1]), 1.0 / float(args.frames))
    fls_idx = sorted({nearest(fls_t, t) for t in frame_times})
    cam_idx = sorted({nearest(left_t, t) for t in frame_times})
    if args.max_frames:                 # smoke runs: an even subset
        fls_idx = fls_idx[::max(1, len(fls_idx) // args.max_frames)]
        cam_idx = cam_idx[::max(1, len(cam_idx) // args.max_frames)]

    imu = np.load(os.path.join(data, 'imu.npy'))
    dvl = [json.loads(line) for line in open(os.path.join(data, 'dvl.jsonl'))]
    dvl_t = np.array([d['_t'] for d in dvl])
    # The DVL is mounted rpy (pi, 0, 0) on base_link (bluerov2.scn): body = (x, -y, -z).
    dvl_v = np.array([[d['velocity']['x'], -d['velocity']['y'], -d['velocity']['z']] for d in dvl])
    altitude = np.load(os.path.join(data, 'altitude.npy'))[:, 1]

    def motion(t_left, t_right):
        w = [np.interp(t_left, imu[:, 0], imu[:, 5 + k]) for k in range(3)]
        v = [np.interp(t_left, dvl_t, dvl_v[:, k]) for k in range(3)]
        return body_motion(w, v, t_right - t_left)

    def right_of(i):
        j = nearest(right_t, left_t[i])
        return right_t[j], right_files[j]

    caminfo = json.load(open(os.path.join(data, 'caminfo.json')))
    K = np.array(caminfo['left']['k']).reshape(3, 3)
    size = (caminfo['left']['width'], caminfo['left']['height'])
    T_bl = scn_sensor_origin(args.scn, 'camera_left')
    T_br = scn_sensor_origin(args.scn, 'camera_right')
    # Closest range to resolve: the 1st percentile of the DVL altitude.
    stereo = StereoDepth(K, size, T_bl, T_br, min_range=float(np.percentile(altitude, 1)))

    # The new sonar model takes the FLS layout and mounting from the scene file, like the cameras.
    geom = scn_fls_geometry(args.scn)
    sonar_cfg = ros_params(args.slam_yaml)['sonar']
    print(f'FLS from {args.scn}: depression {geom.depression_deg:.2f} deg; the deployed mapper '
          f'(slam.yaml) uses {sonar_cfg["sonar_tilt_deg"]} deg', flush=True)
    res = args.resolution

    meta_path = os.path.join(args.out, 'meta.json')
    lower = np.array(args.lower, dtype=float)
    upper = np.array(args.upper, dtype=float)
    k_chunk, n_chunks = args.chunk
    if k_chunk > 0:
        # Later chunk: the calibration of chunk 0 is reused so every chunk scores with one model.
        meta = json.load(open(meta_path))
        prior, stride = meta['prior'], meta['beam_stride']
        echo = sonar_ism.EchoModel(**meta['echo'])
        stereo.sigma_d, stereo.sigma_lr, stereo.mismatch = meta['sigma_d'], meta['sigma_lr'], meta['mismatch']
    else:
        meta = calibrate_models(args, stereo, geom, cam_idx, fls_idx, left_t, left_files, fls_files, right_of, motion)
        prior, stride, echo = meta['prior'], meta['beam_stride'], sonar_ism.EchoModel(**meta['echo'])
        meta.update({'align': poses.align.tolist(), 'keyframes': int(len(kf_times)),
                     'camera_frames': len(cam_idx), 'sonar_frames': len(fls_idx), 'chunks_done': []})
    print(json.dumps(meta, indent=1), flush=True)

    def grid(name):
        path = os.path.join(args.out, name + '.npz')
        return EvidenceGrid.load(path) if k_chunk > 0 and os.path.exists(path) else EvidenceGrid(lower, upper, res, prior)

    def sdf_grid(name):
        path = os.path.join(args.out, name + '.npz')
        return (SignedDistanceGrid.load(path) if k_chunk > 0 and os.path.exists(path)
                else SignedDistanceGrid(lower, upper, res))

    camera, sonar = grid('camera'), grid('sonar')
    # Signed-distance channels (tracks/map-m1.md 10): camera votes both ways, sonar votes free space.
    sdf = {name: sdf_grid(name) for name in ('camera_sdf', 'sonar_sdf') if name in args.channels}
    deployed = None
    if 'deployed' in args.channels:
        if n_chunks > 1:
            raise ValueError("the deployed SonarMapping3D octree cannot be resumed: run it in one chunk")
        from stonefish_slam.core.mapping_3d import SonarMapping3D
        deployed = SonarMapping3D(config=deployed_config(args.slam_yaml, args.method_yaml))

    # Sequential channels: the sonar arcs are shared out by the current posterior of the grid they
    # update (sonar_seq: its own; fused_seq: camera + sonar), so frames go in time order.
    seq = {name: grid(name) for name in ('sonar_seq', 'fused_seq') if name in args.channels}
    need_camera = 'camera' in args.channels or 'fused_seq' in seq or 'camera_sdf' in sdf
    events = sorted([(left_t[i], 0, i) for i in cam_idx if need_camera]
                    + [(fls_t[i], 1, i) for i in fls_idx
                       if args.channels & {'sonar', 'sonar_seq', 'fused_seq', 'deployed', 'sonar_sdf'}])
    bounds = np.linspace(frame_times[0], frame_times[-1] + 1e-6, n_chunks + 1)
    events = [e for e in events if bounds[k_chunk] <= e[0] < bounds[k_chunk + 1]
              or (k_chunk == 0 and e[0] < bounds[0]) or (k_chunk == n_chunks - 1 and e[0] >= bounds[-1])]
    t0, done = time.time(), 0
    for _, is_sonar, i in events:
        if not is_sonar:
            tr, fr = right_of(i)
            m = stereo.measure(cv2.imread(left_files[i]), cv2.imread(fr), motion(left_t[i], tr))
            T_wc = poses.at(left_t[i]) @ T_bl
            dirs = m['directions'] @ T_wc[:3, :3].T
            origin = T_wc[:3, 3]
            keep = camera_ism.one_ray_per_voxel(origin + dirs * m['ranges'][:, None], m['eps'], res)
            limits = box_exit_distance(origin, dirs[keep], lower, upper)
            if 'camera' in args.channels or 'fused_seq' in seq:
                pts, ev = camera_ism.ray_evidence(origin, dirs[keep], m['ranges'][keep], m['sigmas'][keep],
                                                  m['eps'][keep], stereo.max_range(), prior, res, limits)
                camera.add_frame(pts, ev)
                if 'fused_seq' in seq:
                    seq['fused_seq'].add_frame(pts, ev)
            if 'camera_sdf' in sdf:
                sdf['camera_sdf'].add_votes(*camera_ism.signed_distance_votes(
                    sdf['camera_sdf'], m, T_wc, stereo.max_range(), keep, limits))
        else:
            image = cv2.imread(fls_files[i], cv2.IMREAD_GRAYSCALE)
            T_wb = poses.at(fls_t[i])
            if 'sonar_sdf' in sdf:
                sdf['sonar_sdf'].add_votes(*sonar_ism.free_space_votes(image, T_wb, echo, geom, prior, res,
                                                                       sdf['sonar_sdf'], stride))
            if 'sonar' in args.channels:
                sonar.add_frame(*sonar_ism.image_evidence(image, T_wb, echo, geom, prior, res, stride))
            for grid in seq.values():
                grid.add_frame(*sonar_ism.image_evidence(image, T_wb, echo, geom, prior, res, stride,
                                                         prior_map=grid))
            if deployed is not None:
                q = Rotation.from_matrix(T_wb[:3, :3]).as_quat()
                deployed.process_sonar_image(image, {
                    'position': dict(zip('xyz', T_wb[:3, 3].tolist())),
                    'orientation': dict(zip('xyzw', q.tolist()))})
        done += 1
        if done % 100 == 0:
            print(f'{done}/{len(events)} frames {time.time() - t0:.0f}s', flush=True)
    if 'camera' in args.channels:
        camera.save(os.path.join(args.out, 'camera.npz'))
    if 'sonar' in args.channels:
        sonar.save(os.path.join(args.out, 'sonar.npz'))
    for name, grid in list(seq.items()) + list(sdf.items()):
        grid.save(os.path.join(args.out, name + '.npz'))
    if deployed is not None:
        np.save(os.path.join(args.out, 'deployed_points.npy'), deployed.get_point_cloud()['points'])

    np.save(os.path.join(args.out, 'trajectory.npy'),
            np.array([poses.at(t)[:3, 3] for t in (kf_times if len(kf_times) else frame_times)]))
    meta.setdefault('chunks_done', []).append([k_chunk, n_chunks, len(events), time.time() - t_start])
    with open(meta_path, 'w') as fh:
        json.dump(meta, fh, indent=1)


def calibrate_models(args, stereo, geom, cam_idx, fls_idx, left_t, left_files, fls_files, right_of, motion):
    """Noise and echo models and the prior, all fitted on a sample of the run's own frames.

    Stereo: the left-right fit gives the mismatch model; the disparity noise is
    refit from depth consistency with the next left frame, moved there by the
    IMU rate and DVL velocity (`StereoDepth.calibrate_temporal`) — sensor
    readings only, so every pose source of a run gets the same calibration.
    Sonar: the intensity mixture. Prior: resolution / median first-surface
    range of both sensors.
    """
    res = args.resolution
    calib_cam = [i for i in cam_idx[::max(1, len(cam_idx) // args.calibration_frames)] if i + 1 < len(left_t)]

    def pair(i):
        tr, fr = right_of(i)
        return cv2.imread(left_files[i]), cv2.imread(fr), motion(left_t[i], tr)

    pairs = [pair(i) for i in calib_cam]
    _, mismatch = stereo.calibrate(pairs)
    sigma_lr = stereo.sigma_lr
    T_bl = stereo.T_base_left
    seqs = [(p, pair(i + 1), np.linalg.inv(T_bl) @ motion(left_t[i], left_t[i + 1]) @ T_bl)
            for p, i in zip(pairs, calib_cam)]
    sigma_d, temporal_mismatch = stereo.calibrate_temporal(seqs)
    calib_fls = fls_idx[::max(1, len(fls_idx) // args.calibration_frames)]
    hist = np.zeros(sonar_ism.LEVELS)
    images = [cv2.imread(fls_files[i], cv2.IMREAD_GRAYSCALE) for i in calib_fls]
    for im in images:
        hist += np.bincount(im.ravel(), minlength=sonar_ism.LEVELS)
    echo = sonar_ism.EchoModel.fit(hist)
    sonar_ranges = np.concatenate([sonar_ism.first_return_ranges(im, echo, geom) for im in images])
    sonar_ranges = sonar_ranges[np.isfinite(sonar_ranges)]
    cam_ranges = np.concatenate([stereo.measure(*p)['ranges'] for p in pairs[:10]])
    rng = np.random.RandomState(0)
    n = min(len(cam_ranges), len(sonar_ranges))
    prior = prior_from_ranges(res, np.concatenate([rng.choice(cam_ranges, n, replace=False),
                                                   rng.choice(sonar_ranges, n, replace=False)]))
    return {'poses': args.poses, 'prior': prior, 'resolution': res, 'sigma_d': sigma_d, 'sigma_lr': sigma_lr,
            'mismatch': mismatch, 'temporal_mismatch': temporal_mismatch, 'stereo_max_range': stereo.max_range(),
            'num_disparities': stereo.num_disparities, 'baseline': stereo.baseline, 'echo': echo.to_dict(),
            'beam_stride': geom.beam_stride(res, float(np.median(sonar_ranges))),
            'calibration_frames': {'camera': len(calib_cam), 'sonar': len(calib_fls)}}


def deployed_config(slam_yaml, method_yaml):
    """SonarMapping3D config exactly as slam_node builds it (slam.py mapping_3d_config)."""
    params = ros_params(slam_yaml)
    m3 = dict(params['mapping_3d'])
    m3.update(ros_params(method_yaml)['mapping_3d'])
    s = params['sonar']
    keys = ('min_probability', 'log_odds_occupied', 'log_odds_free', 'log_odds_min', 'log_odds_max',
            'adaptive_update', 'adaptive_threshold', 'adaptive_max_ratio', 'use_cpp_backend',
            'enable_propagation', 'propagation_radius', 'propagation_sigma', 'use_range_weighting',
            'lambda_decay', 'enable_gaussian_weighting', 'use_dda_traversal', 'bearing_step', 'update_method',
            'sharpness', 'decay_rate', 'min_alpha', 'use_cpp_ray_processor', 'intensity_threshold')
    config = {k: s[k] for k in ('range_max', 'range_min', 'horizontal_fov', 'vertical_fov', 'num_beams',
                                'num_bins', 'sonar_position', 'sonar_tilt_deg')}
    config.update({k: m3[k] for k in keys})
    config.update({'voxel_resolution': m3['map_3d_voxel_size'], 'max_frames': 0, 'dynamic_expansion': True})
    return config

# ----------------------------------------------------------------------------- evaluate


def place_entry(ref, entry):
    """World triangles of one scene entry: an OBJ `path` or a Stonefish `primitive`, posed by `T` or xyz/rpy."""
    T = np.asarray(entry['T']) if 'T' in entry else transform(entry.get('xyz', (0.0, 0.0, 0.0)),
                                                              entry.get('rpy', (0.0, 0.0, 0.0)))
    kind, d = entry.get('primitive'), entry.get('dimensions', {})
    if kind == 'box':
        v, f = ref.box_mesh(d['xyz'])
    elif kind == 'cylinder':
        v, f = ref.cylinder_mesh(d['radius'], d['height'])
    elif kind == 'sphere':
        v, f = ref.sphere_mesh(d['radius'])
    else:
        v, f = ref.load_obj(entry['path'])
    return ref.place_mesh(v, f, entry.get('scale', 1.0), T)


def scene(args):
    """Evaluation spec of a Stonefish world file: the --terrain statics are scene meshes (T1 truth),
    every other static is a known object with its volume (M1 truth) — primitives exactly, models
    from their closed mesh."""
    from stonefish_slam.eval import map_reference as ref
    floats = lambda s: [float(x) for x in s.split()]
    spec = {'source': os.path.abspath(args.world), 'meshes': [], 'objects': []}
    for s in ET.parse(args.world).getroot().iter('static'):
        wt = s.find('world_transform')
        T = transform(floats(wt.get('xyz')), floats(wt.get('rpy')))
        holder = s.find('physical') if s.find('physical') is not None else s
        origin = holder.find('origin')
        if origin is not None:
            T = T @ transform(floats(origin.get('xyz')), floats(origin.get('rpy')))
        entry = {'name': s.get('name'), 'T': T.tolist()}
        kind = s.get('type')
        if kind == 'model':
            mesh = holder.find('mesh')
            entry.update(path=os.path.join(args.data_root, mesh.get('filename')), scale=float(mesh.get('scale', 1.0)))
            v, f = ref.load_obj(entry['path'])
            volume, closed = ref.closed_volume(v * entry['scale'], f)
        else:
            d = {k: floats(val) if k == 'xyz' else float(val) for k, val in s.find('dimensions').attrib.items()}
            entry.update(primitive=kind, dimensions=d)
            volume = {'box': lambda: float(np.prod(d['xyz'])),
                      'cylinder': lambda: float(np.pi * d['radius'] ** 2 * d['height']),
                      'sphere': lambda: float(4.0 / 3.0 * np.pi * d['radius'] ** 3)}[kind]()
            closed = True
        if entry['name'] in args.terrain:
            spec['meshes'].append(entry)
        else:
            entry.update(volume=volume, volume_closed=closed)
            spec['objects'].append(entry)
    if args.truth_objects:
        # The recording's own truth list wins: its volume above the seabed (what a map can see) is
        # the M1 truth, and the volume read here from the same world file is kept as a cross-check.
        listed = {o['name']: o for o in json.load(open(args.truth_objects))['objects']}
        for o in spec['objects']:
            t = listed[o['name']]
            o.update(volume_scene=o['volume'], volume_listed=float(t['volume_m3']),
                     volume=float(t['volume_above_seabed_m3']))
    with open(args.out, 'w') as fh:
        json.dump(spec, fh, indent=1)
    for o in spec['objects']:
        note = '' if o['volume_closed'] else ' (mesh not closed: own volume unreliable)'
        check = f", listed {o['volume_listed']:.4f}, read here {o['volume_scene']:.4f}" if args.truth_objects else ''
        print(f"{o['name']}: M1 truth {o['volume']:.4f} m^3{check}{note}")


def evaluate(args):
    from stonefish_slam.eval import map_reference as ref
    from stonefish_slam.eval.mapping import compare_maps
    region_lo, region_hi = np.array(args.region[:2]), np.array(args.region[2:])
    maps, grids = {}, {}
    for kind in args.poses_list:
        folder = os.path.join(args.maps, kind)
        if not os.path.isdir(folder):
            continue
        exists = lambda name: os.path.exists(os.path.join(folder, name + '.npz'))
        g = {name: EvidenceGrid.load(os.path.join(folder, name + '.npz'))
             for name in ('camera', 'sonar', 'sonar_seq', 'fused_seq') if exists(name)}
        if 'camera' in g and 'sonar' in g:
            g['fused'] = fuse(g['camera'], g['sonar'])
        # Signed-distance channels (tracks/map-m1.md 10); the sonar's votes are free space only, so it is
        # scored inside fused_sdf, not alone.
        sdf = {name: SignedDistanceGrid.load(os.path.join(folder, name + '.npz'))
               for name in ('camera_sdf', 'sonar_sdf') if exists(name)}
        if 'camera_sdf' in sdf:
            g['camera_sdf'] = sdf['camera_sdf']
            if 'sonar_sdf' in sdf:
                g['fused_sdf'] = fuse_signed_distance(sdf['camera_sdf'], sdf['sonar_sdf'])
        grids[kind] = g
        maps[kind] = {name: grid.occupied() for name, grid in g.items()}
        if args.ml_decision:
            # Sensitivity: occupied when the observations favour it (Bayes factor > 1), prior ignored.
            maps[kind].update({name + '_ml': grid.observed() & (grid.evidence > 0) for name, grid in g.items()
                               if isinstance(grid, EvidenceGrid)})
        dep = os.path.join(folder, 'deployed_points.npy')
        if os.path.exists(dep):
            any_grid = next(iter(g.values()))
            occ = np.zeros(any_grid.shape, bool)
            idx, inside = any_grid.index(np.load(dep))
            occ.reshape(-1)[idx] = True
            maps[kind]['deployed'] = occ
    base = next(iter(next(iter(grids.values())).values()))
    res, key_min, shape = base.resolution, base.key_min, base.shape

    # --- reference (evaluation only)
    if args.scene:      # terrain + listed known objects (the `scene` subcommand writes this file)
        spec = json.load(open(args.scene))
        object_tris = [place_entry(ref, o) for o in spec.get('objects', [])]
        terrain_tris = np.concatenate([place_entry(ref, m) for m in spec.get('meshes', [])])
        tris = np.concatenate([terrain_tris] + object_tris)
    else:
        spec, object_tris = {}, []
        tris = place_entry(ref, {'path': args.mesh, 'scale': args.mesh_scale, 'xyz': args.mesh_xyz,
                                 'rpy': args.mesh_rpy})
    samples = ref.sample_surface(tris, args.sample_density)
    gt_top = ref.column_top(samples, key_min[:2], shape[:2], res)
    if object_tris:     # the seabed is known exactly: the terrain without the listed objects
        gt_seabed = ref.column_top(ref.sample_surface(terrain_tris, args.sample_density), key_min[:2], shape[:2], res)
    else:               # one mesh: rolling-ball seabed under it (4.1)
        gt_seabed = ref.seabed_from_top(gt_top, args.seabed_radius, res)
    xs, ys = base.column_centers()
    region = ((xs[:, None] >= region_lo[0]) & (xs[:, None] <= region_hi[0])
              & (ys[None, :] >= region_lo[1]) & (ys[None, :] <= region_hi[1]))
    object_top = true_centre_top = None
    if object_tris:     # M1 truth = the listed volumes over the listed footprints
        labels = ref.footprint_labels(object_tris, key_min[:2], shape[:2], res, args.sample_density)
        count = len(object_tris)
        truths = np.array([float(o['volume']) for o in spec['objects']])
        # 2D obstacle truth of a navigation map: every cell an object touches (tracks/map-m1.md 15.27)
        object_top = ref.object_column_top(object_tris, key_min[:2], shape[:2], res, args.sample_density)
        # M1b' truth (15.33): the scene's top where the vertical line through each footprint column's centre meets
        # the mesh, the height a signed-distance grid resolves in that column (scoring only; known objects only)
        true_centre_top = ref.column_centre_top(tris, labels > 0, key_min[:2], res)
    else:               # M1 truth = structures split from the height field (4.1)
        labels, count, _ = ref.structures(gt_top, gt_seabed, args.min_height, region)
        truths = ref.true_volumes(gt_top, gt_seabed, labels, count, res)
    in_region = lambda p: p[(p[:, 0] >= region_lo[0]) & (p[:, 0] <= region_hi[0])
                            & (p[:, 1] >= region_lo[1]) & (p[:, 1] <= region_hi[1])]
    ref_pts = in_region(samples)
    out = {'region': args.region, 'resolution': res, 'objects': {
        'count': int(count), 'true_volume': truths.tolist(),
        'names': [o.get('name', str(k)) for k, o in enumerate(spec.get('objects', []), 1)],
        'area_cells': [int((labels == k).sum()) for k in range(1, count + 1)]},
        'seabed_radius': args.seabed_radius, 'min_height': args.min_height, 'maps': {}}
    taus = tuple(args.taus)
    for kind, chans in maps.items():
        for name, occ in chans.items():
            pts = (np.argwhere(occ) + key_min + 0.5) * res
            top = np.where(occ.any(axis=2), (np.argmax(occ, axis=2) + key_min[2] + 0.5) * res, np.nan)
            seabed = ref.seabed_from_top(top, args.seabed_radius, res)
            stand = np.nan_to_num(seabed - top, nan=0.0)
            m1a, m1a_mean = ref.volume_accuracy(ref.voxel_volumes(occ, key_min, res, labels, count, gt_seabed), truths)
            est_b = ref.height_volumes(top, seabed, labels, count, res)
            m1b, m1b_mean = ref.volume_accuracy(est_b, truths)
            terms = ref.height_volume_terms(top, seabed, gt_top, gt_seabed, labels, count, res)
            both = region & np.isfinite(top) & np.isfinite(gt_top)
            entry = {
                'occupied_in_region': int(len(in_region(pts))),
                'M1a': m1a_mean, 'M1a_objects': m1a.tolist(),
                'M1b': m1b_mean, 'M1b_objects': m1b.tolist(), 'M1b_est_volume': est_b.tolist(),
                'M1b_terms': terms,
                'T1': compare_maps(in_region(pts), ref_pts, res, taus),
                'T1_vol': ref.volumetric_scores(in_region(pts), ref_pts, gt_top, key_min[:2], res, taus),
                '2D_structure': ref.mask_scores((stand > args.min_height) & region, labels > 0),
                '2D_height_rmse': float(np.sqrt(np.mean((top[both] - gt_top[both]) ** 2))) if both.any() else None,
                '2D_coverage': float(both.sum() / region.sum()),
            }
            if object_top is not None:      # map top above the TRUE seabed vs touched cells (15.27; scoring only)
                entry['2D_structure_seabed'] = ref.seabed_structure_scores(top, gt_seabed, object_top, res, region)
            # map tops above the true scene top by more than dh0, in the region and grid-wide (15.33; scoring only)
            entry['false_obstacles'] = ref.false_obstacle_scores(top, gt_top, res, region)
            grid = grids.get(kind, {}).get(name)
            if true_centre_top is not None and isinstance(grid, SignedDistanceGrid):   # zero-crossing top, true seabed
                entry['M1b_prime'] = ref.height_field_scores(ref.zero_crossing_top(grid), true_centre_top, gt_seabed,
                                                             labels, count, res, truths)
            if kind != 'gt' and 'gt' in maps and name in maps['gt']:
                ref_map = (np.argwhere(maps['gt'][name]) + key_min + 0.5) * res
                entry['T2'] = compare_maps(in_region(pts), in_region(ref_map), res, taus)
            out['maps'][f'{kind}/{name}'] = entry
            print(kind, name, json.dumps({k: entry[k] for k in ('M1a', 'M1b', '2D_coverage')}),
                  'F', {t: round(entry['T1'][f'f@{t:g}']['fscore'], 3) for t in taus}, flush=True)
    os.makedirs(args.out, exist_ok=True)
    with open(os.path.join(args.out, 'metrics.json'), 'w') as fh:
        json.dump(out, fh, indent=1)
    if args.figures:
        figures(args.out, maps, key_min, res, gt_top, gt_seabed, labels, region)


def figures(out, maps, key_min, res, gt_top, gt_seabed, labels, region):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    nx, ny = gt_top.shape
    x0, y0 = key_min[0] * res, key_min[1] * res
    extent = (y0, y0 + ny * res, x0 + nx * res, x0)        # east to the right, north up
    for kind, chans in maps.items():
        names = ['gt mesh'] + list(chans)
        fig, axes = plt.subplots(1, len(names), figsize=(4.2 * len(names), 4.4))
        for ax, name in zip(axes, names):
            if name == 'gt mesh':
                top = gt_top
            else:
                occ = chans[name]
                top = np.where(occ.any(axis=2), (np.argmax(occ, axis=2) + key_min[2] + 0.5) * res, np.nan)
            im = ax.imshow(-top, extent=extent, vmin=-11, vmax=-4, cmap='viridis')
            ax.contour(np.linspace(extent[0], extent[1], ny), np.linspace(extent[3], extent[2], nx)[::-1],
                       region[::-1].astype(float), levels=[0.5], colors='w', linewidths=0.8)
            ax.set_xlim(-20, 20)
            ax.set_ylim(-20, 20)
            ax.set_title(f'{kind}: {name}')
            ax.set_xlabel('east y (m)')
        axes[0].set_ylabel('north x (m)')
        fig.colorbar(im, ax=axes, shrink=0.8, label='height = -z (m)')
        fig.savefig(os.path.join(out, f'top_{kind}.png'), dpi=110, bbox_inches='tight')
        plt.close(fig)
        # Vertical slice through the large structure (east y = -10 m): elevation spread of each map.
        j = int(np.floor(-10.0 / res)) - key_min[1]
        xs = (np.arange(nx) + key_min[0] + 0.5) * res
        fig, axes = plt.subplots(len(chans), 1, figsize=(10, 2.2 * len(chans)), sharex=True)
        for ax, (name, occ) in zip(np.atleast_1d(axes), chans.items()):
            ii, kk = np.nonzero(occ[:, j, :])
            ax.scatter(xs[ii], (kk + key_min[2] + 0.5) * res, s=3, c='C1', label='occupied')
            ax.plot(xs, gt_top[:, j], 'k-', lw=1, label='mesh top')
            ax.set_xlim(-20, 20)
            ax.set_ylim(12, 0)
            ax.set_ylabel('z (m, down)')
            ax.set_title(f'{kind}: {name} — slice east y = -10 m', fontsize=9)
        np.atleast_1d(axes)[-1].set_xlabel('north x (m)')
        fig.savefig(os.path.join(out, f'slice_{kind}.png'), dpi=110, bbox_inches='tight')
        plt.close(fig)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest='cmd', required=True)
    b = sub.add_parser('build')
    b.add_argument('--data', required=True)
    b.add_argument('--slam-bag', help='SLAM record (/stonefish_slam/slam/traj, /dead_reck/odom); '
                                      'not needed for --poses gt at a fixed --frames rate')
    b.add_argument('--keyframes', help='offline keyframe trajectory (rows t x y z yaw, any SE(2) frame) to use instead '
                                       "of the record's /slam/traj; the record still supplies the dead reckoning")
    b.add_argument('--scn', required=True, help='robot .scn with the camera <origin>s (bluerov2.scn)')
    b.add_argument('--slam-yaml', required=True)
    b.add_argument('--method-yaml', required=True, help='config/mapping/method_<update_method>.yaml')
    b.add_argument('--poses', choices=('slam', 'dr', 'gt'), required=True)
    b.add_argument('--representation', choices=sorted(CHANNEL_PRESETS), default=DEFAULT_REPRESENTATION,
                   help='channel set used when --channels is not given: tsdf = ' + CHANNEL_PRESETS['tsdf']
                        + '; logodds = ' + CHANNEL_PRESETS['logodds'])
    b.add_argument('--channels', default=None,
                   help='overrides --representation. camera, sonar (p0 arcs), deployed (SonarMapping3D), sonar_seq / fused_seq '
                        '(arcs shared by the sonar-only / integrated posterior), camera_sdf / sonar_sdf '
                        '(signed-distance votes; evaluate scores camera_sdf and fused_sdf = both pooled)')
    b.add_argument('--frames', default='keyframes',
                   help="'keyframes' (SLAM keyframe stamps) or a rate in Hz; the pose between keyframes is "
                        "the keyframe plus the dead-reckoning increment, as slam_node publishes it")
    b.add_argument('--resolution', type=float, default=0.3, help='m; slam.yaml mapping_3d.map_3d_voxel_size')
    b.add_argument('--lower', type=float, nargs=3, default=(-45.0, -45.0, -1.0))
    b.add_argument('--upper', type=float, nargs=3, default=(45.0, 45.0, 13.0))
    b.add_argument('--calibration-frames', type=int, default=60)
    b.add_argument('--max-frames', type=int, default=0, help='0 = all selected frames; >0 = even subset')
    b.add_argument('--chunk', type=int, nargs=2, default=(0, 1), metavar=('K', 'N'),
                   help='process the K-th of N equal time spans; K > 0 resumes the grids and calibration '
                        'that chunk K-1 left in --out (one heavy-lock slot per chunk)')
    b.add_argument('--pressure-reference', choices=('gauge', 'absolute'), default='gauge',
                   help='gauge: Stonefish FluidPressure (0 at the surface); absolute: subtract one atmosphere')
    b.add_argument('--out', required=True)
    e = sub.add_parser('evaluate')
    e.add_argument('--maps', required=True, help='folder holding one sub-folder per pose source')
    e.add_argument('--poses-list', nargs='+', default=('slam', 'dr', 'gt'))
    truth = e.add_mutually_exclusive_group(required=True)
    truth.add_argument('--mesh', help='one scene mesh (structures split from its height field, 4.1)')
    truth.add_argument('--scene', help="JSON written by the 'scene' subcommand: terrain meshes + known objects")
    e.add_argument('--mesh-scale', type=float, default=1.0)
    e.add_argument('--mesh-xyz', type=float, nargs=3, default=(0.0, 0.0, 0.0))
    e.add_argument('--mesh-rpy', type=float, nargs=3, default=(0.0, 0.0, 0.0))
    e.add_argument('--region', type=float, nargs=4, default=(-7.5, -7.5, 7.5, 7.5), help='x0 y0 x1 y1')
    e.add_argument('--seabed-radius', type=float, default=7.5)
    e.add_argument('--min-height', type=float, default=0.6)
    e.add_argument('--sample-density', type=float, default=100.0)
    e.add_argument('--taus', type=float, nargs='+', default=(0.3, 0.6, 1.0))
    e.add_argument('--figures', action='store_true')
    e.add_argument('--ml-decision', action='store_true',
                   help='also score each evidence grid with the maximum-likelihood decision (evidence > 0)')
    e.add_argument('--out', required=True)
    s = sub.add_parser('scene', help='evaluation truth (terrain + known objects) from a Stonefish world file')
    s.add_argument('--world', required=True, help='world .scn with <static> terrain and objects')
    s.add_argument('--data-root', required=True, help='folder the .scn mesh paths are relative to')
    s.add_argument('--terrain', nargs='+', default=('infrastructure',), help='statics that are terrain, not objects')
    s.add_argument('--truth-objects', help="the recording's objects.json (sim-data ground_truth.py): its "
                                           "volume_above_seabed_m3 becomes the M1 truth, matched by name")
    s.add_argument('--out', required=True)
    args = p.parse_args(argv)
    if args.cmd == 'build':
        args.channels = set((args.channels or CHANNEL_PRESETS[args.representation]).split(','))
        build(args)
    elif args.cmd == 'scene':
        scene(args)
    else:
        evaluate(args)


if __name__ == '__main__':
    main()
