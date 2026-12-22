"""Offline preparation, derived from prep_slam.py. No truth in the SLAM branch.
gt reproduces the morning reference. gt-wide uses the sensor box and replay DVL.
"""
import json
import os
import sqlite3
import struct
import sys
import time
import types
from types import SimpleNamespace

import numpy as np

WT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
for _n, _s in (('stonefish_slam', ''), ('stonefish_slam.core', '/core'), ('stonefish_slam.eval', '/eval')):
    _m = types.ModuleType(_n)
    _m.__path__ = [WT + '/stonefish_slam' + _s]       # package __init__ (gtsam, ROS) stays out
    sys.modules[_n] = _m
sys.path.insert(0, WT + '/scripts')
sys.path.insert(0, os.path.join(WT, '..', 'replay'))
import camera_sonar_map as csm  # noqa: E402
import smr_score as ss  # noqa: E402

from scipy.spatial.transform import Rotation  # noqa: E402

SCN = os.environ['KRIT_SCENE']


def _log(msg):
    print(time.strftime('%H:%M:%S'), msg, flush=True)


def read_odom_full(db, topic):
    """(t, x, y, z, qx, qy, qz, qw) of a nav_msgs/Odometry topic (CDR) — smr_score.read_odom's parsing, quaternion kept."""
    c = sqlite3.connect(db)
    tid = c.execute('select id from topics where name=?', (topic,)).fetchone()[0]
    out = []
    for (d,) in c.execute('select data from messages where topic_id=? order by timestamp', (tid,)):
        d = d[4:]
        o = 0
        sec, nsec = struct.unpack_from('<iI', d, o); o += 8
        n, = struct.unpack_from('<I', d, o); o += 4 + n; o = (o + 3) & ~3
        n, = struct.unpack_from('<I', d, o); o += 4 + n; o = (o + 7) & ~7
        x, y, z, qx, qy, qz, qw = struct.unpack_from('<7d', d, o)
        out.append((sec + nsec * 1e-9, x, y, z, qx, qy, qz, qw))
    a = np.array(out)
    a = a[np.argsort(a[:, 0], kind='stable')]
    _, i = np.unique(a[:, 0], return_index=True)
    return a[i]


def se2(x, y, th):
    c, s = np.cos(th), np.sin(th)
    return np.array([[c, -s, x], [s, c, y], [0.0, 0.0, 1.0]])


class SlamPoses:
    def __init__(self, run):
        db = f'{run}/bag/bag_0.db3'
        self.t_kf, _, _ = ss.read_dump(f'{run}/loop_dump.pkl')
        P, missing, info = ss.node_final_of(db, len(self.t_kf))
        if P is None:
            raise SystemExit(f'node final missing: {missing}')
        self.kf = P.copy()
        dr = read_odom_full(db, '/dead_reck/odom')
        self.dr_t = dr[:, 0]
        e = Rotation.from_quat(dr[:, 4:8]).as_euler('ZYX')        # yaw, pitch, roll
        self.dr_xy, self.dr_z = dr[:, 1:3], dr[:, 3]
        self.dr_yaw, self.dr_pitch, self.dr_roll = np.unwrap(e[:, 0]), np.unwrap(e[:, 1]), np.unwrap(e[:, 2])
        self.info = dict(run=run, keyframes=int(len(self.t_kf)), traj=info)

    def _dr(self, t):
        i = lambda a: np.interp(t, self.dr_t, a)  # noqa: E731
        return i(self.dr_xy[:, 0]), i(self.dr_xy[:, 1]), i(self.dr_yaw)

    def at(self, t):
        k = int(np.argmin(np.abs(self.t_kf - t)))
        x0, y0, a0 = self._dr(self.t_kf[k])
        x1, y1, a1 = self._dr(t)
        M = se2(*self.kf[k]) @ np.linalg.inv(se2(x0, y0, a0)) @ se2(x1, y1, a1)
        yaw = np.arctan2(M[1, 0], M[0, 0])
        pitch = np.interp(t, self.dr_t, self.dr_pitch)
        roll = np.interp(t, self.dr_t, self.dr_roll)
        T = np.eye(4)
        T[:3, :3] = Rotation.from_euler('ZYX', [yaw, pitch, roll]).as_matrix()
        T[:3, 3] = [M[0, 2], M[1, 2], np.interp(t, self.dr_t, self.dr_z)]
        return T


def replay_velocity(db):
    """stonefish DVL CDR: header then geometry_msgs/Vector3, little endian."""
    with sqlite3.connect('file:' + db + '?mode=ro&immutable=1', uri=True) as con:
        tid, = con.execute("select id from topics where name='/bluerov2/dvl'").fetchone()
        rows = []
        for data, in con.execute("select data from messages where topic_id=? order by timestamp", (tid,)):
            assert data[:2] == b'\0\1'
            sec, ns, n = struct.unpack_from('<iII', data, 4)
            x, y, z = struct.unpack_from('<3d', data, 4 + ((12+n+7) & ~7))
            rows.append((sec + ns*1e-9, x, -y, -z))
    samples = np.array(rows)
    assert np.all(np.diff(samples[:, 0]) >= 0)
    return samples[:, 0], samples[:, 1:]


def prep(kind, run, data, out, db=None, pose_loader=SlamPoses):
    import cv2
    cv2.setNumThreads(int(os.environ.get('MAP_D_CV_THREADS', '2')))
    from stonefish_slam.core import camera_ism
    from stonefish_slam.core.stereo_depth import StereoDepth, body_motion
    args = SimpleNamespace(data=data, scn=SCN, poses=kind, frames='1.0', resolution=0.3, lower=(-45.0, -45.0, -1.0),
                           upper=(45.0, 45.0, 13.0), calibration_frames=60, pressure_reference='gauge', out=out)
    # ---- set-up as height_posterior_map.prep (lines copied; only the pose source differs) ----
    extra = {}
    if kind in ('gt', 'gt-wide'):
        odom = np.load(os.path.join(data, 'odom.npy'))
        gt = csm.Trajectory(odom[:, 0], np.array([csm.matrix_from(r[1:4], r[4:8]) for r in odom]))
        poses = csm.PoseSource('gt', gt, np.empty(0), np.empty((0, 4, 4)), None,
                               *csm.sensor_attitude_depth(data, args.pressure_reference))
    else:
        poses = pose_loader(run)
        extra = poses.info
    left_t, left_files = csm.stamps_of(os.path.join(data, 'left'))
    right_t, right_files = csm.stamps_of(os.path.join(data, 'right'))
    fls_t, fls_files = csm.stamps_of(os.path.join(data, 'fls'))
    frame_times = np.arange(max(fls_t[0], left_t[0]), min(fls_t[-1], left_t[-1]), 1.0 / float(args.frames))
    fls_idx = sorted({csm.nearest(fls_t, t) for t in frame_times})
    cam_idx = sorted({csm.nearest(left_t, t) for t in frame_times})
    imu = np.load(os.path.join(data, 'imu.npy'))
    if kind == 'gt':
        dvl = [json.loads(line) for line in open(os.path.join(data, 'dvl.jsonl'))]
        dvl_t = np.array([d['_t'] for d in dvl])
        dvl_v = np.array([[d['velocity']['x'], -d['velocity']['y'], -d['velocity']['z']] for d in dvl])
    else:
        dvl_t, dvl_v = replay_velocity(db)
        extra.update(velocity_bag=os.path.basename(db), velocities=len(dvl_t))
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
    if kind != 'gt':
        xy = (s_poses @ geom.T_base_sonar)[:, :2, 3]
        args.lower = (*list(xy.min(0) - geom.range_max), -1.0)
        args.upper = (*list(xy.max(0) + geom.range_max), 13.0)
        extra.update(lower=args.lower, upper=args.upper)
    meta['pose_source'] = dict(kind=kind, **extra)
    np.savez(args.out, imgs=imgs, poses=s_poses, times=s_times, floor=floor,
             geom=np.array([np.degrees(geom.bearings[-1] - geom.bearings[0]), np.degrees(geom.vertical_fov),
                            geom.num_beams, geom.num_bins, geom.range_min, geom.range_max]),
             T_base_sonar=geom.T_base_sonar, echo=json.dumps(meta['echo']), prior=meta['prior'],
             stride=meta['beam_stride'], cam_origin=np.array(origins), cam_dirs=np.concatenate(dirs),
             cam_r=np.concatenate(rr), cam_sig=np.concatenate(sg), cam_eps=np.concatenate(ep), cam_n=np.array(cnt),
             cam_times=np.array(c_times), cam_R=stereo.max_range(), lower=np.array(args.lower),
             upper=np.array(args.upper), resolution=args.resolution, meta=json.dumps(meta, default=float))
    _log(f'prep written {args.out}: sonar frames {len(fls_idx)}, camera frames {len(cam_idx)}, camera rays {sum(cnt)}; '
         f'pose source {json.dumps(extra, default=float)[:400]}')


if __name__ == '__main__':
    a = sys.argv[1:]
    if a[0] == 'gt':
        prep('gt', None, a[1], a[2])
    elif a[0] in ('gt-wide', 'slam'):
        prep(*a)
    else:
        raise ValueError(a)
