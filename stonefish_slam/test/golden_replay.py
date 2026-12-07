"""Golden replay: drive the real SLAMNode callback with a fixed sonar+odometry slice.

Why this exists
    The cleanup track (refactor/cleanup) must not change what the pipeline computes.
    Deleting dead code and splitting `slam.py` are only "behaviour preserving" if
    the same input still produces the same keyframe poses, point clouds and maps.
    This module is the fixed-input / recorded-output pair that checks it.

How it works
    A short slice of a simulator bag (80 sonar frames + the nearest odometry and
    altitude sample, see `scripts/golden_replay.py --help`) is fed straight into
    `SLAMNode.slam_callback_integrated`, bypassing ROS transport, so the result does
    not depend on message timing or host load.  Everything downstream of the
    callback is the production code: CFAR features, FFT seed, ICP, ISAM2, NSSM+PCM,
    2D and 3D mapping.

Outputs (`collect`)
    per-keyframe: SLAM pose (x, y, theta), dead-reckoning pose, global point cloud;
    2D map array; 3D map occupied-voxel centres; the `[INSTR]` counters.
    `compare` reports each quantity against an explicit tolerance.

Needs rclpy, gtsam and the built `.so` files; run through `scripts/golden_replay.py`.
"""
import os
import numpy as np

# Explicit tolerances (float64 unless noted).  Poses and clouds come from the same
# deterministic code path, so a refactor that keeps the arithmetic keeps them to
# round-off; the margin below absorbs libpointmatcher / OpenMP summation order.
TOL = {
    'pose': 1e-6,          # m / rad, SLAM and DR poses
    'cloud': 1e-4,         # m, transformed point cloud (float32 storage)
    'map2d': 0,            # uint8 grey levels: must be identical
    'map3d': 1e-6,         # occupied voxels [x, y, z, log_odds], sorted; max |d|
}

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def _make_node(overrides):
    import rclpy
    from stonefish_slam.core.slam import SLAMNode

    cfg = os.path.join(REPO, 'config')
    args = ['--ros-args',
            '--params-file', os.path.join(cfg, 'slam.yaml'),
            '--params-file', os.path.join(cfg, 'mapping', 'method_iwlo.yaml'),
            '-p', 'icp_config:=' + os.path.join(cfg, 'icp.yaml')]
    # filter.skip=1: the slice already holds every 5th sonar frame of the bag,
    # so the extractor must not skip a second time.
    # nssm.min_st_sep 4: the slice is 13 keyframes, shorter than the deployed
    # exclusion zone (15), which would leave the loop-closure search unexercised.
    base = {'filter.skip': 1, 'nssm.min_st_sep': 4}
    base.update(overrides or {})
    for k, v in base.items():
        args += ['-p', f'{k}:={str(v).lower() if isinstance(v, bool) else v}']
    if not rclpy.ok():
        rclpy.init(args=args)
    return SLAMNode()


def replay(npz_path, overrides=None, max_frames=None):
    """Feeds the slice through the callback and returns the node (state intact)."""
    from builtin_interfaces.msg import Time
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image, Range

    data = np.load(npz_path)
    # scipy.optimize.shgo (SSM/NSSM global initialisation) draws from numpy's global
    # generator, so an unseeded process is not repeatable.  Seeding here changes the
    # test driver only; the production node is untouched.
    np.random.seed(0)
    node = _make_node(overrides)
    n = len(data['sonar']) if max_frames is None else min(max_frames, len(data['sonar']))
    for i in range(n):
        stamp = Time(sec=int(data['stamp_ns'][i] // 10**9),
                     nanosec=int(data['stamp_ns'][i] % 10**9))
        rng = Range()
        rng.range = float(data['altitude'][i])
        node._altitude_callback(rng)

        img = data['sonar'][i]
        sonar = Image()
        sonar.header.stamp = stamp
        sonar.height, sonar.width = img.shape
        sonar.encoding, sonar.step = 'mono8', img.shape[1]
        sonar.data = img.tobytes()

        o = data['odom'][i]
        odom = Odometry()
        odom.header.stamp = stamp
        p = odom.pose.pose
        p.position.x, p.position.y, p.position.z = map(float, o[0:3])
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = map(float, o[3:7])
        t = odom.twist.twist
        t.linear.x, t.linear.y, t.linear.z = map(float, o[7:10])
        t.angular.x, t.angular.y, t.angular.z = map(float, o[10:13])

        node.slam_callback_integrated(sonar, odom)
    return node


def collect(node):
    """Reduces the node state to plain arrays (the golden record)."""
    kfs = node.fg.keyframes
    out = {
        'n_keyframes': np.array(len(kfs)),
        'pose': np.array([[k.pose.x(), k.pose.y(), k.pose.theta()] for k in kfs]),
        'dr_pose': np.array([[k.dr_pose.x(), k.dr_pose.y(), k.dr_pose.theta()] for k in kfs]),
        'cloud': (np.concatenate([k.transf_points for k in kfs]) if kfs else np.zeros((0, 2))),
        # FFT seed handed to ICP for each keyframe (nan = none): tells FFT drift from ICP drift.
        'fft_seed': np.array([
            [t.x(), t.y(), t.theta()] if (t := getattr(k, 'fft_transform', None)) is not None
            else [np.nan] * 3 for k in kfs]),
        'n_points': np.array([len(k.points) for k in kfs]),
        'n_constraints': np.array([len(k.constraints) for k in kfs]),
    }
    mapper = getattr(node, 'mapper', None)
    if mapper is not None:
        m = mapper.get_map_image()
        out['map2d'] = np.zeros((0, 0), np.uint8) if m is None else np.asarray(m)
    mapper_3d = getattr(node, 'mapper_3d', None)
    if mapper_3d is not None:
        # C++ octree backend (the deployed one): Nx4 [x, y, z, log_odds] of occupied voxels.
        cells = mapper_3d.cpp_octree.get_occupied_cells(threshold=float(mapper_3d.min_probability))
        cells = np.asarray(cells, np.float64).reshape(-1, 4)
        out['map3d'] = cells[np.lexsort(cells[:, ::-1].T)] if len(cells) else cells
    out['instr'] = np.array(sorted(node.instr.items()), dtype=object)
    return out


def save(rec, path):
    np.savez_compressed(path, **rec)


#: With loop-closure search on (`nssm.enable`), two replays of the *same* code differ:
#: measured 2026-12-07, poses up to 0.53 m, 4-5 loop constraints, +-3 % map cells.  With
#: `nssm.enable=false` the replay is bit-identical run to run.  So the NSSM replay is
#: compared coarsely (catches a broken pipeline, not a changed decimal), and the strict
#: replay is the one that proves "same arithmetic".
LOOSE = {'pose_m': 1.0, 'cloud_m': 1.5, 'constraints': 3, 'map_cells_frac': 0.1}


def compare_loose(rec, gold):
    """Coarse comparison for the nondeterministic NSSM replay; same row format as `compare`."""
    rows = []

    def add(name, ok, detail):
        rows.append((name, bool(ok), detail))

    add('n_keyframes', int(rec['n_keyframes']) == int(gold['n_keyframes']),
        f"{int(rec['n_keyframes'])} vs {int(gold['n_keyframes'])}")
    add('dr_pose', np.array_equal(rec['dr_pose'], gold['dr_pose']), 'DR input is fixed: exact')
    add('fft_seed', np.array_equal(np.nan_to_num(rec['fft_seed']), np.nan_to_num(gold['fft_seed'])),
        'FFT seeds are loop-independent: exact')
    add('n_points', np.array_equal(rec['n_points'], gold['n_points']), 'CFAR output: exact')
    d = float(np.abs(rec['pose'] - gold['pose']).max())
    add('pose', d <= LOOSE['pose_m'], f"max|d|={d:.3f} (loose {LOOSE['pose_m']})")
    c1, c2 = int(np.sum(rec['n_constraints'])), int(np.sum(gold['n_constraints']))
    add('n_constraints', abs(c1 - c2) <= LOOSE['constraints'], f'{c1} vs {c2}')
    a, b = int((np.asarray(rec['map2d']) > 0).sum()), int((np.asarray(gold['map2d']) > 0).sum())
    add('map2d_cells', abs(a - b) <= LOOSE['map_cells_frac'] * b, f'{a} vs {b} nonzero cells')
    a, b = len(rec['map3d']), len(gold['map3d'])
    add('map3d_voxels', abs(a - b) <= LOOSE['map_cells_frac'] * b, f'{a} vs {b} voxels')
    return rows


def compare(rec, gold):
    """Returns a list of (name, ok, detail) for every recorded quantity (strict)."""
    rows = []

    def add(name, ok, detail):
        rows.append((name, bool(ok), detail))

    add('n_keyframes', int(rec['n_keyframes']) == int(gold['n_keyframes']),
        f"{int(rec['n_keyframes'])} vs {int(gold['n_keyframes'])}")
    for key, tol in (('pose', TOL['pose']), ('dr_pose', TOL['pose'])):
        a, b = np.asarray(rec[key]), np.asarray(gold[key])
        if a.shape != b.shape:
            add(key, False, f'shape {a.shape} vs {b.shape}')
            continue
        d = float(np.abs(a - b).max()) if a.size else 0.0
        add(key, d <= tol, f'max|d|={d:.3e} (tol {tol:g})')
    a, b = np.asarray(rec['cloud']), np.asarray(gold['cloud'])
    if a.shape != b.shape:
        add('cloud', False, f'shape {a.shape} vs {b.shape}')
    else:
        d = float(np.abs(a - b).max()) if a.size else 0.0
        add('cloud', d <= TOL['cloud'], f'max|d|={d:.3e} (tol {TOL["cloud"]:g})')
    for key in ('n_points', 'n_constraints'):
        add(key, np.array_equal(rec[key], gold[key]), f'sum {int(np.sum(rec[key]))} vs {int(np.sum(gold[key]))}')
    if 'map2d' in gold:
        a, b = np.asarray(rec['map2d']), np.asarray(gold['map2d'])
        same = a.shape == b.shape and int(np.abs(a.astype(int) - b.astype(int)).max(initial=0)) <= TOL['map2d']
        add('map2d', same, f'shape {a.shape} vs {b.shape}, nonzero {int((a > 0).sum())} vs {int((b > 0).sum())}')
    if 'map3d' in gold:
        a, b = np.asarray(rec['map3d']), np.asarray(gold['map3d'])
        if a.shape != b.shape:
            add('map3d', False, f'shape {a.shape} vs {b.shape}')
        else:
            d = float(np.abs(a - b).max()) if a.size else 0.0
            add('map3d', d <= TOL['map3d'], f'{len(a)} voxels, max|d|={d:.3e} (tol {TOL["map3d"]:g})')
    ia, ib = dict(map(tuple, rec['instr'])), dict(map(tuple, gold['instr']))
    add('instr', ia == ib, 'equal' if ia == ib else str({k: (ia.get(k), ib.get(k)) for k in set(ia) | set(ib) if ia.get(k) != ib.get(k)}))
    return rows
