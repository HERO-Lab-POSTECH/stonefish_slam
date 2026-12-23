"""Offline ground truth from the simulator scene — PRIVILEGED, never on the runtime path.

Everything here reads things a tank or sea run does not have: the ground-truth
odometry topic, the Stonefish scene mesh and its placement. It exists only to make
training labels for the camera detector and evaluation labels for C1/F1 and for
sonar-point classes. `test_camera_class_runtime_isolation.py` holds the runtime
modules to never importing this directory.

Frames: world = world_ned (NED). Body = Stonefish robot frame (x fwd, y right,
z down), the frame the .scn <origin> values are written in. A camera-type sensor
(ColorCamera and FLS both) looks along its +Z with image x along +X and image y
along +Y (bluerov2.scn stereo comment, Camera.cpp:76-77 per that comment).
"""

import sqlite3

import numpy as np


# ----------------------------------------------------------------------------- bag io
class Db3:
    """Read a rosbag2 sqlite3 file directly (the archived bag's metadata points
    at a .zstd file, the decompressed .db3 sits next to it)."""

    def __init__(self, path):
        from rosbags.typesys import Stores, get_typestore
        self.con = sqlite3.connect(f'file:{path}?mode=ro', uri=True)
        self.ts = get_typestore(Stores.ROS2_HUMBLE)
        self.topics = {name: (tid, typ) for tid, name, typ in
                       self.con.execute('select id, name, type from topics')}

    def raw(self, topic, t0=None, t1=None):
        tid, typ = self.topics[topic]
        q = 'select timestamp, data from messages where topic_id=?'
        args = [tid]
        if t0 is not None:
            q += ' and timestamp>=?'
            args.append(int(t0))
        if t1 is not None:
            q += ' and timestamp<=?'
            args.append(int(t1))
        q += ' order by timestamp'
        for t, d in self.con.execute(q, args):
            yield t, d, typ

    def messages(self, topic, **kw):
        for t, d, typ in self.raw(topic, **kw):
            yield t, self.ts.deserialize_cdr(d, typ)


def stamp_s(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def image_array(msg):
    img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
    if msg.encoding.lower() == 'rgb8':
        img = img[..., ::-1]
    return np.ascontiguousarray(img)


# ----------------------------------------------------------------------------- poses
def quat_to_rot(q):
    """(x, y, z, w) -> 3x3."""
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rpy_to_rot(roll, pitch, yaw):
    """Stonefish composes rpy as Rz(yaw) * Ry(pitch) * Rx(roll) (bluerov2.scn fls comment)."""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


class GtTrack:
    """Ground-truth odometry (world_ned <- body) interpolated at arbitrary stamps."""

    def __init__(self, db, topic='/bluerov2/odometry'):
        rows = []
        for _, m in db.messages(topic):
            p, q = m.pose.pose.position, m.pose.pose.orientation
            rows.append((stamp_s(m.header), p.x, p.y, p.z, q.x, q.y, q.z, q.w))
        a = np.array(rows)
        a = a[np.argsort(a[:, 0], kind='stable')]
        self.t, self.p, self.q = a[:, 0], a[:, 1:4], a[:, 4:8]

    def pose(self, t):
        """Returns (R_wb, p_wb) at stamp t (linear position, nlerp attitude)."""
        i = int(np.clip(np.searchsorted(self.t, t), 1, len(self.t) - 1))
        t0, t1 = self.t[i - 1], self.t[i]
        a = 0.0 if t1 == t0 else float(np.clip((t - t0) / (t1 - t0), 0, 1))
        p = (1 - a) * self.p[i - 1] + a * self.p[i]
        q0, q1 = self.q[i - 1], self.q[i]
        if np.dot(q0, q1) < 0:
            q1 = -q1
        q = (1 - a) * q0 + a * q1
        q /= np.linalg.norm(q)
        return quat_to_rot(q), p


# ----------------------------------------------------------------------------- scene
def load_scene_mesh(obj_path, scale, xyz, rpy=(0.0, 0.0, 0.0)):
    """Vertices (world_ned) and triangles of a Stonefish <static> mesh."""
    V, F = [], []
    for line in open(obj_path):
        if line.startswith('v '):
            V.append([float(x) for x in line.split()[1:4]])
        elif line.startswith('f '):
            idx = [int(t.split('/')[0]) - 1 for t in line.split()[1:]]
            for k in range(1, len(idx) - 1):   # fan-triangulate polygons
                F.append([idx[0], idx[k], idx[k + 1]])
    V = np.array(V, np.float64) * scale
    V = V @ rpy_to_rot(*rpy).T + np.asarray(xyz, np.float64)
    return V, np.array(F, np.int64)


class Raycaster:
    """Open3D Embree raycasting on the scene mesh."""

    def __init__(self, V, F):
        import open3d as o3d
        self.o3d = o3d
        self.scene = o3d.t.geometry.RaycastingScene()
        mesh = o3d.t.geometry.TriangleMesh()
        mesh.vertex.positions = o3d.core.Tensor(V.astype(np.float32))
        mesh.triangle.indices = o3d.core.Tensor(F.astype(np.int32))
        self.scene.add_triangles(mesh)

    def cast(self, origins, dirs):
        """origins, dirs: (N, 3). Returns (t_hit (inf = miss), triangle id (-1 = miss))."""
        rays = np.concatenate([origins, dirs], 1).astype(np.float32)
        ans = self.scene.cast_rays(self.o3d.core.Tensor(rays))
        t = ans['t_hit'].numpy()
        tri = ans['primitive_ids'].numpy().astype(np.int64)
        tri[~np.isfinite(t)] = -1
        return t, tri


# ----------------------------------------------------------------------------- sensors
class PinholeSensor:
    """Camera mounted on the body; K from CameraInfo, extrinsic from the .scn."""

    def __init__(self, K, width, height, xyz, rpy):
        self.K = np.asarray(K, np.float64).reshape(3, 3)
        self.w, self.h = int(width), int(height)
        self.R_bc = rpy_to_rot(*rpy)
        self.t_bc = np.asarray(xyz, np.float64)

    def pixel_rays(self, R_wb, p_wb, step=1):
        """World rays through pixel centres on a grid of `step` px."""
        us = np.arange(step / 2.0 - 0.5, self.w, step)
        vs = np.arange(step / 2.0 - 0.5, self.h, step)
        uu, vv = np.meshgrid(us, vs)
        d = np.stack([(uu - self.K[0, 2]) / self.K[0, 0],
                      (vv - self.K[1, 2]) / self.K[1, 1],
                      np.ones_like(uu)], -1).reshape(-1, 3)
        d /= np.linalg.norm(d, axis=1, keepdims=True)
        R_wc = R_wb @ self.R_bc
        o = p_wb + R_wb @ self.t_bc
        return np.broadcast_to(o, d.shape).copy(), d @ R_wc.T, (len(vs), len(us))
