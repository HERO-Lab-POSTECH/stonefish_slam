# SPDX-FileCopyrightText: 2026 Seungmin Kim
#
# SPDX-License-Identifier: GPL-3.0-or-later
"""Ground-truth reference of a simulated scene and the map-specific metrics.

Evaluation only: the scene mesh is what the simulator rendered; nothing in the
estimation path reads it. The generic shape metrics (F-score, Chamfer, IoU, the
box-based M1) are in `stonefish_slam.eval.mapping`; this module adds what needs
the scene: surface samples, the 2D height field, the seabed / structure split,
true volumes, and the height-integrated volume estimate M1b.

Conventions
    World frame world_ned (z down). The "top" of a column is its smallest z.
    Columns are the (x, y) cells of an `EvidenceGrid` (same key alignment), so
    reference and map 2D fields line up cell for cell.

Structure / seabed split (fixed before any map was scored)
    seabed     grey opening of the height field with a disk larger than the
               widest structure: what a ball of that radius rolling under the
               surface can reach (rolling-ball ground filter).
    structure  connected cells standing more than `min_height` above it. The
               default min_height is two voxels: a structure lower than that
               has no measurable volume at the map's resolution.
    volume     integral of (top - seabed) over the structure's footprint inside
               the evaluation region; the mesh is a surface, not a closed solid,
               so this is the volume it defines.
"""
import numpy as np
from scipy import ndimage


def load_obj(path):
    """Vertices (V, 3) and triangle vertex indices (T, 3) of a Wavefront OBJ (polygons fanned)."""
    vertices, faces = [], []
    with open(path) as fh:
        for line in fh:
            if line.startswith('v '):
                vertices.append([float(x) for x in line.split()[1:4]])
            elif line.startswith('f '):
                idx = [int(t.split('/')[0]) - 1 for t in line.split()[1:]]
                faces.extend([idx[0], idx[k], idx[k + 1]] for k in range(1, len(idx) - 1))
    return np.array(vertices), np.array(faces, dtype=np.int64)


def place_mesh(vertices, faces, scale, T_world_mesh):
    """World triangles (T, 3, 3): p_world = R (scale p) + t, Stonefish <mesh scale> + <world_transform>."""
    v = np.asarray(vertices, dtype=float) * scale
    v = v @ np.asarray(T_world_mesh)[:3, :3].T + np.asarray(T_world_mesh)[:3, 3]
    return v[np.asarray(faces)]


def sample_surface(triangles, density, seed=0):
    """Points spread uniformly over the mesh, `density` per square metre (fixed seed)."""
    a, b, c = triangles[:, 0], triangles[:, 1], triangles[:, 2]
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    rng = np.random.RandomState(seed)
    count = int(np.ceil(area.sum() * density))
    pick = rng.choice(len(triangles), size=count, p=area / area.sum())
    r1, r2 = np.sqrt(rng.uniform(size=count)), rng.uniform(size=count)
    return ((1 - r1)[:, None] * a[pick] + (r1 * (1 - r2))[:, None] * b[pick] + (r1 * r2)[:, None] * c[pick])


def column_top(points, key_min_xy, shape_xy, resolution):
    """Smallest z per (x, y) column of the given points; NaN for empty columns."""
    ij = np.floor(np.asarray(points)[:, :2] / resolution).astype(np.int64) - np.asarray(key_min_xy)
    ok = np.all((ij >= 0) & (ij < np.array(shape_xy)), axis=1)
    top = np.full(tuple(shape_xy), np.inf)
    np.minimum.at(top, (ij[ok, 0], ij[ok, 1]), np.asarray(points)[ok, 2])
    top[np.isinf(top)] = np.nan
    return top


def _disk(radius_cells):
    r = int(np.ceil(radius_cells))
    y, x = np.mgrid[-r:r + 1, -r:r + 1]
    return x * x + y * y <= radius_cells * radius_cells


def seabed_from_top(top, radius, resolution):
    """Rolling-ball seabed under a top-z field (NED): grey opening of the height -z.

    NaN columns neither pull the erosion down nor appear in the result.
    """
    height = -np.asarray(top, dtype=float)
    footprint = _disk(radius / resolution)
    eroded = ndimage.minimum_filter(np.where(np.isnan(height), np.inf, height), footprint=footprint,
                                    mode='constant', cval=np.inf)
    eroded = np.where(np.isinf(eroded), -np.inf, eroded)
    opened = ndimage.maximum_filter(eroded, footprint=footprint, mode='constant', cval=-np.inf)
    seabed = -opened
    seabed[~np.isfinite(seabed) | np.isnan(height)] = np.nan
    return seabed


def structures(top, seabed, min_height, region=None):
    """Label connected structure cells; optionally only those inside `region` (bool mask)."""
    stand = np.nan_to_num(seabed - top, nan=0.0)       # NED: seabed z minus top z = height above seabed
    mask = stand > min_height
    if region is not None:
        mask &= region
    labels, count = ndimage.label(mask)
    return labels, count, stand


def true_volumes(top, seabed, labels, count, resolution):
    """Volume (m^3) of each labelled structure: integral of its height above the seabed."""
    stand = np.nan_to_num(seabed - top, nan=0.0)
    cell = resolution * resolution
    return np.array([float(np.clip(stand[labels == k], 0.0, None).sum() * cell) for k in range(1, count + 1)])


def height_volumes(map_top, map_seabed, labels, count, resolution):
    """M1b estimate: integral of the map's own height above the map's own seabed per footprint.

    Unobserved columns contribute nothing, so missing coverage shows as missing volume.
    """
    stand = np.nan_to_num(map_seabed - map_top, nan=0.0)
    cell = resolution * resolution
    return np.array([float(np.clip(stand[labels == k], 0.0, None).sum() * cell) for k in range(1, count + 1)])


def voxel_volumes(occupied, key_min, resolution, labels, count, seabed):
    """M1a (PLAN wording): volume of the occupied voxels above the seabed in each footprint."""
    nz = occupied.shape[2]
    z = (np.arange(nz) + key_min[2] + 0.5) * resolution
    above = z[None, None, :] < seabed[:, :, None]          # NED: above = smaller z
    occ = occupied & np.nan_to_num(above, nan=False).astype(bool)
    per_column = occ.sum(axis=2)
    cell = resolution ** 3
    return np.array([float(per_column[labels == k].sum() * cell) for k in range(1, count + 1)])


def volume_accuracy(estimates, truths):
    """1 - |V_est - V_true| / V_true per object (not clipped), and their mean."""
    acc = 1.0 - np.abs(np.asarray(estimates) - np.asarray(truths)) / np.asarray(truths)
    return acc, float(acc.mean()) if len(acc) else float('nan')


def volumetric_scores(est, ref, top, key_min_xy, resolution, taus):
    """Precision that also accepts occupied voxels inside solid matter (FLS_stereocam_fusion's definition).

    An occupied voxel is right when it lies within tau of the surface or below
    the surface of its column (NED: z larger than the top) — sensors cannot see
    there, but the matter is solid. Recall is the usual share of surface samples
    with an occupied voxel within tau. Reported beside the surface-distance
    F-score so that a map that fills the ground under the seabed is not scored
    as if those voxels floated in the water.
    """
    from scipy.spatial import cKDTree
    est, ref = np.asarray(est, dtype=float).reshape(-1, 3), np.asarray(ref, dtype=float).reshape(-1, 3)
    out = {}
    if len(est) == 0:
        return {f'f@{t:g}': {'precision': 0.0, 'recall': 0.0, 'fscore': 0.0} for t in taus}
    d_est = cKDTree(ref).query(est)[0]
    d_ref = cKDTree(est).query(ref)[0]
    ij = np.floor(est[:, :2] / resolution).astype(np.int64) - np.asarray(key_min_xy)
    ok = np.all((ij >= 0) & (ij < np.array(top.shape)), axis=1)
    column_top = np.full(len(est), np.nan)
    column_top[ok] = top[ij[ok, 0], ij[ok, 1]]
    solid = np.nan_to_num(est[:, 2] > column_top, nan=False).astype(bool)
    for t in taus:
        p = float(np.mean((d_est <= t) | solid))
        r = float(np.mean(d_ref <= t))
        out[f'f@{t:g}'] = {'precision': p, 'recall': r, 'fscore': 2 * p * r / (p + r) if p + r else 0.0}
    return out


def mask_scores(est, ref):
    """Precision, recall, F1, IoU and area accuracy of a 2D boolean mask against a reference."""
    tp = float(np.sum(est & ref))
    fp, fn = float(np.sum(est & ~ref)), float(np.sum(~est & ref))
    p = tp / (tp + fp) if tp + fp else 0.0
    r = tp / (tp + fn) if tp + fn else 0.0
    f1 = 2 * p * r / (p + r) if p + r else 0.0
    iou = tp / (tp + fp + fn) if tp + fp + fn else float('nan')
    area_acc = 1.0 - abs(est.sum() - ref.sum()) / ref.sum() if ref.sum() else float('nan')
    return {'precision': p, 'recall': r, 'f1': f1, 'iou': iou, 'area_accuracy': float(area_acc)}
