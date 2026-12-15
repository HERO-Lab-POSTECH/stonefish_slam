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
    seabed     grey opening of the height field with a ball: what a ball of
               that radius rolling under the surface can reach (rolling-ball
               ground filter). The ball follows slopes and undulations of the
               seabed whose curvature radius exceeds its own; a flat disk of the
               same radius cannot, and on the evaluation world it sat below the
               seabed (`seabed_from_top`). Unlike a flat disk, the ball also
               rises under every structure, by radius - sqrt(radius^2 - w^2) at
               distance w from the nearest seabed column: small for the
               evaluation world's objects (cm), large for a wide structure (up
               to 3.4 m under the 8 m wide archived infrastructure mesh at
               7.5 m), so the radius bounds the structures it measures whole.
    structure  connected cells standing more than `min_height` above it. The
               default min_height is two voxels: a structure lower than that
               has no measurable volume at the map's resolution.
    volume     integral of (top - seabed) over the structure's footprint inside
               the evaluation region; the mesh is a surface, not a closed solid,
               so this is the volume it defines.

Caveats of the volume estimate M1b (`height_volumes`)
    2.5D       every column is filled from the map's top down to the map's
               seabed, while the truth of a known object is its 3D solid. Shapes
               with water under them (a lying pipe, a sphere, a lying drum) are
               overstated even by a perfect map. On the evaluation world
               (2026-12-08, nine objects) a perfect voxel map scores 0.82 at
               0.3 m cells with this seabed (0.85 at 0.15 m, 0.83 at 0.1 m) and
               0.87-0.89 with the exact seabed; the sphere stays at 0.68-0.82.
    matching   a known object is matched to the map by its true footprint (the
               cells whose centre lies under the object, `footprint_labels`):
               its known position and shape choose the columns, the map is not
               segmented. Ground-truth heights are never read by the estimate.
"""
import warnings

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


def box_mesh(dimensions):
    """Closed box centred at the origin, outward faces (Stonefish <dimensions xyz>)."""
    h = np.asarray(dimensions, dtype=float) / 2.0
    v = np.array([[x, y, z] for x in (-h[0], h[0]) for y in (-h[1], h[1]) for z in (-h[2], h[2])])
    quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    return v, np.array([t for a, b, c, d in quads for t in ((a, b, c), (a, c, d))], dtype=np.int64)


def cylinder_mesh(radius, height, segments=64):
    """Closed cylinder about the local z axis, centred at the origin (Stonefish <dimensions radius height>)."""
    a = np.linspace(0.0, 2 * np.pi, segments, endpoint=False)
    ring = np.stack([radius * np.cos(a), radius * np.sin(a)], axis=1)
    v = np.vstack([np.c_[ring, np.full(segments, -height / 2)], np.c_[ring, np.full(segments, height / 2)],
                   [[0.0, 0.0, -height / 2], [0.0, 0.0, height / 2]]])
    i, j = np.arange(segments), (np.arange(segments) + 1) % segments
    lo, hi = 2 * segments, 2 * segments + 1
    faces = np.vstack([np.c_[i, j, j + segments], np.c_[i, j + segments, i + segments],
                       np.c_[np.full(segments, lo), j, i], np.c_[np.full(segments, hi), i + segments, j + segments]])
    return v, faces.astype(np.int64)


def sphere_mesh(radius, rings=32, segments=64):
    """Closed UV sphere centred at the origin."""
    theta = np.linspace(0.0, np.pi, rings + 1)[1:-1]
    phi = np.linspace(0.0, 2 * np.pi, segments, endpoint=False)
    t, p = np.meshgrid(theta, phi, indexing='ij')
    body = radius * np.stack([np.sin(t) * np.cos(p), np.sin(t) * np.sin(p), np.cos(t)], axis=-1).reshape(-1, 3)
    v = np.vstack([[[0.0, 0.0, radius]], body, [[0.0, 0.0, -radius]]])
    idx = lambda r, s: 1 + r * segments + s % segments
    faces = [(0, idx(0, s), idx(0, s + 1)) for s in range(segments)]
    for r in range(rings - 2):
        for s in range(segments):
            faces += [(idx(r, s), idx(r + 1, s), idx(r + 1, s + 1)), (idx(r, s), idx(r + 1, s + 1), idx(r, s + 1))]
    last = len(v) - 1
    faces += [(last, idx(rings - 2, s + 1), idx(rings - 2, s)) for s in range(segments)]
    return v, np.array(faces, dtype=np.int64)


def closed_volume(vertices, faces):
    """(volume, closed): volume enclosed by a triangle mesh (divergence theorem) and whether every
    edge is shared by exactly two triangles — without that the number is not a volume."""
    tri = np.asarray(vertices, dtype=float)[np.asarray(faces)]
    volume = abs(float(np.einsum('ij,ij->i', tri[:, 0], np.cross(tri[:, 1], tri[:, 2])).sum()) / 6.0)
    # weld vertices that OBJ files duplicate along texture seams before counting shared edges
    _, weld = np.unique(np.round(np.asarray(vertices, dtype=float), 6), axis=0, return_inverse=True)
    f = weld.reshape(-1)[np.asarray(faces)]
    edges = np.sort(np.concatenate([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]]), axis=1)
    _, counts = np.unique(edges, axis=0, return_counts=True)
    return volume, bool(np.all(counts == 2))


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


def _ball(radius, resolution):
    """Footprint and heights of a ball of `radius` (m) sampled on cells of `resolution` (m):
    the cap sqrt(radius^2 - d^2) - radius, 0 at the centre and -radius at the rim."""
    r = int(np.ceil(radius / resolution))
    y, x = np.mgrid[-r:r + 1, -r:r + 1] * resolution
    d2 = x * x + y * y
    footprint = d2 <= radius * radius
    return footprint, np.where(footprint, np.sqrt(np.clip(radius * radius - d2, 0.0, None)) - radius, 0.0)


def seabed_from_top(top, radius, resolution):
    """Rolling-ball seabed under a top-z field (NED): grey opening of the height -z with a ball.

    Erosion then dilation with a spherical structuring element of `radius`: the
    highest surface a ball of that radius rolling underneath can reach. Under
    an object the ball rises at most radius - sqrt(radius^2 - w^2), w the distance
    to the nearest seabed column (5 cm for w = 0.85 m at 7.5 m). A flat disk (the code before 2026-12-08)
    cannot follow the seabed between objects: on the evaluation world it sat
    about a voxel under the seabed and scored a perfect map 0.64.

    NaN columns neither pull the erosion down nor appear in the result.
    """
    height = -np.asarray(top, dtype=float)
    footprint, cap = _ball(radius, resolution)
    eroded = ndimage.grey_erosion(np.where(np.isnan(height), np.inf, height), footprint=footprint,
                                  structure=cap, mode='constant', cval=np.inf)
    eroded = np.where(np.isinf(eroded), -np.inf, eroded)
    opened = ndimage.grey_dilation(eroded, footprint=footprint, structure=cap, mode='constant', cval=-np.inf)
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


def footprint_labels(objects, key_min_xy, shape_xy, resolution, density=None):
    """Column labels 1..K of listed known objects: the cells whose centre lies under the object.

    A cell belongs to an object when the vertical line through its centre meets
    the object's mesh (centre inside one of its projected triangles). Counting
    every cell the mesh merely touches would add a ring of partial cells — at
    0.3 m cells and ~1 m objects that alone doubles the footprint volume of a
    perfect map; the centre rule makes partial cells cancel on average.
    Where two footprints overlap, the later object keeps the cell. `density`
    is unused (kept for call compatibility).
    """
    labels = np.zeros(tuple(shape_xy), dtype=np.int64)
    key_min_xy = np.asarray(key_min_xy)
    for k, triangles in enumerate(objects, 1):
        tri = np.asarray(triangles, dtype=float)[:, :, :2]
        lo = np.maximum(np.floor(tri.reshape(-1, 2).min(axis=0) / resolution).astype(np.int64) - key_min_xy, 0)
        hi = np.minimum(np.floor(tri.reshape(-1, 2).max(axis=0) / resolution).astype(np.int64) - key_min_xy + 1,
                        np.array(shape_xy))
        if np.any(hi <= lo):
            continue
        ii, jj = np.meshgrid(np.arange(lo[0], hi[0]), np.arange(lo[1], hi[1]), indexing='ij')
        c = (np.stack([ii, jj], axis=-1).reshape(-1, 2) + key_min_xy + 0.5) * resolution
        a, b, d = tri[:, 0], tri[:, 1], tri[:, 2]
        inside = np.zeros(len(c), bool)
        for s in range(0, len(tri), 2048):                   # barycentric test, triangles in blocks
            ab, ad = b[s:s + 2048] - a[s:s + 2048], d[s:s + 2048] - a[s:s + 2048]
            det = ab[:, 0] * ad[:, 1] - ab[:, 1] * ad[:, 0]
            ok = np.abs(det) > 1e-12                          # vertical faces project to a line
            ap = c[:, None, :] - a[None, s:s + 2048]
            u = (ap[..., 0] * ad[:, 1] - ap[..., 1] * ad[:, 0]) / np.where(ok, det, 1.0)
            v = (ab[:, 0] * ap[..., 1] - ab[:, 1] * ap[..., 0]) / np.where(ok, det, 1.0)
            inside |= np.any(ok & (u >= 0) & (v >= 0) & (u + v <= 1), axis=1)
        labels[ii.reshape(-1)[inside], jj.reshape(-1)[inside]] = k
    return labels


def true_volumes(top, seabed, labels, count, resolution):
    """Volume (m^3) of each labelled structure: integral of its height above the seabed."""
    stand = np.nan_to_num(seabed - top, nan=0.0)
    cell = resolution * resolution
    return np.array([float(np.clip(stand[labels == k], 0.0, None).sum() * cell) for k in range(1, count + 1)])


def height_volumes(map_top, map_seabed, labels, count, resolution):
    """M1b estimate: integral of the map's own height above the map's own seabed per footprint.

    Unobserved columns contribute nothing, so missing coverage shows as missing volume.
    A 2.5D estimate of a 3D truth, read through the true footprint: see the module caveats.
    """
    stand = np.nan_to_num(map_seabed - map_top, nan=0.0)
    cell = resolution * resolution
    return np.array([float(np.clip(stand[labels == k], 0.0, None).sum() * cell) for k in range(1, count + 1)])


def height_volume_terms(map_top, map_seabed, gt_top, gt_seabed, labels, count, resolution):
    """Why M1b misses, per object, as an exact sum (volumes in m^3):

        estimate - truth_hf = seabed_error + height_error - coverage_loss

    truth_hf       the height-field volume of the footprint (gt seabed to gt top)
    coverage_loss  the part of truth_hf in columns the map never occupied
    height_error   in observed columns: map top instead of gt top, both over the gt seabed
                   (depth noise, the sonar elevation ambiguity, pose error)
    seabed_error   in observed columns: the map's own seabed instead of the gt seabed
    Every height is clipped at 0 as in `height_volumes`, so the terms telescope exactly.
    """
    cell = resolution * resolution
    seen = np.isfinite(map_top) & np.isfinite(map_seabed)
    stand = lambda bed, top: np.clip(np.nan_to_num(bed - top, nan=0.0), 0.0, None)
    est, on_gt_bed, truth = stand(map_seabed, map_top), stand(gt_seabed, map_top), stand(gt_seabed, gt_top)
    terms = {k: [] for k in ('estimate', 'truth_hf', 'coverage_loss', 'height_error', 'seabed_error',
                             'observed_fraction')}
    for k in range(1, count + 1):
        f = labels == k
        o, u = f & seen, f & ~seen
        terms['estimate'].append(float(est[o].sum() * cell))
        terms['truth_hf'].append(float(truth[f].sum() * cell))
        terms['coverage_loss'].append(float(truth[u].sum() * cell))
        terms['height_error'].append(float((on_gt_bed[o] - truth[o]).sum() * cell))
        terms['seabed_error'].append(float((est[o] - on_gt_bed[o]).sum() * cell))
        terms['observed_fraction'].append(float(o.sum() / max(1, f.sum())))
    return terms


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


# --- 2D obstacle mask against the true seabed (tracks/map-m1.md 15.27) -------------------------------------------
# The mask `2D_structure` above folds a map against its own rolling-ball seabed and scores it on centre-rule
# footprints. On the evaluation world a perfect map overflows that mask 2.67x (15.24): the ball cannot follow the
# seabed relief, and the centre rule leaves out the cells an object only partly covers. The navigation map (15.12)
# asks instead: does the map show something above the real seabed, on every cell an object touches?

def object_column_top(objects, key_min_xy, shape_xy, resolution, density):
    """Smallest z (NED, the top) per column of the known objects' surface samples; NaN where no object reaches.

    A finite entry is a cell the object touches, partial overlap included: an obstacle cell of a navigation map."""
    if not objects:
        return np.full(tuple(shape_xy), np.nan)
    return column_top(sample_surface(np.concatenate(objects), density), key_min_xy, shape_xy, resolution)


def height_noise(top, region):
    """Robust height noise of a map top: 1.4826 x MAD of h - median3x3(h) over observed columns in `region`.

    h = -top (up-positive); the 3 x 3 median is taken over the observed neighbours only."""
    h = -np.asarray(top, dtype=float)
    pad = np.pad(h, 1, constant_values=np.nan)
    windows = np.stack([pad[i:i + h.shape[0], j:j + h.shape[1]] for i in range(3) for j in range(3)])
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)          # all-NaN windows of unobserved areas
        med = np.nanmedian(windows, axis=0)
    r = (h - med)[np.isfinite(h) & np.isfinite(med) & np.asarray(region, dtype=bool)]
    if r.size == 0:
        return 0.0
    return float(1.4826 * np.median(np.abs(r - np.median(r))))


def structure_mask_seabed(map_top, gt_seabed, resolution, region):
    """2D obstacle mask scored against the true seabed (evaluation only, ground truth never on the map's path).

    A column is an obstacle when the map top stands more than dh0 above the true seabed, with
    dh0 = max(resolution, 3 sigma_n): one voxel is the smallest height a voxel map resolves, and 3 sigma_n bounds the
    map's own height noise (height_noise) as TAIL_SIGMAS = 3 bounds the camera range error (core/camera_ism.py).

    Returns:
        (mask, dh0, sigma_n)
    """
    sigma_n = height_noise(map_top, region)
    dh0 = max(float(resolution), 3.0 * sigma_n)
    with np.errstate(invalid='ignore'):
        stand = np.asarray(gt_seabed, dtype=float) - np.asarray(map_top, dtype=float)      # NED: up-positive height
        mask = np.nan_to_num(stand > dh0, nan=False).astype(bool) & np.asarray(region, dtype=bool)
    return mask, dh0, sigma_n


def seabed_structure_scores(map_top, gt_seabed, object_top, resolution, region):
    """`2D_structure_seabed`: mask_scores of structure_mask_seabed against the touched cells in `region`, with dh0,
    sigma_n and the touched cells whose object stands no more than dh0 above the seabed (no map can reach them)."""
    mask, dh0, sigma_n = structure_mask_seabed(map_top, gt_seabed, resolution, region)
    touched = np.isfinite(object_top) & np.asarray(region, dtype=bool)
    with np.errstate(invalid='ignore'):
        low = touched & ~np.nan_to_num(np.asarray(gt_seabed) - np.asarray(object_top) > dh0, nan=False).astype(bool)
    return {**mask_scores(mask, touched), 'dh0': dh0, 'sigma_n': sigma_n, 'touched_cells': int(touched.sum()),
            'cells_below_dh0': int(low.sum())}


# --- M1b' and false obstacles against the true scene (tracks/map-m1.md 15.33) --------------------------------------
# M1b fills each footprint column from the map top down to the map's own rolling-ball seabed and compares the sum with
# the listed solid volume. On the evaluation world that is not monotone in map error (15.30): a perfect voxel map
# scores 0.809, a perfect continuous one 0.849, and maps whose tops sit low score up to 0.94 because the shortfall
# offsets the 2.5D overfill of shapes with water under them. M1b' keeps the seabed and the top apart: the seabed is
# the true one (evaluation only, as in 2D_structure_seabed), the top is the map's zero crossing between voxel
# centres, and the error is the column-wise difference, so no error can cancel another. Neither M1 nor the 2D masks
# see a surface floating far above the scene (15.32: one false stereo match deciding a voxel at the vehicle's own
# depth); `false_obstacle_scores` counts them.

def zero_crossing_top(grid):
    """NED z of each column's top surface read at the zero crossing of the signed distance, NaN where none.

    The top voxel v is the highest occupied one (`top_surface`), and the voxel u directly above it is observed
    outside (`SignedDistanceGrid.occupied`), so the weighted means F_v < 0 <= F_u bracket the surface; it is placed by
    linear interpolation between their centres (KinectFusion, Newcombe et al. ISMAR 2011, eq. 15; marching cubes,
    Lorensen & Cline 1987). It moves the top by less than one voxel above the centre of v.

    Args:
        grid: a SignedDistanceGrid (weight, weighted, occupied(), key_min, resolution).
    """
    occ = grid.occupied()
    has = occ.any(axis=2)
    k = np.argmax(occ, axis=2)
    i, j = np.nonzero(has)
    kv = k[i, j]
    F = lambda kk: grid.weighted[i, j, kk] / grid.weight[i, j, kk]
    fv, fu = F(kv), F(kv - 1)
    top = np.full(has.shape, np.nan)
    top[i, j] = (kv + grid.key_min[2] + 0.5) * grid.resolution - grid.resolution * (-fv / (fu - fv))
    return top


def column_centre_top(triangles, columns, key_min_xy, resolution):
    """NED z of the highest crossing of the vertical line through each column centre with the mesh; NaN if none.

    Args:
        triangles: (T, 3, 3) world triangles.
        columns: boolean (nx, ny) mask of the columns to evaluate.
    """
    ii, jj = np.nonzero(columns)
    c = (np.stack([ii, jj], axis=1) + np.asarray(key_min_xy) + 0.5) * resolution
    best = np.full(len(c), np.inf)
    tri = np.asarray(triangles, dtype=float)
    for s in range(0, len(tri), 2048):                   # barycentric test, triangles in blocks (footprint_labels)
        a, b, d = tri[s:s + 2048, 0], tri[s:s + 2048, 1], tri[s:s + 2048, 2]
        ab, ad = (b - a)[:, :2], (d - a)[:, :2]
        det = ab[:, 0] * ad[:, 1] - ab[:, 1] * ad[:, 0]
        ok = np.abs(det) > 1e-12                          # vertical faces project to a line
        ap = c[:, None, :] - a[None, :, :2]
        u = (ap[..., 0] * ad[:, 1] - ap[..., 1] * ad[:, 0]) / np.where(ok, det, 1.0)
        v = (ab[:, 0] * ap[..., 1] - ab[:, 1] * ap[..., 0]) / np.where(ok, det, 1.0)
        hit = ok & (u >= 0) & (v >= 0) & (u + v <= 1)
        z = a[None, :, 2] + u * (b - a)[None, :, 2] + v * (d - a)[None, :, 2]
        best = np.minimum(best, np.where(hit, z, np.inf).min(axis=1))
    out = np.full(np.shape(columns), np.nan)
    out[ii, jj] = np.where(np.isinf(best), np.nan, best)
    return out


def height_field_scores(map_top, true_top, gt_seabed, labels, count, resolution, listed=None):
    """M1b' per known object: 1 - (column-wise difference of the map's and the true height fields) / (true volume).

    Both stand on the true seabed over the object's centre-rule footprint: column height h = max(seabed - top, 0)
    (NED); an unobserved column (NaN top) has none. With true_top the scene's top at each column centre (what a grid
    that knows the sign at voxel centres can resolve, `column_centre_top`), per object
        V   = sum over the footprint of h_true * cell
        D   = sum over the footprint of |h_map - h_true| * cell
        M1b' = 1 - D / V            (1 for a map whose tops are the true ones; every column error lowers it)
    `hollow` = (V - listed) / listed is the 2.5D fill's own share against the listed solid (water under a sphere or a
    lying pipe, partial footprint cells): a property of the shape and the grid, not of the map, so it is reported and
    not scored. `bias` = sum (h_map - h_true) * cell / V is the signed part (+ = too high).
    An object with no true height-field volume (V = 0: no footprint column, or none above the seabed) has nothing to
    score: its entries are NaN and the mean is over the others; so is `hollow` where the listed volume is 0.

    Returns:
        dict: 'M1b_prime' (mean over the scored objects), 'objects', 'bias', 'hollow' (None without `listed`),
        'observed_fraction'.
    """
    cell = resolution * resolution
    stand = lambda top: np.clip(np.nan_to_num(np.asarray(gt_seabed) - np.asarray(top), nan=0.0), 0.0, None)
    hm, ht = stand(map_top), stand(true_top)
    acc, bias, hollow, seen = [], [], [], []
    for k in range(1, count + 1):
        f = labels == k
        V = float(ht[f].sum() * cell)
        acc.append(1.0 - float(np.abs(hm[f] - ht[f]).sum() * cell) / V if V > 0 else float('nan'))
        bias.append(float((hm[f] - ht[f]).sum() * cell) / V if V > 0 else float('nan'))
        seen.append(float(np.isfinite(np.asarray(map_top)[f]).sum() / max(1, f.sum())))
        if listed is not None:
            L = float(listed[k - 1])
            hollow.append((V - L) / L if L > 0 else float('nan'))
    scored = [a for a in acc if np.isfinite(a)]
    return {'M1b_prime': float(np.mean(scored)) if scored else float('nan'), 'objects': acc, 'bias': bias,
            'hollow': hollow if listed is not None else None, 'observed_fraction': seen}


def false_obstacle_scores(map_top, gt_top, resolution, region):
    """Columns whose map top stands more than dh0 above the true top (terrain and objects), in `region` and grid-wide.

    dh0 = max(resolution, 3 sigma_n) as in structure_mask_seabed. Shares are of the observed columns that have a true
    top; observed columns without one are counted apart. Evaluation only: the truth never reaches the map's path.
    """
    sigma_n = height_noise(map_top, region)
    dh0 = max(float(resolution), 3.0 * sigma_n)
    top, truth = np.asarray(map_top, dtype=float), np.asarray(gt_top, dtype=float)
    seen = np.isfinite(top) & np.isfinite(truth)
    rise = np.where(seen, truth - top, np.nan)                       # NED: map top above the true one
    with np.errstate(invalid='ignore'):
        false = seen & (rise > dh0)
    out = {'dh0': dh0, 'sigma_n': sigma_n}
    for name, area in (('region', np.asarray(region, dtype=bool)), ('grid', np.ones(top.shape, bool))):
        n, m = int((false & area).sum()), int((seen & area).sum())
        r = rise[false & area]
        out[name] = {'count': n, 'share': n / m if m else float('nan'), 'observed_with_truth': m,
                     'observed_without_truth': int((np.isfinite(top) & ~np.isfinite(truth) & area).sum()),
                     'rise_median': float(np.median(r)) if n else None, 'rise_max': float(r.max()) if n else None}
    return out
