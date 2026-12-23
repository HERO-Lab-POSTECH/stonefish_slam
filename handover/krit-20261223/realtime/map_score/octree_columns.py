"""Published octree -> per-column height and shown flag, written in the layout the existing map scorer reads.

No truth, no pose, no alignment here: the columns stay in the frame the node published in (world_ned of the run).
The existing scorer (mapping/tools/map_d/score.py, unchanged) does the first-pose alignment and the comparison.

Column = one horizontal voxel footprint: (floor(x / res), floor(y / res)) — the octree's own lattice, 0.3 m.
Readings (definitions fixed 2026-12-22 22:34:44 KST in READING_FIXED_BEFORE_RESCORE.md, before any octree value under
the hit / coverage metric had been looked at):
    P       published bytes: leaves the message marks occupied. Height = centre of the shallowest (smallest NED z)
            occupied voxel of the column. Shown = the column has an occupied voxel. No depth cut.          MAIN
    T       the same voxel's upper face (centre - res / 2).                                               beside
    Q       needs the leaf log-odds: occupied = probability >= min_probability (0.7, slam.yaml), then as P. beside
    Q_clip  Q with voxels outside z index [-4, 44) (z in [-1.2, 13.2) m) dropped first — the 12-19 grid.    beside
    Q_points_clip  the 12-19 extraction itself: one point per leaf as get_occupied_cells returns it
            (a merged leaf collapses to one voxel), threshold 0.7, the 12-19 z cut.                        beside
What a reading assumes is in REGISTRATION_DRAFT.md §4; nothing here chooses between readings.

`p` in the output: with leaf log-odds, the occupancy probability of the voxel that was read (P(occupied), NOT
P(|height error| <= 0.3 m)); without them, 1.0 as a bare "shown" flag. `e` is 0: the octree predicts no height error.
"""
import json
import sys

import numpy as np

import bt

CLIP_Z = (-4, 44)        # the 12-19 scoring grid's z index range (key_min z = -4, 48 cells of 0.3 m)


def attach_log_odds(leaves, rows, resolution):
    """Per-leaf log-odds from get_occupied_cells(threshold=0.0) rows (x, y, z, log_odds), matched by the one point
    that call emits per leaf. Returns (log_odds per leaf, report). Raises when the two do not describe one tree."""
    rep = np.floor(bt.representative_points(leaves, resolution) / resolution + 1e-6).astype(np.int64)
    idx = np.floor(np.asarray(rows[:, :3], np.float64) / resolution).astype(np.int64)

    def pack(a):
        a = a + bt.HALF
        return (a[:, 0] << 32) | (a[:, 1] << 16) | a[:, 2]

    kl, kr = pack(rep), pack(idx)
    report = dict(leaves=int(len(kl)), rows=int(len(kr)), unique_leaf_keys=int(len(np.unique(kl))),
                  unique_row_keys=int(len(np.unique(kr))))
    order = np.argsort(kr, kind='stable')
    pos = np.searchsorted(kr[order], kl)
    pos[pos >= len(kr)] = 0
    hit = kr[order][pos] == kl
    report['leaves_without_row'] = int((~hit).sum())
    report['rows_without_leaf'] = int(len(kr) - len(np.unique(kl[hit])))
    if report['leaves_without_row'] or report['rows_without_leaf'] or report['unique_row_keys'] != report['rows']:
        raise ValueError(f'leaf rows and published bytes are not one tree: {report}')
    log_odds = np.asarray(rows[:, 3], np.float64)[order][pos]
    report['sign_disagrees_with_bytes'] = int(((log_odds >= 0) != leaves.occupied).sum())
    return log_odds, report


def _column_entries(leaves, mask, z_range=None):
    """(x, y, top z index, leaf number) for every column an occupied leaf covers; z_range clips the leaf first."""
    xs, ys, zs, ids = [], [], [], []
    for k in np.unique(leaves.log2size[mask]):
        m = np.flatnonzero(mask & (leaves.log2size == k))
        s = 1 << int(k)
        top = leaves.iz[m]
        if z_range is not None:
            keep = (top + s > z_range[0]) & (top < z_range[1])
            m, top = m[keep], np.maximum(top[keep], z_range[0])
        ox, oy = np.meshgrid(np.arange(s), np.arange(s), indexing='ij')
        xs.append((leaves.ix[m][:, None] + ox.reshape(-1)).reshape(-1))
        ys.append((leaves.iy[m][:, None] + oy.reshape(-1)).reshape(-1))
        zs.append(np.repeat(top, s * s))
        ids.append(np.repeat(m, s * s))
    if not xs:
        return (np.empty(0, np.int64),) * 4
    return tuple(np.concatenate(a) for a in (xs, ys, zs, ids))


def read_columns(leaves, resolution, occupied=None, prob=None, z_range=None, points_only=False):
    """Top-most occupied voxel per column.

    occupied: per-leaf bool (default: the published flag). prob: per-leaf probability or None.
    points_only: use only the one representative voxel of each leaf (the 12-19 point-cloud extraction).
    Returns dict(key_min (2,), shape (2,), top (nx, ny) z index or -1 where none, shown, p, voxels_below).
    """
    occupied = leaves.occupied if occupied is None else np.asarray(occupied, bool)
    if points_only:
        off = leaves.size // 2
        one = bt.Leaves(leaves.ix + off, leaves.iy + off, leaves.iz + off, np.zeros(len(leaves), np.int64), occupied)
        x, y, z, ids = _column_entries(one, occupied, z_range)
    else:
        x, y, z, ids = _column_entries(leaves, occupied, z_range)
    if len(x) == 0:
        return dict(key_min=np.zeros(2, np.int64), shape=np.array([1, 1]), top=np.zeros((1, 1), np.int64),
                    shown=np.zeros((1, 1), bool), p=np.full((1, 1), np.nan), voxels=np.zeros((1, 1), np.int64))
    key_min = np.array([x.min(), y.min()])
    shape = np.array([x.max() - key_min[0] + 1, y.max() - key_min[1] + 1])
    col = (x - key_min[0]) * shape[1] + (y - key_min[1])
    order = np.lexsort((z, col))                       # per column, shallowest first
    col_s = col[order]
    first = np.r_[True, col_s[1:] != col_s[:-1]]
    n = int(shape[0] * shape[1])
    top = np.zeros(n, np.int64)
    shown = np.zeros(n, bool)
    p = np.full(n, np.nan)
    shown[col_s[first]] = True
    top[col_s[first]] = z[order][first]
    p[col_s[first]] = 1.0 if prob is None else np.asarray(prob)[ids[order][first]]
    voxels = np.bincount(col, weights=(1 if points_only else leaves.size[ids]) * np.ones(len(col)), minlength=n)
    return dict(key_min=key_min, shape=shape, top=top.reshape(shape), shown=shown.reshape(shape),
                p=p.reshape(shape), voxels=voxels.reshape(shape).astype(np.int64))


def above_state(leaves, cols):
    """For each shown column: is the voxel just above the one read marked free in the published bytes (water was
    observed there) or unknown (never observed)? Report only — it does not change what is shown or scored."""
    out = np.zeros(cols['shown'].shape, np.int8)               # 0 not shown, 1 free above, 2 unknown above
    sx, sy = np.nonzero(cols['shown'])
    want_z = cols['top'][sx, sy] - 1
    x, y = sx + cols['key_min'][0], sy + cols['key_min'][1]
    free = np.zeros(len(sx), bool)
    f = ~leaves.occupied
    for k in np.unique(leaves.log2size[f]):
        m = np.flatnonzero(f & (leaves.log2size == k))
        sh = int(k)
        def pack(a, b, c):
            return ((a >> sh) + bt.HALF << 32) | ((b >> sh) + bt.HALF << 16) | ((c >> sh) + bt.HALF)
        keys = np.sort(pack(leaves.ix[m], leaves.iy[m], leaves.iz[m]))
        q = pack(x, y, want_z)
        pos = np.searchsorted(keys, q)
        pos[pos >= len(keys)] = 0
        free |= keys[pos] == q if len(keys) else False
    out[sx, sy] = np.where(free, 1, 2)
    return out


def save_for_scorer(path, cols, resolution, face=False, extra=None):
    """npz with the keys score.py reads: med, p, e (flat, column order x * ny + y), key_min, shape, resolution."""
    med = np.where(cols['shown'], (cols['top'] + (0.0 if face else 0.5)) * resolution, np.nan)
    np.savez(path, med=med.reshape(-1), p=np.where(cols['shown'], cols['p'], np.nan).reshape(-1),
             e=np.zeros(med.size), key_min=cols['key_min'], shape=cols['shape'], resolution=resolution,
             voxels=cols['voxels'].reshape(-1), **(extra or {}))


def extract(bin_path, out_prefix, resolution=0.3, leaves_path=None, min_probability=0.7):
    data = open(bin_path, 'rb').read()
    leaves = bt.read(data)
    report = dict(source=bin_path, bytes=len(data), resolution=resolution, leaves=len(leaves),
                  occupied_leaves=int(leaves.occupied.sum()), free_leaves=int((~leaves.occupied).sum()),
                  leaves_by_log2size_occupied_free=leaves.counts(), readings={})

    def emit(name, cols, face=False):
        extra = dict(above=above_state(leaves, cols).reshape(-1)) if name == 'P' else None
        save_for_scorer(f'{out_prefix}_{name}.npz', cols, resolution, face, extra)
        report['readings'][name] = dict(columns_shown=int(cols['shown'].sum()), file=f'{out_prefix}_{name}.npz')

    prob = None
    if leaves_path:
        rows = np.load(leaves_path)
        log_odds, report['leaf_rows'] = attach_log_odds(leaves, rows, resolution)
        prob = 1.0 / (1.0 + np.exp(-log_odds))
        report['leaf_rows']['probability_0.5_to_0.7_occupied_leaves'] = int(
            ((prob >= 0.5) & (prob < min_probability)).sum())
    p_cols = read_columns(leaves, resolution, prob=prob)
    emit('P', p_cols)
    emit('T', p_cols, face=True)
    if prob is not None:
        occ = prob >= min_probability
        emit('Q', read_columns(leaves, resolution, occ, prob))
        emit('Q_clip', read_columns(leaves, resolution, occ, prob, z_range=CLIP_Z))
        emit('Q_points_clip', read_columns(leaves, resolution, occ, prob, z_range=CLIP_Z, points_only=True))
    with open(f'{out_prefix}_extract.json', 'x') as fh:
        json.dump(report, fh, indent=1)
    return report


if __name__ == '__main__':
    a = sys.argv[1:]
    if len(a) not in (2, 3):
        raise SystemExit('usage: octree_columns.py FINAL_BIN OUT_PREFIX [FINAL_LEAVES_NPY]')
    print(json.dumps(extract(a[0], a[1], leaves_path=a[2] if len(a) == 3 else None), indent=1))
