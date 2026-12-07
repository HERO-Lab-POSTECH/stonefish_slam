"""Are keyframe sonar points fixed in the body frame? (lead's v2.7 finding, checked on the sim bag)

usage: python fan_fixed.py <db3> <dataset_dir> <points_dump.npz> <out.json>

A world feature moves through the sonar image as the vehicle moves; a return that
stays in the same (range, bearing) cell keyframe after keyframe is tied to the
sensor (or to a flat floor at constant altitude). Cells: 0.5 m range x 2 deg bearing
(diagnostic binning). A cell is "body-fixed" when it holds a peak in at least
F of the keyframes, F in {0.3, 0.5, 0.7}. Reported: share of points in such cells;
on the test range inside the camera's field, the GT structure share and the mean
camera P(structure) of body-fixed vs other points (GT as in eval_points.py).
"""
import json
import sys

import numpy as np

from scene_gt import Db3, GtTrack, Raycaster, load_scene_mesh, rpy_to_rot

db_path, data, dump, out = sys.argv[1:5]
RMIN, RMAX, NB, NBEAM, HFOV = 0.5, 40.0, 500, 512, 130.0
d = np.load(dump)
offs = np.r_[0, np.cumsum(d['n'])]
pk = d['peaks']
r = RMAX - pk[:, 0] / (NB - 1) * (RMAX - RMIN)
b = -HFOV / 2 + pk[:, 1] / (NBEAM - 1) * HFOV
cell = (np.int64(r / 0.5) * 1000 + np.int64((b + 90) / 2.0))
kf = np.repeat(np.arange(len(d['t'])), d['n'])
nkf = len(d['t'])
pairs = np.unique(np.c_[cell, kf], axis=0)
cells, per_cell_kf = np.unique(pairs[:, 0], return_counts=True)
freq = dict(zip(cells.tolist(), (per_cell_kf / nkf).tolist()))
f_pt = np.array([freq[c] for c in cell.tolist()])
res = {'keyframes': int(nkf), 'points': int(len(cell)), 'mean_points_per_kf': float(len(cell) / nkf)}
for F in (0.3, 0.5, 0.7):
    res[f'body_fixed_share_F{F}'] = float(np.mean(f_pt >= F))

# GT for the test range, camera field (same construction as eval_points.py)
stats = json.load(open(f'{data}/stats.json'))
lo, hi = stats['test']['t']
obj = '/home/ksm/workspace/10-19_Projects/11_Research/02_krit/01_code/workspace/src/stonefish_sim/stonefish_description/data/models/infrastructure/meshes/model.obj'
tri2obj = np.load(f'{data}/scene_objects.npz')['tri2obj']
db = Db3(db_path)
gt = GtTrack(db)
V, F_ = load_scene_mesh(obj, 1.5, (0.0, 0.0, 10.0))
rc = Raycaster(V, F_)
R_bs = rpy_to_rot(1.0472, 0.0, 1.571)
v = np.radians(np.linspace(-10, 10, 81))
TOL = 2 * (RMAX - RMIN) / NB
rows = []
for k, t in enumerate(d['t']):
    if not lo <= t < hi:
        continue
    sl = slice(offs[k], offs[k + 1])
    rr, bb_deg, pr, ff = r[sl], b[sl], d['probs'][sl], f_pt[sl]
    cam = np.abs(bb_deg) <= 37.5
    if not cam.any():
        continue
    rr, bb, pr, ff = rr[cam], np.radians(bb_deg[cam]), pr[cam], ff[cam]
    Rw, p = gt.pose(t)
    B, Vv = np.meshgrid(bb, v, indexing='ij')
    dl = np.stack([np.sin(B) * np.cos(Vv), np.sin(Vv), np.cos(B) * np.cos(Vv)], -1).reshape(-1, 3)
    th, tri = rc.cast(np.broadcast_to(p, dl.shape).copy(), dl @ (Rw @ R_bs).T)
    th, tri = th.reshape(B.shape), tri.reshape(B.shape)
    cand = (tri >= 0) & (np.abs(th - rr[:, None]) <= TOL)
    isobj = cand & (tri2obj[np.maximum(tri, 0)] >= 0)
    nc = cand.sum(1)
    keep = nc > 0
    y = (isobj.sum(1) * 2 > nc).astype(float)
    rows.append(np.c_[ff[keep], y[keep], pr[keep, 1]])
A = np.concatenate(rows)
for F in (0.3, 0.5, 0.7):
    fixed = A[:, 0] >= F
    res[f'test_camfov_F{F}'] = {
        'points': int(len(A)), 'fixed_share': float(fixed.mean()),
        'gt_structure_share_fixed': float(A[fixed, 1].mean()) if fixed.any() else None,
        'gt_structure_share_other': float(A[~fixed, 1].mean()) if (~fixed).any() else None,
        'mean_p_structure_fixed': float(A[fixed, 2].mean()) if fixed.any() else None,
        'mean_p_structure_other': float(A[~fixed, 2].mean()) if (~fixed).any() else None}
json.dump(res, open(out, 'w'), indent=1)
print(json.dumps(res, indent=1))
