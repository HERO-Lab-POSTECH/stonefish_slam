"""T6: sonar point classes from the camera vs the scene (offline, PRIVILEGED for scoring only).

usage: python eval_points.py <db3> <dataset_dir> <points_dump.npz> <out.json> <prior_bg> <prior_obj>

The dump is what slam_node computed at run time (camera_class.dump_path): the
keyframe's CFAR peaks and their class probabilities. Here each peak gets a
ground-truth class: its arc (range r, bearing b, elevation over the 20 deg
aperture, 81 samples) is ray-cast from the GT sonar pose; elevations whose hit
lies within two range bins of r are the possible reflectors, and the point is
"structure" when most of them are object triangles. Peaks with no such
elevation are left out (the return is not explained by the mesh at that pose).
Scored on the test time range, points inside the camera's horizontal field only.
"""
import json
import sys

import numpy as np

from scene_gt import Db3, GtTrack, Raycaster, load_scene_mesh, rpy_to_rot

db_path, data, dump, out = sys.argv[1:5]
prior = np.array([float(sys.argv[5]), float(sys.argv[6])])
obj = '/home/ksm/workspace/10-19_Projects/11_Research/02_krit/01_code/workspace/src/stonefish_sim/stonefish_description/data/models/infrastructure/meshes/model.obj'
RMIN, RMAX, NB, NBEAM, HFOV = 0.5, 40.0, 500, 512, 130.0
TOL = 2 * (RMAX - RMIN) / NB
stats = json.load(open(f'{data}/stats.json'))
tri2obj = np.load(f'{data}/scene_objects.npz')['tri2obj']
db = Db3(db_path)
gt = GtTrack(db)
V, F = load_scene_mesh(obj, 1.5, (0.0, 0.0, 10.0))
rc = Raycaster(V, F)
R_bs = rpy_to_rot(1.0472, 0.0, 1.571)
d = np.load(dump)
offs = np.r_[0, np.cumsum(d['n'])]
v = np.radians(np.linspace(-10, 10, 81))


def score(split):
    lo, hi = stats[split]['t']
    P, Y = [], []
    for k, t in enumerate(d['t']):
        if not lo <= t < hi:
            continue
        pk = d['peaks'][offs[k]:offs[k + 1]]
        pr = d['probs'][offs[k]:offs[k + 1]]
        r = RMAX - pk[:, 0] / (NB - 1) * (RMAX - RMIN)
        b = np.radians(-HFOV / 2 + pk[:, 1] / (NBEAM - 1) * HFOV)
        cam = np.abs(b) <= np.radians(37.5)
        if not cam.any():
            continue
        r, b, pr = r[cam], b[cam], pr[cam]
        R, p = gt.pose(t)
        bb, vv = np.meshgrid(b, v, indexing='ij')
        dl = np.stack([np.sin(bb) * np.cos(vv), np.sin(vv), np.cos(bb) * np.cos(vv)], -1).reshape(-1, 3)
        th, tri = rc.cast(np.broadcast_to(p, dl.shape).copy(), dl @ (R @ R_bs).T)
        th, tri = th.reshape(bb.shape), tri.reshape(bb.shape)
        cand = (tri >= 0) & (np.abs(th - r[:, None]) <= TOL)
        isobj = cand & (tri2obj[np.maximum(tri, 0)] >= 0)
        nc = cand.sum(1)
        keep = nc > 0
        P.append(pr[keep])
        Y.append((isobj.sum(1)[keep] * 2 > nc[keep]).astype(int))
    P, Y = np.concatenate(P), np.concatenate(Y)
    eps = 1e-6
    ll = -np.mean(np.log(np.clip(P[np.arange(len(Y)), Y], eps, 1)))
    ll0 = -np.mean(np.log(prior[Y]))
    brier = np.mean((P[:, 1] - Y) ** 2)
    brier0 = np.mean((prior[1] - Y) ** 2)
    pos, neg = P[Y == 1, 1], P[Y == 0, 1]
    auc = float('nan')
    if len(pos) and len(neg):
        ranks = np.argsort(np.argsort(np.r_[pos, neg])) + 1
        auc = (ranks[:len(pos)].sum() - len(pos) * (len(pos) + 1) / 2) / (len(pos) * len(neg))
    return {'points': int(len(Y)), 'structure_frac': float(Y.mean()),
            'logloss_camera': float(ll), 'logloss_prior': float(ll0),
            'brier_camera': float(brier), 'brier_prior': float(brier0),
            'auc_p_structure': float(auc),
            'accuracy_argmax': float(np.mean(P.argmax(1) == Y)),
            'accuracy_prior_argmax': float(np.mean(prior.argmax() == Y))}


res = {s: score(s) for s in ('train', 'test')}
json.dump(res, open(out, 'w'), indent=1)
print(json.dumps(res, indent=1))
