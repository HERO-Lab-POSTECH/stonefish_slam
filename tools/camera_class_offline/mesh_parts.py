"""Connected components of the scene mesh (shared vertices, and welded by position).

usage: python mesh_parts.py <model.obj>
"""
import sys

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

from scene_gt import load_scene_mesh

V, F = load_scene_mesh(sys.argv[1], 1.5, (0.0, 0.0, 10.0))
for weld in (False, True):
    if weld:
        q = np.round(V / 1e-4).astype(np.int64)
        _, inv = np.unique(q, axis=0, return_inverse=True)
        Fi = inv.reshape(-1)[F]
    else:
        Fi = F
    n = Fi.max() + 1
    e = np.concatenate([Fi[:, [0, 1]], Fi[:, [1, 2]], Fi[:, [2, 0]]])
    A = coo_matrix((np.ones(len(e)), (e[:, 0], e[:, 1])), shape=(n, n))
    k, lab = connected_components(A, directed=False)
    tl = lab[Fi[:, 0]]
    cnt = np.bincount(tl)
    order = np.argsort(-cnt)
    print('weld', weld, 'components', k, 'with tris', np.count_nonzero(cnt))
    for c in order[:25]:
        if cnt[c] == 0:
            break
        P = V[F[tl == c].ravel()]
        ext = P.max(0) - P.min(0)
        print(f'  comp {c}: tris {cnt[c]}, centre {P.mean(0).round(1)}, extent {ext.round(1)}')
    np.save(sys.argv[1].split('/')[-1] + f'_parts_weld{int(weld)}.npy', tl)
