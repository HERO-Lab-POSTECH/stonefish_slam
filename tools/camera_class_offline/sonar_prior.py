"""Class prior of sonar returns from the training split (offline, PRIVILEGED scene/GT).

usage: python sonar_prior.py <db3> <dataset_dir>
Casts the FLS fan (512 beams x 21 elevations, 0.5-40 m) from the GT pose every
2 s of the training time range and counts how many hits land on an object
(make_dataset.py definition). Prints the prior [background, structure] that
goes into camera_class.class_prior.
"""
import json
import sys

import numpy as np

from scene_gt import Db3, GtTrack, Raycaster, load_scene_mesh, rpy_to_rot

db_path, data = sys.argv[1:3]
obj = '/home/ksm/workspace/10-19_Projects/11_Research/02_krit/01_code/workspace/src/stonefish_sim/stonefish_description/data/models/infrastructure/meshes/model.obj'
stats = json.load(open(f'{data}/stats.json'))
lo, hi = stats['train']['t']
tri2obj = np.load(f'{data}/scene_objects.npz')['tri2obj']
db = Db3(db_path)
gt = GtTrack(db)
V, F = load_scene_mesh(obj, 1.5, (0.0, 0.0, 10.0))
rc = Raycaster(V, F)
b = np.radians(np.linspace(-65, 65, 512))
v = np.radians(np.linspace(-10, 10, 21))
bb, vv = np.meshgrid(b, v)
dl = np.stack([np.sin(bb) * np.cos(vv), np.sin(vv), np.cos(bb) * np.cos(vv)], -1).reshape(-1, 3)
R_bs = rpy_to_rot(1.0472, 0.0, 1.571)
n_obj = n_all = 0
n_obj_cam = n_all_cam = 0
in_cam = np.abs(bb.ravel()) <= np.radians(37.5)
for t in np.arange(lo, hi, 2.0):
    R, p = gt.pose(t)
    th, tri = rc.cast(np.broadcast_to(p, dl.shape).copy(), dl @ (R @ R_bs).T)
    ok = (tri >= 0) & (th >= 0.5) & (th <= 40.0)
    o = ok & (tri2obj[np.maximum(tri, 0)] >= 0)
    n_all += ok.sum(); n_obj += o.sum()
    n_all_cam += (ok & in_cam).sum(); n_obj_cam += (o & in_cam).sum()
f = n_obj / n_all
print(json.dumps({'prior': [round(1 - f, 4), round(f, 4)], 'hits': int(n_all),
                  'object_frac_in_camera_fov': round(n_obj_cam / n_all_cam, 4)}))
