"""Preview the object definition: top view of regions + object masks over camera frames.

usage: python preview_objects.py <db3> <model.obj> <out_prefix>
"""
import sys

import cv2
import numpy as np

from make_dataset import RPY, segment_objects
from scene_gt import Db3, GtTrack, PinholeSensor, Raycaster, image_array, load_scene_mesh, stamp_s

db_path, obj, out = sys.argv[1:4]
db = Db3(db_path)
gt = GtTrack(db)
V, F = load_scene_mesh(obj, 1.5, (0.0, 0.0, 10.0))
rc = Raycaster(V, F)
tri2obj, info, g = segment_objects(V, F, rc)
print(info)
reg = g['regions']
rng = np.random.default_rng(0)
lut = rng.integers(60, 255, (reg.max() + 1, 3)).astype(np.uint8)
lut[0] = 0
top = lut[reg]
top = cv2.flip(cv2.transpose(top), 0)
cv2.imwrite(out + '_regions.png', top)
info_msg = next(db.messages('/bluerov2/stereo/left/camera_info'))[1]
cam = PinholeSensor(info_msg.k, info_msg.width, info_msg.height, (0.30, -0.06, 0.0), RPY)
ts_all = [t for t, _, _ in db.raw('/bluerov2/stereo/left/camera_info')]
tiles = []
for tb in [ts_all[int(i)] for i in np.linspace(300, len(ts_all) - 300, 9)]:
    _, m = next(db.messages('/bluerov2/stereo/left/image_color', t0=tb - 1e9, t1=tb + 1e9))
    img = image_array(m)
    R, p = gt.pose(stamp_s(m.header))
    o, d, shp = cam.pixel_rays(R, p)
    _, tri = rc.cast(o, d)
    oid = np.where(tri >= 0, tri2obj[np.maximum(tri, 0)], -1).reshape(shp)
    col = lut[(oid + 1) % len(lut)]
    ov = img.copy()
    msk = oid >= 0
    ov[msk] = (0.5 * ov[msk] + 0.5 * col[msk]).astype(np.uint8)
    tiles.append(cv2.resize(ov, (320, 240)))
cv2.imwrite(out + '_masks.jpg', np.vstack([np.hstack(tiles[i:i + 3]) for i in range(0, 9, 3)]))
