"""Check camera/FLS geometry against the scene mesh (offline, privileged).

usage: python check_geometry.py <db3> <model.obj> <out_prefix> [n_frames]

1. Camera: raycast depth with GT pose + .scn extrinsic, overlay depth edges on the
   recorded left image -> if the extrinsic/pose conventions are right, edges sit on
   the rendered structures.
2. FLS: predicted polar hit image for mount tilt 30 deg (roll 60) and 10 deg
   (roll 80), bearing sign +/-; correlate each with the recorded FLS image.
"""
import sys

import cv2
import numpy as np

from scene_gt import Db3, GtTrack, PinholeSensor, Raycaster, image_array, load_scene_mesh, rpy_to_rot, stamp_s

db_path, obj, out = sys.argv[1:4]
n = int(sys.argv[4]) if len(sys.argv) > 4 else 6
db = Db3(db_path)
gt = GtTrack(db)
V, F = load_scene_mesh(obj, 1.5, (0.0, 0.0, 10.0))
rc = Raycaster(V, F)
info = next(db.messages('/bluerov2/stereo/left/camera_info'))[1]
cam = PinholeSensor(info.k, info.width, info.height, (0.30, -0.06, 0.0), (1.0472, 0.0, 1.571))

t_all = [t for t, _, _ in db.raw('/bluerov2/stereo/left/camera_info')]
picks = [t_all[int(k)] for k in np.linspace(200, len(t_all) - 200, n)]
tiles = []
for tb in picks:
    _, img_msg = next(db.messages('/bluerov2/stereo/left/image_color', t0=tb - 1, t1=tb + 2e8))
    ts = stamp_s(img_msg.header)
    img = image_array(img_msg)
    R, p = gt.pose(ts)
    o, d, shp = cam.pixel_rays(R, p, step=1)
    t, tri = rc.cast(o, d)
    depth = t.reshape(shp)
    dv = np.where(np.isfinite(depth), depth, 60.0).astype(np.float32)
    edges = cv2.Canny(np.uint8(np.clip(dv * 4, 0, 255)), 30, 90)
    ov = img.copy()
    ov[edges > 0] = (0, 255, 0)
    cv2.putText(ov, f't={ts:.1f} d_med={np.median(dv):.1f}', (5, 20), 0, 0.6, (255, 255, 255), 1)
    tiles.append(cv2.resize(ov, (320, 240)))
rows = [np.hstack(tiles[i:i + 3]) for i in range(0, len(tiles) - len(tiles) % 3, 3)]
cv2.imwrite(out + '_cam.jpg', np.vstack(rows))

# --- FLS
nb, nr, hfov, vfov, rmin, rmax = 512, 500, 130.0, 20.0, 0.5, 40.0
b = np.radians(np.linspace(-hfov / 2, hfov / 2, nb))
v = np.radians(np.linspace(-vfov / 2, vfov / 2, 41))
bb, vv = np.meshgrid(b, v)
res = []
fls_t = [t for t, _, _ in db.raw('/bluerov2/fls/image')]
for k, tb in enumerate([fls_t[int(i)] for i in np.linspace(300, len(fls_t) - 300, 4)]):
    _, m = next(db.messages('/bluerov2/fls/image', t0=tb - 1, t1=tb + 1e8))
    real = image_array(m)[..., 0].astype(np.float32)
    R, p = gt.pose(stamp_s(m.header))
    row_scores = {}
    for roll in (1.0472, 1.39626):
        for sgn in (1, -1):
            dl = np.stack([sgn * np.sin(bb) * np.cos(vv), np.sin(vv), np.cos(bb) * np.cos(vv)], -1).reshape(-1, 3)
            dw = dl @ (R @ rpy_to_rot(roll, 0.0, 1.571)).T
            t, _ = rc.cast(np.broadcast_to(p, dw.shape).copy(), dw)
            pred = np.zeros((nr, nb), np.float32)
            ok = np.isfinite(t) & (t < rmax) & (t > rmin)
            row = np.int32((rmax - t[ok]) / ((rmax - rmin) / nr))
            col = np.tile(np.arange(nb), len(v))[ok]
            np.add.at(pred, (np.clip(row, 0, nr - 1), col), 1.0)
            pred = cv2.GaussianBlur(pred, (0, 0), 2)
            c = np.corrcoef(pred.ravel(), real.ravel())[0, 1]
            row_scores[(round(90 - np.degrees(roll)), sgn)] = round(float(c), 3)
            if k == 0:
                cv2.imwrite(out + f'_fls_pred_tilt{round(90 - np.degrees(roll))}_s{sgn}.png',
                            np.uint8(255 * pred / max(pred.max(), 1e-6)))
    if k == 0:
        cv2.imwrite(out + '_fls_real.png', np.uint8(real))
    res.append(row_scores)
    print('FLS corr (tilt_deg, bearing_sign):', row_scores)
