"""Top-down height map of the scene mesh + height above a morphological ground.

usage: python scene_heightmap.py <model.obj> <odom_coarse.npy> <out_prefix>
Offline / privileged (scene model). Writes <out>_hm.npz and <out>_hm.jpg.
"""
import sys

import cv2
import numpy as np
from scipy import ndimage

from scene_gt import Raycaster, load_scene_mesh

obj, odom, out = sys.argv[1:4]
V, F = load_scene_mesh(obj, 1.5, (0.0, 0.0, 10.0))
rc = Raycaster(V, F)
res = 0.1
x0, y0 = np.floor(V[:, :2].min(0)) - 1
x1, y1 = np.ceil(V[:, :2].max(0)) + 1
xs = np.arange(x0, x1, res) + res / 2
ys = np.arange(y0, y1, res) + res / 2
gx, gy = np.meshgrid(xs, ys)            # rows = y (east), cols = x (north)
ztop = V[:, 2].min() - 1.0
o = np.stack([gx.ravel(), gy.ravel(), np.full(gx.size, ztop)], 1)
d = np.tile([0.0, 0.0, 1.0], (gx.size, 1))
t, tri = rc.cast(o, d)
depth = (ztop + t).reshape(gx.shape)     # NED z of the top surface
height = -depth                           # up is +
valid = np.isfinite(height)
print('grid', height.shape, 'coverage', valid.mean(), 'depth range', np.nanmin(depth), np.nanmax(depth))
h = np.where(valid, height, np.nanmin(height))
tops = {}
for R in (2.0, 4.0, 8.0):
    r = int(R / res)
    yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
    disk = (xx ** 2 + yy ** 2) <= r * r
    ground = ndimage.grey_opening(h, footprint=disk)
    tops[R] = np.where(valid, h - ground, 0.0)
    print('R', R, 'tophat pct', np.percentile(tops[R][valid], [50, 90, 95, 99]).round(2),
          'frac>0.3', np.mean(tops[R][valid] > 0.3).round(3), 'frac>1.0', np.mean(tops[R][valid] > 1.0).round(3))
np.savez_compressed(out + '_hm.npz', xs=xs, ys=ys, depth=depth, **{f'top{int(R)}': v for R, v in tops.items()})


def to_img(a, lo, hi):
    n = np.uint8(np.clip((a - lo) / (hi - lo), 0, 1) * 255)
    im = cv2.applyColorMap(n, cv2.COLORMAP_JET)
    im[~valid] = 0
    return im


od = np.load(odom)
pts = np.int32(np.stack([(od[:, 1] - x0) / res, (od[:, 2] - y0) / res], 1))
ims = [to_img(height, np.nanpercentile(height, 1), np.nanpercentile(height, 99))]
ims += [to_img(tops[R], 0, 2.0) for R in (2.0, 4.0, 8.0)]
for im in ims:
    for k in range(len(pts) - 1):
        cv2.line(im, tuple(map(int, pts[k])), tuple(map(int, pts[k + 1])), (255, 255, 255), 1)
# north (x, columns) up: transpose then flip vertically
ims = [cv2.flip(cv2.transpose(im), 0) for im in ims]
ims = [cv2.resize(im, (im.shape[1] * 2 // 3, im.shape[0] * 2 // 3)) for im in ims]
for im, name in zip(ims, ['height', 'top R2', 'top R4', 'top R8']):
    cv2.putText(im, name, (5, 20), 0, 0.6, (255, 255, 255), 2)
cv2.imwrite(out + '_hm.jpg', np.vstack([np.hstack(ims[:2]), np.hstack(ims[2:])]))
