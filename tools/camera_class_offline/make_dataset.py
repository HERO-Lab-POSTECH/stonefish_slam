"""Camera detector dataset + evaluation ground truth from the sim scene (offline, PRIVILEGED).

usage: python make_dataset.py <db3> <model.obj> <out_dir>

Object definition ("기지물", label definition only, never used at run time):
the scene has one mesh (seabed + structures, segmentation class 9), so objects
are defined geometrically as what rises above the seabed:
  ground  = grey opening of the top-surface height with a disk of radius
            GROUND_RADIUS (structures narrower than 2R are removed by it);
  object  = connected regions where height - ground >= MIN_HEIGHT;
  a mesh triangle belongs to object k when its centroid lies in region k and
  stands >= MIN_HEIGHT above the ground there; within GROUND_RADIUS of the mesh
  rim the opening is undefined and nothing is an object.
  Natural relief narrower than 2R (rocks, ridges, the flanks of the dome west of
  the track) also counts — for localisation they are landmarks all the same.
MIN_HEIGHT = 0.3 m is the 3D map voxel (slam.yaml mapping_3d.map_3d_voxel_size):
anything lower cannot appear as its own voxel. GROUND_RADIUS = 4 m: half the
largest structure footprint seen in the height map (~8 m, scene_hm.jpg).

Split by bag time, no overlap: train [0, 0.6), val [0.6, 0.7), test [0.7, 1.0].
Train uses left + right images, val/test left only.
"""
import json
import os
import sys

import cv2
import numpy as np
from scipy import ndimage

from scene_gt import Db3, GtTrack, PinholeSensor, Raycaster, image_array, load_scene_mesh, stamp_s

GROUND_RADIUS = 4.0
MIN_HEIGHT = 0.3
GRID = 0.1
MIN_AREA_PX = 100          # instances smaller than this are not labelled / are ignored in eval
SPLITS = (('train', 0.0, 0.6, 3), ('val', 0.6, 0.7, 4), ('test', 0.7, 1.0, 2))  # name, t0, t1, frame step
CAMS = {'left': (0.30, -0.06, 0.0), 'right': (0.30, 0.06, 0.0)}
RPY = (1.0472, 0.0, 1.571)


def segment_objects(V, F, rc):
    """Triangle -> object id (-1 = seabed), plus the grids used."""
    x0, y0 = np.floor(V[:, :2].min(0)) - 1
    x1, y1 = np.ceil(V[:, :2].max(0)) + 1
    xs = np.arange(x0, x1, GRID) + GRID / 2
    ys = np.arange(y0, y1, GRID) + GRID / 2
    gx, gy = np.meshgrid(xs, ys)
    ztop = V[:, 2].min() - 1.0
    o = np.stack([gx.ravel(), gy.ravel(), np.full(gx.size, ztop)], 1)
    t, _ = rc.cast(o, np.tile([0.0, 0.0, 1.0], (gx.size, 1)))
    height = -(ztop + t).reshape(gx.shape)
    valid = np.isfinite(height)
    r = int(GROUND_RADIUS / GRID)
    yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
    disk = (xx ** 2 + yy ** 2) <= r * r
    big = 1e6
    # opening restricted to the mesh footprint: outside cells never win the min / max
    er = ndimage.grey_erosion(np.where(valid, height, big), footprint=disk)
    ground = ndimage.grey_dilation(np.where(valid, er, -big), footprint=disk)
    ground = np.where(valid, np.minimum(ground, height), np.nan)
    # Where the disk does not fit inside the mesh footprint the opening is not
    # defined (the mesh rim reads as a wall); no objects there.
    core = ndimage.binary_erosion(valid, structure=disk)
    top = np.where(core, height - ground, 0.0)
    regions, n = ndimage.label(top >= MIN_HEIGHT)
    C = V[F].mean(1)
    ci = np.clip(np.int64((C[:, 1] - ys[0]) / GRID + 0.5), 0, len(ys) - 1)
    cj = np.clip(np.int64((C[:, 0] - xs[0]) / GRID + 0.5), 0, len(xs) - 1)
    reg = regions[ci, cj]
    above = (-C[:, 2] - np.nan_to_num(ground[ci, cj], nan=1e9)) >= MIN_HEIGHT
    tri2obj = np.where((reg > 0) & above, reg - 1, -1)
    info = {'n_regions': int(n), 'tri_object_frac': float(np.mean(tri2obj >= 0))}
    return tri2obj, info, dict(xs=xs, ys=ys, top=top, regions=regions)


def polygons(mask):
    cs, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in cs:
        if cv2.contourArea(c) < MIN_AREA_PX or len(c) < 3:
            continue
        c = cv2.approxPolyDP(c, 1.0, True)
        if len(c) >= 3:
            out.append(c.reshape(-1, 2))
    return out


def main():
    db_path, obj, out = sys.argv[1:4]
    db = Db3(db_path)
    gt = GtTrack(db)
    V, F = load_scene_mesh(obj, 1.5, (0.0, 0.0, 10.0))
    rc = Raycaster(V, F)
    tri2obj, info, grids = segment_objects(V, F, rc)
    os.makedirs(out, exist_ok=True)
    np.savez_compressed(os.path.join(out, 'scene_objects.npz'), tri2obj=tri2obj, **grids)
    print('objects', info, flush=True)
    stats = {'segmentation': info, 'params': dict(GROUND_RADIUS=GROUND_RADIUS, MIN_HEIGHT=MIN_HEIGHT,
                                                  MIN_AREA_PX=MIN_AREA_PX, SPLITS=SPLITS)}
    info_msg = next(db.messages('/bluerov2/stereo/left/camera_info'))[1]
    cams = {k: PinholeSensor(info_msg.k, info_msg.width, info_msg.height, xyz, RPY) for k, xyz in CAMS.items()}
    t_first = gt.t[0]
    t_last = gt.t[-1]
    for name, a, b, step in SPLITS:
        lo, hi = t_first + a * (t_last - t_first), t_first + b * (t_last - t_first)
        for sub in ('images', 'labels', 'gt'):
            os.makedirs(os.path.join(out, sub, name), exist_ok=True)
        sides = ('left', 'right') if name == 'train' else ('left',)
        n_img = n_inst = n_pos = 0
        meta = open(os.path.join(out, 'gt', name, 'instances.jsonl'), 'w')
        for side in sides:
            topic = f'/bluerov2/stereo/{side}/image_color'
            for k, (_, raw, typ) in enumerate(db.raw(topic, t0=(lo - 1.0) * 1e9, t1=(hi + 1.0) * 1e9)):
                if k % step:
                    continue
                m = db.ts.deserialize_cdr(raw, typ)
                ts = stamp_s(m.header)
                if ts < lo or ts >= hi:
                    continue
                img = image_array(m)
                R, p = gt.pose(ts)
                o, d, shp = cams[side].pixel_rays(R, p)
                t, tri = rc.cast(o, d)
                obj_id = np.where(tri >= 0, tri2obj[np.maximum(tri, 0)], -1).reshape(shp)
                depth = t.reshape(shp).astype(np.float32)
                stem = f'{side}_{m.header.stamp.sec}_{m.header.stamp.nanosec:09d}'
                cv2.imwrite(os.path.join(out, 'images', name, stem + '.jpg'), img, [cv2.IMWRITE_JPEG_QUALITY, 92])
                lines = []
                inst = {}
                for oid in np.unique(obj_id[obj_id >= 0]):
                    mask = obj_id == oid
                    area = int(mask.sum())
                    inst[int(oid)] = (area, float(np.median(depth[mask])))
                    for poly in polygons(mask):
                        xy = (poly / [shp[1], shp[0]]).ravel()
                        lines.append('0 ' + ' '.join(f'{v:.5f}' for v in xy))
                open(os.path.join(out, 'labels', name, stem + '.txt'), 'w').write('\n'.join(lines))
                if name != 'train':
                    cv2.imwrite(os.path.join(out, 'gt', name, stem + '_obj.png'),
                                (obj_id + 1).astype(np.uint16))
                meta.write(json.dumps({'stem': stem, 't': ts, 'inst': inst}) + '\n')
                n_img += 1
                n_inst += sum(1 for a_, _ in inst.values() if a_ >= MIN_AREA_PX)
                n_pos += bool(lines)
                if n_img % 200 == 0:
                    print(name, side, n_img, flush=True)
        meta.close()
        stats[name] = dict(images=n_img, instances=n_inst, images_with_objects=n_pos, t=[lo, hi])
        print(name, stats[name], flush=True)
    json.dump(stats, open(os.path.join(out, 'stats.json'), 'w'), indent=1)
    open(os.path.join(out, 'data.yaml'), 'w').write(
        f"path: {out}\ntrain: images/train\nval: images/val\ntest: images/test\nnames:\n  0: structure\n")


if __name__ == '__main__':
    main()
