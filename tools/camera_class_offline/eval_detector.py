"""C1 / F1 of the camera detector, object-instance level (offline, uses GT labels).

usage: CUDA_VISIBLE_DEVICES=1 python eval_detector.py <dataset_dir> <weights> <out.json>

Per frame, every ground-truth object instance with >= MIN_AREA_PX visible pixels
is one judgement; smaller visible pieces are "ignore" (a detection on them is
neither TP nor FP). A detection matches a GT instance at mask IoU >= 0.5
(greedy by score, COCO convention). A frame with no GT instance and no
detection is one correct non-detection (TN).

    C1 = (TP + TN) / (TP + FN + FP + TN)        (PLAN §2.1 탐지/미탐지 정확도)
    F1 = 2 TP / (2 TP + FP + FN)                 (PLAN §2.1 C2)

The score at which a detection counts is chosen on the validation split (max
F1) and then applied unchanged to the test split. Results are also split by the
instance's median camera distance.
"""
import json
import os
import sys

import cv2
import numpy as np
from ultralytics import YOLO

from make_dataset import MIN_AREA_PX

data, weights, out = sys.argv[1:4]
model = YOLO(weights)
DEPTH_BINS = ((0, 10), (10, 20), (20, 1e9))


def predict(split):
    rows = []
    meta = [json.loads(l) for l in open(os.path.join(data, 'gt', split, 'instances.jsonl'))]
    for k, m in enumerate(meta):
        stem = m['stem']
        img = cv2.imread(os.path.join(data, 'images', split, stem + '.jpg'))
        gt = cv2.imread(os.path.join(data, 'gt', split, stem + '_obj.png'), cv2.IMREAD_UNCHANGED).astype(np.int64) - 1
        res = model.predict(img, imgsz=640, conf=0.01, device=0, verbose=False)[0]
        dets = []
        if res.masks is not None:
            for s, poly in zip(res.boxes.conf.cpu().numpy(), res.masks.xy):
                mk = np.zeros(gt.shape, np.uint8)
                if len(poly) >= 3:
                    cv2.fillPoly(mk, [np.int32(np.round(poly))], 1)
                dets.append((float(s), mk.astype(bool)))
        insts = []
        ignore = np.zeros(gt.shape, bool)
        for oid_s, (area, depth) in m['inst'].items():
            mk = gt == int(oid_s)
            if area >= MIN_AREA_PX:
                insts.append((int(oid_s), depth, mk))
            else:
                ignore |= mk
        rows.append((stem, dets, insts, ignore))
        if k % 200 == 0:
            print(split, k, len(meta), flush=True)
    return rows


def score(rows, thr):
    tp = fp = fn = tn = 0
    by_depth = {b: [0, 0] for b in DEPTH_BINS}      # [tp, fn]
    per_obj = {}
    for stem, dets, insts, ignore in rows:
        dets = sorted([d for d in dets if d[0] >= thr], key=lambda d: -d[0])
        used = set()
        n_fp = 0
        for s, mk in dets:
            best, bi = 0.0, -1
            for j, (_, _, g) in enumerate(insts):
                if j in used:
                    continue
                inter = np.logical_and(mk, g).sum()
                iou = inter / max(np.logical_or(mk, g).sum(), 1)
                if iou > best:
                    best, bi = iou, j
            if best >= 0.5:
                used.add(bi)
            elif np.logical_and(mk, ignore).sum() >= 0.5 * max(mk.sum(), 1):
                continue
            else:
                n_fp += 1
        fp += n_fp
        tp += len(used)
        fn += len(insts) - len(used)
        if not insts and not dets:
            tn += 1
        for j, (oid, depth, _) in enumerate(insts):
            for b in DEPTH_BINS:
                if b[0] <= depth < b[1]:
                    by_depth[b][0 if j in used else 1] += 1
            per_obj.setdefault(oid, [0, 0])[0 if j in used else 1] += 1
    tot = tp + fn + fp + tn
    return {
        'thr': thr, 'TP': tp, 'FP': fp, 'FN': fn, 'TN_frames': tn,
        'C1': (tp + tn) / tot if tot else float('nan'),
        'F1': 2 * tp / (2 * tp + fp + fn) if tp + fp + fn else float('nan'),
        'precision': tp / (tp + fp) if tp + fp else float('nan'),
        'recall': tp / (tp + fn) if tp + fn else float('nan'),
        'recall_by_depth_m': {f'{a}-{b if b < 1e8 else "inf"}': (v[0] / max(v[0] + v[1], 1), v[0] + v[1])
                              for (a, b), v in by_depth.items()},
        'objects_seen': len(per_obj),
        'objects_detected_in_half_their_frames': sum(1 for v in per_obj.values() if v[0] >= v[1]),
    }


val = predict('val')
grid = np.round(np.arange(0.05, 0.95, 0.05), 2)
val_scores = [score(val, t) for t in grid]
best = max(val_scores, key=lambda r: r['F1'])
test = predict('test')
result = {'val_best': best, 'test': score(test, best['thr']),
          'test_at_0.25': score(test, 0.25), 'val_curve': [(r['thr'], r['F1'], r['C1']) for r in val_scores]}
json.dump(result, open(out, 'w'), indent=1)
print(json.dumps({k: result[k] for k in ('val_best', 'test')}, indent=1))
