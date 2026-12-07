"""Pixel-level quality of the class map the SLAM actually consumes (offline, uses GT labels).

usage: CUDA_VISIBLE_DEVICES=1 python eval_pixels.py <dataset_dir> <weights> <out.json> [split]

Post-hoc companion to eval_detector.py (added after its instance-level C1/F1 came
out low): the class map is what camera_class projects sonar arcs into, so this
scores P(structure | pixel) from the same noisy-OR as camera_semantic_node against
the GT object mask — Brier score, log loss, and IoU / precision / recall of p >= 0.5,
plus the same for a constant prior map.
"""
import json
import os
import sys

import cv2
import numpy as np
from ultralytics import YOLO

data, weights, out = sys.argv[1:4]
split = sys.argv[4] if len(sys.argv) > 4 else 'test'
model = YOLO(weights)
meta = [json.loads(l) for l in open(os.path.join(data, 'gt', split, 'instances.jsonl'))]
S = 0.5                                  # camera_semantic_node output_scale
acc = dict(tp=0, fp=0, fn=0, brier=0.0, ll=0.0, n=0, pos=0)
for m in meta:
    img = cv2.imread(os.path.join(data, 'images', split, m['stem'] + '.jpg'))
    gt = cv2.imread(os.path.join(data, 'gt', split, m['stem'] + '_obj.png'), cv2.IMREAD_UNCHANGED) > 0
    h, w = int(img.shape[0] * S), int(img.shape[1] * S)
    gt = cv2.resize(gt.astype(np.uint8), (w, h), interpolation=cv2.INTER_NEAREST) > 0
    res = model.predict(img, imgsz=640, conf=0.05, device=0, verbose=False)[0]
    miss = np.ones((h, w))
    if res.masks is not None:
        for s, poly in zip(res.boxes.conf.cpu().numpy(), res.masks.xy):
            if len(poly) < 3:
                continue
            mk = np.zeros((h, w), np.uint8)
            cv2.fillPoly(mk, [np.int32(np.round(poly * S))], 1)
            miss *= 1.0 - float(s) * mk
    p = 1.0 - miss
    pred = p >= 0.5
    acc['tp'] += int((pred & gt).sum()); acc['fp'] += int((pred & ~gt).sum()); acc['fn'] += int((~pred & gt).sum())
    acc['brier'] += float(((p - gt) ** 2).sum())
    acc['ll'] += float(-np.log(np.clip(np.where(gt, p, 1 - p), 1e-6, 1)).sum())
    acc['n'] += gt.size; acc['pos'] += int(gt.sum())
f = acc['pos'] / acc['n']
r = {'split': split, 'frames': len(meta), 'structure_pixel_frac': f,
     'iou': acc['tp'] / max(acc['tp'] + acc['fp'] + acc['fn'], 1),
     'precision': acc['tp'] / max(acc['tp'] + acc['fp'], 1), 'recall': acc['tp'] / max(acc['tp'] + acc['fn'], 1),
     'brier': acc['brier'] / acc['n'], 'logloss': acc['ll'] / acc['n'],
     'brier_const_prior': f * (1 - f), 'logloss_const_prior': -(f * np.log(f) + (1 - f) * np.log(1 - f))}
json.dump(r, open(out, 'w'), indent=1)
print(json.dumps(r, indent=1))
