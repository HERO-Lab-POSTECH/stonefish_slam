"""Platt calibration of the class map on the validation split (offline, uses GT labels).

usage: CUDA_VISIBLE_DEVICES=1 python fit_calibration.py <dataset_dir> <weights> <out.json>

The noisy-OR map treats detector scores as probabilities; eval_pixels showed they
are over-confident (log loss above the constant prior). Fit p' = sigmoid(a*logit(p) + b)
on validation pixels (the split the score threshold was also chosen on), then
report validation and test log loss / Brier before and after. a, b go to
camera_semantic_node (calibration_a / calibration_b).
"""
import json
import os
import sys

import cv2
import numpy as np
from ultralytics import YOLO

data, weights, out = sys.argv[1:4]
model = YOLO(weights)
S = 0.5
rng = np.random.default_rng(0)


def maps(split, keep=0.05):
    P, Y = [], []
    for line in open(os.path.join(data, 'gt', split, 'instances.jsonl')):
        m = json.loads(line)
        img = cv2.imread(os.path.join(data, 'images', split, m['stem'] + '.jpg'))
        gt = cv2.imread(os.path.join(data, 'gt', split, m['stem'] + '_obj.png'), cv2.IMREAD_UNCHANGED) > 0
        h, w = int(img.shape[0] * S), int(img.shape[1] * S)
        gt = cv2.resize(gt.astype(np.uint8), (w, h), interpolation=cv2.INTER_NEAREST) > 0
        res = model.predict(img, imgsz=640, conf=0.05, device=0, verbose=False)[0]
        miss = np.ones((h, w))
        if res.masks is not None:
            for s, poly in zip(res.boxes.conf.cpu().numpy(), res.masks.xy):
                if len(poly) >= 3:
                    mk = np.zeros((h, w), np.uint8)
                    cv2.fillPoly(mk, [np.int32(np.round(poly * S))], 1)
                    miss *= 1.0 - float(s) * mk
        sel = rng.random(h * w) < keep
        P.append((1.0 - miss).ravel()[sel])
        Y.append(gt.ravel()[sel])
    return np.concatenate(P), np.concatenate(Y).astype(float)


def logit(p):
    p = np.clip(p, 1e-4, 1 - 1e-4)
    return np.log(p / (1 - p))


def fit(z, y):
    from scipy.optimize import minimize

    def nll(ab):
        u = ab[0] * z + ab[1]
        return float(np.mean(np.logaddexp(0, u) - y * u))   # stable logistic log loss
    res = minimize(nll, [1.0, 0.0], method='L-BFGS-B', bounds=[(0.01, 10.0), (-20.0, 20.0)])
    return float(res.x[0]), float(res.x[1])


def scores(p, y):
    p = np.clip(p, 1e-6, 1 - 1e-6)
    return {'logloss': float(-np.mean(y * np.log(p) + (1 - y) * np.log(1 - p))),
            'brier': float(np.mean((p - y) ** 2))}


pv, yv = maps('val')
a, b = fit(logit(pv), yv)
pt, yt = maps('test')
cal = lambda p: 1 / (1 + np.exp(-(a * logit(p) + b)))  # noqa: E731
f = yv.mean()
r = {'a': a, 'b': b, 'val_pixels': int(len(yv)), 'test_pixels': int(len(yt)),
     'val_raw': scores(pv, yv), 'val_cal': scores(cal(pv), yv),
     'test_raw': scores(pt, yt), 'test_cal': scores(cal(pt), yt),
     'test_const_prior': scores(np.full_like(yt, f), yt)}
json.dump(r, open(out, 'w'), indent=1)
print(json.dumps(r, indent=1))
