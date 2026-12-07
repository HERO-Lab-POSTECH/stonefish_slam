"""v2.7 qualitative check: run the sim-trained detector on the v2.7 front / downward cameras.

usage: CUDA_VISIBLE_DEVICES=1 python qual_v27.py <kaist db3> <weights> <out_prefix> [n]
No labels exist for v2.7 — this only counts detections and writes overlays to look at.
"""
import json
import sys

import cv2
import numpy as np
from ultralytics import YOLO

from scene_gt import Db3

db_path, weights, out = sys.argv[1:4]
n = int(sys.argv[4]) if len(sys.argv) > 4 else 60
db = Db3(db_path)
model = YOLO(weights)
summary = {}
for cam in ('camera_front', 'camera_downward'):
    topic = f'/vehicle_synced/{cam}/image_color/compressed'
    stamps = [t for t, _, _ in db.raw(topic)]
    picks = np.linspace(0, len(stamps) - 1, n).astype(int)
    tiles, counts, scores = [], [], []
    for k, i in enumerate(picks):
        _, m = next(db.messages(topic, t0=stamps[i], t1=stamps[i]))
        img = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_COLOR)
        res = model.predict(img, imgsz=640, conf=0.25, device=0, verbose=False)[0]
        c = 0 if res.boxes is None else len(res.boxes)
        counts.append(c)
        if c:
            scores += res.boxes.conf.cpu().numpy().tolist()
        if k % max(1, n // 12) == 0 and len(tiles) < 12:
            tiles.append(cv2.resize(res.plot(), (320, 240)))
    while len(tiles) % 4:
        tiles.append(np.zeros_like(tiles[0]))
    cv2.imwrite(f'{out}_{cam}.jpg', np.vstack([np.hstack(tiles[i:i + 4]) for i in range(0, len(tiles), 4)]))
    summary[cam] = {'frames': n, 'frames_with_detection': int(np.count_nonzero(counts)),
                    'detections': int(sum(counts)),
                    'score_median': float(np.median(scores)) if scores else None}
json.dump(summary, open(out + '.json', 'w'), indent=1)
print(json.dumps(summary, indent=1))
