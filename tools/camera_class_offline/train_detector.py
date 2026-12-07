"""Train the camera detector (YOLO-seg) on the simulator labels. Offline.

usage: CUDA_VISIBLE_DEVICES=1 python train_detector.py <dataset_dir> <out_dir> [hours]
GPU: the RTX 4060 only (index 1 on the shared host, OVERNIGHT.md §2).
"""
import sys

from ultralytics import YOLO

data, out = sys.argv[1], sys.argv[2]
hours = float(sys.argv[3]) if len(sys.argv) > 3 else 0.75
model = YOLO('yolo11n-seg.pt')        # COCO-pretrained start, smallest size
model.train(data=f'{data}/data.yaml', epochs=80, time=hours, imgsz=640, batch=16, device=0,
            workers=2, cache='ram', project=out, name='seg', exist_ok=True, patience=20,
            seed=0, deterministic=True, plots=True, verbose=False)
