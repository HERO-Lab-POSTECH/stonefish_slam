"""Run the frozen two-view model on a directory of sonar fan PNGs."""
import argparse
from pathlib import Path
from dataset import DATA, HERE, sha


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('weights',type=Path)
    parser.add_argument('fan',type=Path)
    parser.add_argument('output',type=Path)
    parser.add_argument('--device',default='cpu')
    a = parser.parse_args()
    if sha(a.weights) != (HERE/'model.sha256').read_text().split()[0]:
        parser.error('checkpoint hash mismatch')
    files = sorted(a.fan.glob('*.png'))
    if not files or any(int(x.stem)!=i for i,x in enumerate(files)):
        parser.error('expected zero-padded PNGs numbered from 0')
    import cv2, torch, ultralytics, json
    from model import ReflectionPredictor
    if ultralytics.__version__ != '8.4.138':
        parser.error('expected ultralytics 8.4.138')
    torch.set_num_threads(1)
    torch.set_num_interop_threads(1)
    cv2.setNumThreads(1)
    model = ultralytics.YOLO(str(a.weights))
    if list(model.names.values()) != DATA['classes']:
        parser.error('class ordering mismatch')
    with a.output.open('x') as out:
        for start in range(0,len(files),16):
            batch=files[start:start+16]
            results=model.predict([str(x) for x in batch], predictor=ReflectionPredictor,
                device=a.device, conf=.5, iou=.7, max_det=100, imgsz=1152, verbose=False)
            for p,r in zip(batch,results,strict=True):
                dets=[]
                if r.masks is not None:
                    for xy,c,s in zip(r.masks.xy,r.boxes.cls.tolist(),r.boxes.conf.tolist(),strict=True):
                        if len(xy)>=3:
                            dets.append(dict(cls=int(c),score=float(s),xy=xy.tolist()))
                print(json.dumps(dict(i=int(p.stem),dets=dets)),file=out)


if __name__=='__main__':
    main()

