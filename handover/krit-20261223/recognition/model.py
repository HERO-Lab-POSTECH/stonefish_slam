"""Single training and reflection inference implementation for already staged data.
Resource locks and monitoring belong to the launcher, never to the model.
"""
import os
import json
import cv2
import torch
import ultralytics
import ultralytics.data.base
import ultralytics.data.dataset
from pathlib import Path
from ultralytics import YOLO
from ultralytics.models.yolo.segment.predict import SegmentationPredictor
from dataset import DATA, HERE, sha

def device_for(profile):
    cfg=json.loads((HERE/'devices.json').read_text())[profile]
    if ultralytics.__version__ != '8.4.138':
        raise RuntimeError(ultralytics.__version__)
    if cfg['device']=='mps':
        if not torch.backends.mps.is_available():
            raise RuntimeError('MPS unavailable')
    elif (os.environ.get('CUDA_VISIBLE_DEVICES')!=cfg['visible']
          or os.environ.get('CUDA_DEVICE_ORDER')!='PCI_BUS_ID'
          or torch.cuda.device_count()!=1 or cfg['name'] not in torch.cuda.get_device_name(0)):
        raise RuntimeError('unexpected CUDA device')
    torch.set_num_threads(1)
    torch.set_num_interop_threads(1)
    cv2.setNumThreads(1)
    for module in (ultralytics.utils,ultralytics.data.base,ultralytics.data.dataset):
        module.NUM_THREADS=1
    return cfg['device']

def aug(trainer):
    import torch
    orig = trainer.preprocess_batch
    def wrapped(batch):
        batch = orig(batch)
        x = batch['img']
        k = torch.empty(x.shape[0],1,1,1,device=x.device).uniform_(2,10)
        speck = torch._standard_gamma(k.expand_as(x).contiguous()) / k
        sig = torch.empty(x.shape[0],1,1,1,device=x.device).uniform_(0,12) / 255.0
        batch['img'] = (x * speck + torch.randn_like(x) * sig).clamp_(0,1)
        return batch
    trainer.preprocess_batch = wrapped
    print('AUG_CALLBACK_INSTALLED', flush=True)

def reverse_grid(a, shapes):
    chunks = a.split([h*w for h,w in shapes], -1)
    return torch.cat([z.unflatten(-1, (h,w)).flip(-1).flatten(-2)
                      for z,(h,w) in zip(chunks,shapes)], dim=-1)

def fuse(normal, reverse, width):
    (a,pa),raw = normal
    (b,pb),other = reverse
    shapes = [v.shape[-2:] for v in raw['feats']]
    assert shapes == [v.shape[-2:] for v in other['feats']]
    k = 4+raw['scores'].shape[1]
    assert k == 6 and a.shape == b.shape and a.shape[1]-k == pa.shape[1] == pb.shape[1]
    b = reverse_grid(b,shapes)
    b[:,0] = width-b[:,0]  # continuous xywh, grid centres use the half-cell offset
    # Keep each view's coefficients with its own basis. A single matmul now
    # reconstructs (a_coeff @ pa + b_coeff @ flip(pb)) / 2 before binarizing.
    pred = torch.cat((a[:,:k]+b[:,:k],a[:,k:],b[:,k:]),dim=1)*0.5
    proto = torch.cat((pa,pb.flip(-1)),dim=1)
    return pred,proto

class ReflectionPredictor(SegmentationPredictor):
    def inference(self,im,*args,**kwargs):
        normal = super().inference(im,*args,**kwargs)
        reverse = super().inference(im.flip(-1),*args,**kwargs)
        return fuse(normal, reverse, im.shape[-1])

def train(root,lists,job,device):
    initial=root/'weights/yolo11n-seg.pt'
    if sha(initial)!=DATA['initial']:
        raise ValueError('initial model changed')
    job.mkdir()
    os.link(root/'weights/yolo26n.pt',job/'yolo26n.pt')
    os.chdir(job)
    model=YOLO(str(initial))
    model.add_callback('on_train_start',aug)
    model.train(data=str(lists/'mc.yaml'),epochs=40,batch=8,patience=10,seed=0,
                deterministic=True,imgsz=1152,single_cls=False,workers=4,device=device,fraction=1.,
                degrees=5,translate=.05,scale=.1,fliplr=.5,flipud=0,mosaic=0,
                hsv_h=0,hsv_s=0,hsv_v=.4,nbs=64,mask_ratio=4,
                project=str(job/'runs'),name='main',exist_ok=False,plots=False)
    (job/'best.sha256').write_text(sha(job/'runs/main/weights/best.pt'))

def predict(root,job,stage,device):
    bags={'repeat':DATA['val']+DATA['negative']+DATA['repeat'],'blind':DATA['blind']}[stage]
    weight=job/'runs/main/weights/best.pt'
    digest=(job/'best.sha256').read_text().strip()
    if sha(weight)!=digest:
        raise ValueError('checkpoint mismatch')
    model=YOLO(str(weight))
    if list(model.names.values())!=DATA['classes']:
        raise ValueError(model.names)
    det=root/'dets'
    det.mkdir(exist_ok=True)
    with (root/(stage+'.started')).open('x') as fp:
        fp.write(digest)
    for bag in bags:
        files=sorted(str(p) for p in (root/'data'/bag/'fan').glob('*.png'))
        if not files or any(int(Path(p).stem)!=i for i,p in enumerate(files)):
            raise ValueError(bag)
        with (det/(bag+'.jsonl')).open('x') as fp:
            for j in range(0,len(files),16):
                paths=files[j:j+16]
                results=model.predict(paths,predictor=ReflectionPredictor,device=device,conf=.5,
                                      iou=.7,max_det=100,imgsz=1152,verbose=False)
                if not isinstance(model.predictor,ReflectionPredictor):
                    raise TypeError(model.predictor)
                for path,result in zip(paths,results,strict=True):
                    ds=[]
                    if result.masks is not None:
                        for xy,c,s in zip(result.masks.xy,result.boxes.cls.tolist(),
                                          result.boxes.conf.tolist(),strict=True):
                            if len(xy)>=3:
                                ds.append(dict(cls=int(c),score=float(s),xy=xy.tolist()))
                    print(json.dumps(dict(i=int(Path(path).stem),dets=ds)),file=fp)
                if j%1024==0: print(bag,j,len(files),flush=True)
    if sha(weight)!=digest:
        raise ValueError('checkpoint changed during inference')
    with (root/('predicted.sha256' if stage=='repeat' else 'blind.sha256')).open('x') as fp:
        fp.write(digest)
