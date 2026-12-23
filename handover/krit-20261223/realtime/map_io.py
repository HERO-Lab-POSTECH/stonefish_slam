"""Instrumentation of existing mapper objects. No changes to estimates or Octomap data."""
from pathlib import Path
from time import monotonic_ns as clock
from hashlib import sha256
import json

TOPIC="/stonefish_slam/mapping/map_3d_octomap"
MIB=1024*1024
LIMIT=512*MIB
MAX=64*MIB


def stamp(s):
    return s.sec*10**9+s.nanosec


def line(stream,row):
    stream.write(json.dumps(row,separators=(",",":"),allow_nan=False)+"\n")


def describe(msg):
    data=memoryview(msg.data).cast("B").tobytes()
    return dict(stamp_ns=stamp(msg.header.stamp),frame_id=msg.header.frame_id,
                id=msg.id,binary=bool(msg.binary),resolution=msg.resolution,
                size=len(data),sha256=sha256(data).hexdigest()),data


def atomic(path,data):
    tmp=path.with_suffix(path.suffix+".partial")
    tmp.write_bytes(data)
    tmp.replace(path)


class Store:
    def __init__(self,folder,limit=LIMIT):
        self.folder=folder
        (folder/"frames").mkdir()
        self.out=(folder/"received.jsonl").open("x",buffering=1)
        self.seq=0
        self.remaining=limit

    def save(self,msg,raw,recv_ns):
        meta,data=describe(msg)
        meta.update(seq=self.seq,recv_ns=recv_ns,cdr_size=len(raw),cdr_sha256=sha256(raw).hexdigest(),file=None)
        if not data or len(raw)>MAX:
            meta["error"]="empty or oversized map"
            line(self.out,meta)
            raise ValueError(meta["error"])
        if len(raw)<=self.remaining:
            meta["file"]=f"frames/{self.seq:06d}.cdr"
            (self.folder/meta["file"]).write_bytes(raw)
            self.remaining-=len(raw)
        else:
            self.remaining=0
        atomic(self.folder/"final.cdr",raw)
        atomic(self.folder/"final.bin",data)
        atomic(self.folder/"final.json",(json.dumps(meta,sort_keys=True)+"\n").encode())
        line(self.out,meta)
        self.seq+=1


class Ray:
    def __init__(self,audit,original):
        self.audit,self.original=audit,original

    def process_sonar_image(self,*args,**kwargs):
        row=self.audit.row
        row["cpp_calls"]+=1
        row["cpp_start_ns"]=clock()
        try:
            result=self.original.process_sonar_image(*args,**kwargs)
            row["cpp_success"]+=1
            return result
        except Exception as exc:
            row["errors"].append("ray "+repr(exc))
            raise
        finally:
            row["cpp_end_ns"]=clock()


class Publisher:
    def __init__(self,audit,original):
        self.audit,self.original=audit,original

    def publish(self,msg):
        row=self.audit.row
        row.update(describe(msg)[0])
        row["publish_start_ns"]=clock()
        try:
            result=self.original.publish(msg)
        except Exception as exc:
            row["errors"].append("publish "+repr(exc))
            raise
        row["publish_end_ns"]=clock()
        return result


class Audit:
    def attach(self,mapper,pub):
        self.original_update=mapper.update_map_from_slam
        self.original_serialize=mapper.get_octomap_msg
        mapper.cpp_ray_processor=Ray(self,mapper.cpp_ray_processor)
        mapper.update_map_from_slam=self.update
        mapper.get_octomap_msg=self.serialize
        return Publisher(self,pub)

    def begin(self,key,ns,waiting,queued):
        self.row=dict(key=key,sonar_ns=ns,process_ns=clock(),queue_wait_s=waiting,queued=queued,
                      cpp_calls=0,cpp_success=0,image_count=0,errors=[])

    def update(self,frames):
        row=self.row
        row.update(batch_size=len(frames),
                   image_count=sum(x.image is not None for x in frames),
                   frame_stamps=[stamp(x.time) for x in frames])
        if frames:
            k=frames[-1]
            row["pose"]=dict(x=k.pose.x(),y=k.pose.y(),z=k.pose3.z(),yaw=k.pose.theta())
        row["start_ns"]=clock()
        try:
            result=self.original_update(frames)
        except Exception as exc:
            row["errors"].append("update "+repr(exc))
            raise
        row["end_ns"]=clock()
        return result

    def serialize(self,*args,**kwargs):
        row=self.row
        row["serialize_start_ns"]=clock()
        try:
            msg=self.original_serialize(*args,**kwargs)
        except Exception as exc:
            row["errors"].append("serialize "+repr(exc))
            raise
        row["serialize_end_ns"]=clock()
        if not len(msg.data):
            row["errors"].append("empty octomap")
        return msg

    def finish(self):
        r=self.row
        if r["cpp_success"]!=1 or r.get("image_count")!=1 or r.get("frame_stamps")!=[r["sonar_ns"]]:
            r["errors"].append("unconfirmed map update")
        if not r.get("publish_end_ns"):
            r["errors"].append("missing publication")
        r["finish_ns"]=clock()
        return r


def capture_tree(tree,folder):
    import numpy as np
    stats=tree.get_map_stats()
    if stats.num_leaf_nodes*32+1024>256*MIB:
        raise ValueError("leaf snapshot exceeds registered space")
    leaves=tree.get_occupied_cells(threshold=0.0)
    if leaves.ndim!=2 or leaves.shape[1]!=4 or leaves.dtype!=np.float64:
        raise ValueError("unexpected leaf array")
    raw=tree.serialize_to_binary()
    meta=dict(num_nodes=stats.num_nodes,num_leaf_nodes=stats.num_leaf_nodes,memory_mb=stats.memory_mb,
              tree_sha256=sha256(raw).hexdigest(),leaf_rows=len(leaves),tree_size=len(raw),snapshot_ns=clock())
    np.save(folder/"final_leaves.npy",leaves,allow_pickle=False)
    atomic(folder/"tree.json",json.dumps(meta).encode())
