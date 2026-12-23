#!/usr/bin/env python3
"""Standalone instrumented entrypoint. Uses the unchanged timed SLAM class."""
import sys
from pathlib import Path
from hashlib import sha256
import json
import os
from rclpy.qos_event import SubscriptionEventCallbacks
from timed_node import TimedNode
from stonefish_slam.core.slam import main
from map_io import Audit,stamp,line,clock,TOPIC,capture_tree
from stonefish_slam import ray_processor,octree_mapping


class Realtime(TimedNode):
    def create_subscription(self,msg_type,topic,callback,*args,**kwargs):
        side={"_on_image":"left","_on_right":"right"}.get(getattr(callback,"__name__",None))
        if not side:
            return super().create_subscription(msg_type,topic,callback,*args,**kwargs)
        def observed(msg):
            line(self.images,dict(side=side,ns=stamp(msg.header.stamp),recv_ns=clock()))
            return callback(msg)
        previous=getattr(kwargs.get("event_callbacks"),"message_lost",None)
        def lost(status):
            if hasattr(self,"rt_lost"):
                line(self.rt_lost,dict(side=side,total=status.total_count,change=status.total_count_change,recv_ns=clock()))
            if previous is not None:
                previous(status)
        kwargs["event_callbacks"]=SubscriptionEventCallbacks(message_lost=lost)
        return super().create_subscription(msg_type,topic,observed,*args,**kwargs)

    def _finalize_node_config(self):
        super()._finalize_node_config()
        d=Path(self.loop_closure.dump_path).parent/"map"
        m=self.mapper_3d
        if (self.mode!="slam" or self.enable_2d_mapping or not self.enable_3d_mapping or
                self.map_update_interval!=1 or not m.use_cpp_backend or not m.use_cpp_ray_processor or
                not isinstance(m.cpp_ray_processor,ray_processor.RayProcessor) or
                not isinstance(m.cpp_octree,octree_mapping.OctreeMapping) or not m.voxel_resolution==0.3
                or m.update_method!=os.environ["RT_METHOD"] or self.map_3d_pub.topic_name!=TOPIC
                or m.intensity_threshold!=int(os.environ["RT_THRESHOLD"])):
            raise ValueError("Expected original synchronous 3D SLAM with both C++ modules")
        info=dict(period=self.map_update_interval,method=m.update_method,resolution=m.voxel_resolution,
                  bearing_step=m.cpp_bearing_step,topic=TOPIC,mode=self.mode,extensions={})
        info["parameters"]={k:v.value for k,v in self.get_parameters_by_prefix("mapping_3d").items()}
        wanted=json.loads(Path(os.environ["RT_EXPECT"]).read_text())
        if info["parameters"]!=wanted:
            raise ValueError("mapping_3d parameters differ from the registered set: "+json.dumps(
                {k:[info["parameters"].get(k),wanted.get(k)] for k in set(wanted)|set(info["parameters"])
                 if info["parameters"].get(k)!=wanted.get(k)}))
        info["sonar"]={k:v.value for k,v in self.get_parameters_by_prefix("sonar").items()
                       if isinstance(v.value,(int,float,str,bool))}
        info["input"]={"beams":m.num_beams,"bins":m.num_bins,"range":[m.range_min,m.range_max],
                       "position":m.sonar_position.tolist(),"tilt_rad":float(m.sonar_tilt)}
        for mod in (ray_processor,octree_mapping):
            f=Path(mod.__file__).resolve()
            if f.suffix!=".so" or not str(f).startswith("/workspace/.wt/loc/install/"):
                raise ValueError("Unexpected backend "+str(f))
            info["extensions"][mod.__name__]=[str(f),sha256(f.read_bytes()).hexdigest()]
        if os.environ.get("RT_RAY_SHA") and info["extensions"]["stonefish_slam.ray_processor"][1]!=os.environ["RT_RAY_SHA"]:
            raise ValueError("ray_processor module is not the registered build")
        self.rt_dir=d
        self.images=(d/"images.jsonl").open("x",buffering=1)
        self.rt_lost=(d/"lost.jsonl").open("x",buffering=1)
        self.audit_file=(d/"updates.jsonl").open("x",buffering=1)
        self.audit=Audit()
        self.map_3d_pub=self.audit.attach(m,self.map_3d_pub)
        (d/"backend.json").write_text(json.dumps(info,indent=2))
        self.get_logger().info("RT_MAP_READY "+json.dumps(info))

    def _process_keyframe(self,frame,sonar_msg,points,peak_locs,waited):
        self.audit.begin(len(self.fg.keyframes),stamp(frame.time),waited,len(self._keyframes_waiting))
        try:
            return super()._process_keyframe(frame,sonar_msg,points,peak_locs,waited)
        except Exception as exc:
            self.audit.row["errors"].append("key "+repr(exc))
            raise
        finally:
            line(self.audit_file,self.audit.finish())

    def destroy_node(self):
        if hasattr(self,"audit"):
            remaining=[stamp(x[0].time) for x in self._keyframes_waiting]
            status=dict(keys=len(self.fg.keyframes),last_map_update_kf=self.last_map_update_kf,
                        queued=remaining,close_ns=clock(),camera_counts=dict(self.camera_loop.count))
            (self.rt_dir/"shutdown.json").write_text(json.dumps(status,default=str))
            try:
                capture_tree(self.mapper_3d.cpp_octree,self.rt_dir)
            except Exception as exc:
                (self.rt_dir/"snapshot_error.txt").write_text(repr(exc))
            self.audit_file.close()
            self.images.close()
            self.rt_lost.close()
        return super().destroy_node()


if __name__=="__main__":
    main(node_type=Realtime)
