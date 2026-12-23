"""Pair only exact publication/subscription records. Never manufacture a map."""
from pathlib import Path
from hashlib import sha256
import json
import sys
import numpy as np


def rows(path):
    with path.open() as stream:
        return [json.loads(line) for line in stream]


def signature(r):
    return tuple(r.get(k) for k in ("stamp_ns","size","sha256","id","binary","frame_id","resolution"))


def durations(values):
    a=np.asarray(list(values),dtype=float)/1e6
    if not len(a):
        return None
    return dict(n=len(a),median=float(np.median(a)),p95=float(np.percentile(a,95)),max=float(a.max()))


def snapshot(d,pub,recv,tree):
    if not recv or not pub or not tree:
        return False
    f=recv[-1]
    a=np.load(d/"final_leaves.npy",mmap_mode="r",allow_pickle=False)
    return (signature(pub[-1])==signature(f) and f["sha256"]==tree["tree_sha256"]
            and f["size"]==tree["tree_size"]>0 and tree["num_leaf_nodes"]==tree["leaf_rows"]>0
            and a.shape==(tree["leaf_rows"],4) and a.dtype==np.float64
            and all(sha256((d/name).read_bytes()).hexdigest()==f[key] for name,key in
                    (("final.cdr","cdr_sha256"),("final.bin","sha256"))))


def recorded(metadata):
    """Sensor message counts of the input recording (its metadata.yaml), the counts the node must receive."""
    import yaml
    topics=yaml.safe_load(Path(metadata).read_text())["rosbag2_bagfile_information"]["topics_with_message_count"]
    count={t["topic_metadata"]["name"]:t["message_count"] for t in topics}
    return dict(sonar=count["/bluerov2/fls/image"],left=count["/bluerov2/stereo/left/image_color"],
                right=count["/bluerov2/stereo/right/image_color"])


def summarize(run,nkeys,expected):
    d=run/"map"
    rc=dict(l.split("=",1) for l in (run/"rc").read_text().splitlines() if "=" in l)
    end=int(rc["play_end_ns"])
    stop=int(rc["sigint_ns"])
    updates=rows(d/"updates.jsonl")
    pub=[r for r in updates if "publish_end_ns" in r]
    recv=rows(d/"received.jsonl")
    images=rows(d/"images.jsonl")
    events=rows(run/"loop_dump.timing.jsonl")
    times=lambda name: [e for e in events if e["event"]==name]
    arrivals={e["ns"]:e["steady_ns"] for e in times("receive")}
    trajectory=times("published")
    shutdown=json.loads((d/"shutdown.json").read_text())
    tree=json.loads((d/"tree.json").read_text()) if (d/"tree.json").exists() else {}
    same=snapshot(d,pub,recv,tree)
    if recv:
        f=json.loads((d/"final.json").read_text())
        assert all(f[k]==v for k,v in recv[-1].items())
        f.update(**tree,same_snapshot=same)
        (d/"final.json").write_text(json.dumps(f,indent=2)+"\n")
    matched=list(map(signature,pub))==list(map(signature,recv))
    issues=[]
    if not matched:
        issues.append("publication and reception differ")
    if not same:
        issues.append("tree snapshot unconfirmed")
    if not all(r["binary"] and r["id"]=="OcTree" and r["frame_id"]=="world_ned" and r["resolution"]==0.3 for r in recv):
        issues.append("map header mismatch")
    if not (len(pub)==len(updates)==nkeys==shutdown["keys"]==shutdown["last_map_update_kf"]==len(trajectory)>0
            and [r["key"] for r in updates]==list(range(nkeys))
            and [r["sonar_ns"] for r in updates]==[e["ns"] for e in trajectory]):
        issues.append("key accounting mismatch")
    if shutdown["queued"]:
        issues.append("unfinished keys")
    if any(r["errors"] for r in updates):
        issues.append("update errors")
    image_counts={s:sum(i["side"]==s for i in images) for s in ("left","right")}
    sonar=expected["sonar"]
    if len(times("receive"))!=sonar or len(arrivals)!=sonar or image_counts!={s:expected[s] for s in ("left","right")}:
        issues.append("sensor count mismatch")
    for label in ("trace","timing","score","paired"):
        if rc.get(label)!="0":
            issues.append(label+" check failed")
    ms={}
    for name,start,finish in [("key","process_ns","finish_ns"),("update","start_ns","end_ns"),
                              ("serialize","serialize_start_ns","serialize_end_ns"),
                              ("publish","publish_start_ns","publish_end_ns"),
                              ("map_total","start_ns","publish_end_ns")]:
        ms[name]=durations(r[finish]-r[start] for r in updates if start in r and finish in r)
    ms["queue"]=durations(r["queue_wait_s"]*1e9 for r in updates)
    if matched:
        ms["subscriber_from_publish_start"]=durations(b["recv_ns"]-a["publish_start_ns"] for a,b in zip(pub,recv))
        ms["arrival_to_subscriber"]=durations(b["recv_ns"]-arrivals[a["sonar_ns"]] for a,b in zip(pub,recv) if a["sonar_ns"] in arrivals)
    ms["arrival_to_trajectory"]=durations(e["steady_ns"]-arrivals[e["ns"]] for e in trajectory if e["ns"] in arrivals)
    last=pub[-1]["key"] if pub else None
    return dict(warnings=issues,same_snapshot=same,exact_sequence=matched,dump_keys=nkeys,
                sensor_expected=expected,
                sensor_received=dict(sonar=len(times("receive")),**image_counts),
                paired=len(times("paired")),trajectory=len(trajectory),shutdown=shutdown,
                updates=len(updates),update_ok=sum(not r["errors"] for r in updates),
                missing_image=sum(r["image_count"]==0 for r in updates),
                cpp_calls=sum(r["cpp_calls"] for r in updates),cpp_success=sum(r["cpp_success"] for r in updates),
                serialized=sum("serialize_end_ns" in r for r in updates),
                published=len(pub),received=len(recv),saved=sum(bool(r["file"]) for r in recv),
                last_map_key=last,latency_ms=ms,over_sensor_interval=sum(
                    a["finish_ns"]-a["process_ns"]>b["sonar_ns"]-a["sonar_ns"] for a,b in zip(updates,updates[1:])),
                after_play_end=sum(r["publish_end_ns"]>end for r in pub),
                unfinished_at_play_end=sum(r["finish_ns"]>end for r in updates)+len(shutdown["queued"]),
                after_sigint=sum(r["publish_end_ns"]>stop for r in pub),
                last_pub_from_end_s=(pub[-1]["publish_end_ns"]-end)/1e9 if pub else None)


if __name__=="__main__":
    from smr_score import read_dump
    run=Path(sys.argv[1])
    report=summarize(run,len(read_dump(run/"loop_dump.pkl")[0]),recorded(sys.argv[2]))
    with (run/"rc").open("a") as stream:
        for k in ("last_map_key","dump_keys"):
            print(k+"="+str(report[k]),file=stream)
    (run/"map/summary.json").write_text(json.dumps(report,indent=2)+"\n")
