"""Read camera measurements only at their first announcement, independently of later graph updates."""

import ast
import pickle
import re
from collections import defaultdict, deque
from types import SimpleNamespace as NS

import numpy as np


def inputs_at(path):
    frames, seq = [], {}
    with (path / "loop_dump.pkl").open("rb") as f:
        while True:
            try:
                r = pickle.load(f)
            except EOFError:
                break
            if r[0] == "keyframe":
                assert r[1] == len(frames)
                frames.append(r)
            elif r[5]:
                continue
            elif r[1] == "BetweenFactorPose2":
                seq[r[2][-1]] = r
            elif r[2][0]:
                assert np.isclose(r[4][2], 1 / 0.00436**2)
    assert len(seq) == len(frames) - 1
    with (path / "launch.log").open(errors="replace") as lines:
        return frames, seq, *arrivals(lines, frames)


def arrivals(lines, frames):
    def kv(txt):
        return dict(re.findall(r"(\w+)=([^\s]+)", txt))

    def loopid(d):
        return (d["source"], int(d["key"]), int(d["tgt"]))

    ready = set()
    ready_at = set()
    q = {"sonar": deque(maxlen=20), "camera": deque(maxlen=20)}
    windows = {}
    cands = {}
    added = defaultdict(list)
    inserted = set()
    for r in lines:
        if "[LOOP" not in r:
            continue
        d = kv(r)
        if "[LOOP] key=" in r or "[LOOPCAM] key=" in r:
            k = int(d["key"])
            src = "camera" if "[LOOPCAM]" in r else "sonar"
            if d.get("stage") == "time":
                if int(d["null"]) >= 499:
                    ready.add("camera")
                    ready_at.add(k)
            if "crit" in d:
                ready.add(src)
            if d.get("stage") not in ("verified", "deferred"):
                continue
            j = int(d["tgt"])
            a = src, k, j
            assert a not in cands
            assert (src in ready) == (d["stage"] == "verified"), (r, ready)
            z = np.fromstring(d["z"], sep=",")
            sz = np.fromstring(d["sz"], sep=",")
            assert (
                z.shape == sz.shape == (3,)
                and np.isfinite([z, sz]).all()
                and np.all(sz > 0)
            )
            assert 0 <= j < k < len(frames)
            assert abs(frames[k][2] - float(d["src_t"])) <= 0.000501
            assert abs(frames[j][2] - float(d["tgt_t"])) <= 0.000501
            cands[a] = NS(
                source_key=k,
                target_key=j,
                source=src,
                z=z,
                cov=np.diag(sz**2),
                src_t=frames[k][2],
                tgt_t=frames[j][2],
                exact=False,
            )
            q[src].append(a)
        elif "[LOOP] retest dropped=" in r:
            pairs = ast.literal_eval(r.split("dropped=")[1])
            poss = [
                s
                for s in q
                if all(
                    (s, i, j) in q[s] and (s, i, j) not in inserted for i, j in pairs
                )
            ]
            assert len(poss) == 1, (r, poss)
            for i, j in pairs:
                q[poss[0]].remove((poss[0], i, j))
        elif "[LOOP] insert key=" in r:
            a = loopid(d)
            assert a in q[a[0]] and a not in inserted
            inserted.add(a)
            added[k].append(a)
        elif "[LOOP] pcm window=" in r:
            assert k not in windows and len(q["sonar"]) + len(q["camera"]) == int(
                d["window"]
            ), (r, k, q)
            assert len(added[k]) == int(d["inserted"])
            windows[k] = (
                list(q["sonar"]),
                list(q["camera"]),
                set(ready),
                int(d["clique"]),
            )
    assert set(windows) == {a[1] for a in cands}
    first_ready = min(ready_at, default=len(frames))
    for k, (_, _, state, _) in windows.items():
        assert ("camera" in state) == (k >= first_ready)
    return {a: v for a, v in cands.items() if a[0] == "camera"}, windows, first_ready
