"""Compare each recorded camera arrival directly with the source line and a truncated run."""

import json
import re
import sys
import tempfile
from pathlib import Path

import numpy as np
from arrival_log import arrivals, inputs_at
from camera_history import History


def check(root, tag):
    path = root / ("codex_wr2v" if tag.startswith("w") else "codex_seq4") / "runs" / tag
    frames, _, candidates, windows, ready = inputs_at(path)
    original = json.loads(
        (root / "codex_robust_loc" / "out" / f"{tag}_R89.json").read_text()
    )
    assert len(candidates) == original["cam"] and len(frames) == original["frames"]
    history = History(path, candidates, windows, ready, len(frames))
    seen = set()
    lines = []
    delayed = []
    k = -1
    with (path / "launch.log").open(errors="replace") as stream:
        for line in stream:
            if "[LOOP" not in line:
                continue
            d = dict(re.findall(r"(\w+)=([^\s]+)", line))
            if "[LOOPCAM] key=" in line or "[LOOP] key=" in line:
                assert k <= int(d["key"])
                k = int(d["key"])
            lines.append((k, line))
            if (
                "[LOOP] insert key=" in line
                and d["source"] == "camera"
                and k > int(d["key"])
                and k < len(frames) - 1
            ):
                delayed.append((int(d["key"]), k))
            if "[LOOPCAM] key=" not in line or d["stage"] not in (
                "verified",
                "deferred",
            ):
                continue
            a = ("camera", k, int(d["tgt"]))
            p = candidates[a]
            assert a not in seen and not p.exact
            seen.add(a)
            assert np.array_equal(p.z, list(map(float, d["z"].split(","))))
            sd = np.array(list(map(float, d["sz"].split(","))))
            assert np.array_equal(p.cov, np.diag(sd * sd))
    assert seen == set(candidates)
    end = max(delayed, key=lambda ij: ij[1] - ij[0])[1] if delayed else len(frames) // 2
    prefix = [s for i, s in lines if i < end]
    short, w, r = arrivals(prefix, frames[:end])
    with tempfile.TemporaryDirectory() as work:
        d = Path(work)
        (d / "launch.log").write_text("".join(prefix))
        h = History(d, short, w, r, end)
    assert w == {i: v for i, v in windows.items() if i < end}
    assert set(short) == {a for a in seen if a[1] < end}
    assert h.threshold == {i: v for i, v in history.threshold.items() if i < end}
    assert h.proof == {a: v for a, v in history.proof.items() if a[0] < end}
    for a, p in short.items():
        assert np.array_equal(p.z, candidates[a].z) and np.array_equal(
            p.cov, candidates[a].cov
        )
    print(tag, len(seen), len(delayed), end, len(short), len(h.proof), flush=True)
    return np.array([len(seen), len(delayed), len(short), len(h.proof)])


if __name__ == "__main__":
    root = Path(sys.argv[1])
    print("tag candidates delayed cutoff prefix_candidates prefix_retests")
    total = sum(check(root, tag) for tag in sys.argv[2:])
    print("all", *total)
