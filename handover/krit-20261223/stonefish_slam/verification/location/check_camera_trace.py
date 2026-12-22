"""Check arrival records against the independently logged keyframe and camera events."""

import re
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

from stonefish_slam.core.sonar_localization.camera_trace import read


def validate(lines, trace):
    stamps = []
    attempts = {}
    candidates = defaultdict(list)
    thresholds = {}
    for line in lines:
        if "[INSTR] drop t=" in line:
            stamps.append(int(line.split("drop t=", 1)[1].split()[0]))
        if "[LOOPCAM] key=" not in line:
            continue
        d = dict(re.findall(r"(\w+)=([^\s]+)", line))
        k = int(d["key"])
        if "crit" in d:
            assert thresholds.setdefault(k, int(d["crit"])) == int(d["crit"])
        if d["stage"] == "time":
            assert k not in attempts
            attempts[k] = int(d["null"])
        if d["stage"] in ("verified", "deferred"):
            candidates[k].append(d)
    assert stamps and stamps == sorted(set(stamps))
    assert list(attempts) == list(range(len(stamps)))
    assert set(candidates).issubset(attempts) and set(thresholds).issubset(attempts)
    pairs = 0
    for row in read(trace, len(stamps)):
        k = row["key"]
        assert row["ns"] == stamps[k] and row["draws"] == attempts[k]
        if k in thresholds:
            assert thresholds[k] == row["critical"]
        logged = candidates[k]
        assert len(logged) == len(row["arrivals"])
        for a, d in zip(row["arrivals"], logged):
            assert a["target"] == int(d["tgt"]) and a["inliers"] == int(d["inl"])
            assert (row["critical"] is None) == (d["stage"] == "deferred")
            T = np.asarray(a["pose"])
            R = np.asarray(a["covariance"])
            assert T.shape == R.shape == (3, 3) and np.isfinite([T, R]).all()
            np.testing.assert_allclose(R, R.T, rtol=1e-12, atol=1e-12)
            np.linalg.cholesky(R)
            z = (T[0, 2], T[1, 2], np.arctan2(T[1, 0], T[0, 0]))
            for values, field in ((z, "z"), (np.sqrt(np.diag(R)), "sz")):
                assert (
                    ",".join(f"{x:.{places}f}" for x, places in zip(values, (3, 3, 4)))
                    == d[field]
                )
            pairs += 1
    return len(stamps), pairs


if __name__ == "__main__":
    for name in sys.argv[1:]:
        p = Path(name)
        with (
            (p / "launch.log").open(errors="replace") as log,
            (p / "loop_dump.camera.jsonl").open() as trace,
        ):
            print(p.name, *validate(log, trace))
