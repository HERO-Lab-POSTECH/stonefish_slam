"""Compare two runs on every motion, key, pose, camera stage, insertion and score."""

import csv
import json
import sys
from pathlib import Path
import numpy as np


def insertion_log(prefix):
    k = -1
    for line in prefix.with_suffix(".log").read_text().splitlines():
        if line.startswith("[LOOP] key="):
            k = int(line.split("key=", 1)[1].split()[0])
        if line.startswith("[LOOP] insert key="):
            yield (k, line)


def verify(directory, before, after):
    def scores(label):
        with (directory / f"{label}_scores.csv").open() as f:
            return list(csv.DictReader(f))

    control = scores(before)
    assert control and control == scores(after)
    assert len(control) == len({row["tag"] for row in control})
    for row in control:
        tag = row["tag"]
        p, q = [directory / "out" / f"{tag}_{arm}" for arm in (before, after)]
        with np.load(p.with_suffix(".npz")) as a, np.load(q.with_suffix(".npz")) as b:
            for field in ("t", "before_loop", "final"):
                assert np.isfinite(a[field]).all()
                np.testing.assert_array_equal(a[field], b[field])
            n = len(a["t"])
        np.testing.assert_array_equal(
            np.load(p.with_suffix(".motion.npy")), np.load(q.with_suffix(".motion.npy"))
        )
        for suffix in (".json", ".events"):
            assert json.loads(p.with_suffix(suffix).read_text()) == json.loads(
                q.with_suffix(suffix).read_text()
            ), (tag, suffix)
        inserts = list(insertion_log(p))
        assert inserts == list(insertion_log(q)) and len(inserts) == int(
            row["inserted"]
        )
        print(tag, n, len(inserts), "identical")


if __name__ == "__main__":
    verify(Path(sys.argv[1]), *sys.argv[2:])
