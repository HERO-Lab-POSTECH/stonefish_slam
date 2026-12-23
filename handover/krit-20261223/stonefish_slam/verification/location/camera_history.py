"""Restore the camera retest from the causal data available at each PCM attempt."""

from collections import defaultdict, deque

import re


def key(item):
    return ("camera", item.source_key, item.target_key)


class History:
    def __init__(self, path, candidates, windows, first_ready, frame_count):
        self.arrivals = defaultdict(list)
        self.inliers = {}
        self.threshold = {}
        self.proof = {}
        self.unknown = set()
        self.failed = set()
        self.retested = set()
        self.ready = first_ready
        self.old_inserts = defaultdict(list)
        critical = {}
        pool = {}
        current = None
        for line in (path / "launch.log").read_text(errors="replace").splitlines():
            if "[LOOP" not in line:
                continue
            d = dict(re.findall(r"(\w+)=([^\s]+)", line))
            if "[LOOPCAM] key=" in line or "[LOOP] key=" in line:
                current = int(d["key"])
            if "[LOOPCAM] key=" in line:
                if "crit" in d:
                    assert critical.setdefault(current, int(d["crit"])) == int(
                        d["crit"]
                    )
                if d.get("stage") == "time":
                    pool[current] = int(d["null"])
                if d.get("stage") in ("verified", "deferred"):
                    a = ("camera", current, int(d["tgt"]))
                    self.arrivals[current].append(a)
                    self.inliers[a] = int(d["inl"])
            elif "[LOOP] insert key=" in line and d["source"] == "camera":
                self.old_inserts[current].append(
                    ("camera", int(d["key"]), int(d["tgt"]))
                )
        assert set(self.inliers) == set(candidates)
        assert sorted(pool) == list(range(frame_count))
        # During these short runs the 4990-element rolling null never evicts.
        assert max(pool.values()) < 4990
        assert (
            min((k for k, n in pool.items() if n >= 499), default=frame_count)
            == first_ready
        )
        known = {}
        original = deque(maxlen=20)
        inserted = set()
        snapshots = 0
        for k in range(frame_count):
            n = pool[k]
            if k in critical:
                assert known.setdefault(n, critical[k]) == critical[k]
            if n in known:
                self.threshold[k] = known[n]
            original.extend(self.arrivals[k])
            if k not in windows:
                continue
            expected = windows[k][1]
            if k >= first_ready:
                # A retest was run on every original, not-yet-inserted queue member.
                for a in original:
                    if a not in inserted:
                        self.proof[k, a] = a in expected
                original = deque(
                    (
                        a
                        for a in original
                        if a in inserted or self.verdict(k, a) is True
                    ),
                    maxlen=20,
                )
            assert list(original) == expected, (k, original, expected)
            assert all(a in original for a in self.old_inserts[k])
            inserted.update(self.old_inserts[k])
            snapshots += 1
        self.snapshots = snapshots

    def verdict(self, k, a):
        if k < self.ready:
            return None
        if k in self.threshold:
            return self.inliers[a] >= self.threshold[k]
        return self.proof.get((k, a))

    def test(self, k, r):
        a = key(r)
        ok = self.verdict(k, a)
        if not r.inserted and k >= self.ready:
            if ok is None:
                self.unknown.add((k, a))
            else:
                self.retested.add((k, a))
                if not ok:
                    self.failed.add((k, a))
        return ok is not None, ok is True

    def counts(self):
        def unique(s):
            return len({a for k, a in s})

        return dict(
            original_windows=self.snapshots,
            known_checks=len(self.retested),
            unknown_checks=len(self.unknown),
            unknown_pairs=unique(self.unknown),
            rejected_pairs=unique(self.failed),
        )
