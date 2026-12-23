"""Offline driver only. No input from previous sonar runs."""

import csv
import json
import time
from pathlib import Path
from sys import argv
from types import SimpleNamespace as NS

import cv2
import gtsam
import numpy as np
from arrival_log import inputs_at
from camera_history import History
from graph_audit import AuditedGraph, xyz
from m4_offline import _Kf
from replay_settings import profile
from stonefish_slam.core.localization import Localization
from stonefish_slam.core.sonar_localization import LocalizationStream, SonarLoops


class RecordedLoops(SonarLoops):
    """Use recorded arrivals only. No overrides for sonar or graph selection."""

    def __init__(self, *args, history, candidates, **kwargs):
        super().__init__(*args, **kwargs)
        self.camera = history
        self._camera_records = dict(candidates)

    def _observe_camera(self, k):
        # Eligibility was determined before these candidates were logged.
        pass

    def _camera_attempt(self, k):
        arrivals = self.camera.arrivals[k]
        for a in arrivals:
            p = self._camera_records.pop(a)
            ctx = NS(i=k, j=p.target_key, src_t=p.src_t, tgt_t=p.tgt_t)
            self._queue(ctx, gtsam.Pose2(*p.z), p.cov, self.camera.inliers[a], "camera")
        return bool(arrivals)

    def _null_state(self, r):
        if r.source == "camera":
            return self.camera.test(self.fg.current_key - 1, r)
        return super()._null_state(r)


def run(tag, path, name, attitude_file):
    frames, _, candidates, windows, ready = inputs_at(path)
    prefix = Path("/out") / f"{tag}_{name}"
    if any(prefix.parent.glob(prefix.name + ".*")):
        raise FileExistsError(prefix)
    with attitude_file.open() as stream:
        angles = [r for r in csv.DictReader(stream) if r["tag"] == tag]
    elapsed = []
    print("start", tag, flush=True)
    assert len(frames) == len(angles) and all(int(r["passed"]) for r in angles)

    def sig(s):
        return gtsam.noiseModel.Diagonal.Sigmas(np.array(s))

    cfg, options = profile()
    fg = AuditedGraph(cfg)
    fg.set_noise_models(sig(cfg.prior), sig(cfg.navigation), sig(cfg.sonar))
    history = History(path, candidates, windows, ready, len(frames))
    poses = []
    with prefix.with_suffix(".log").open("w", buffering=1) as stream:
        loops = RecordedLoops(
            fg,
            Localization(fg),
            cfg,
            history=history,
            candidates=candidates,
            **options,
            log=lambda line: print(line, file=stream),
        )
        model = LocalizationStream(fg, loops, _Kf)
        for _, k, t, nav, _, pts, h, img in frames:
            assert k == len(poses)
            r = angles[k]
            ns = int(r["ns"])
            assert k == int(r["k"]) and t == ns // 10**9 + (ns % 10**9) * 1e-9
            attitude = [float(r[field]) for field in ["roll", "pitch", "z"]]
            start = time.perf_counter()
            result = model.step(t, nav, pts, img, h, *attitude)
            elapsed.append(time.perf_counter() - start)
            poses.append(xyz(result))
            assert not loops.counters["error"] and not loops.counters["insert_failed"]
    assert not loops._camera_records
    np.savez(
        prefix.with_suffix(".npz"),
        t=[f[2] for f in frames],
        elapsed=elapsed,
        before_loop=poses,
        final=[xyz(p.pose) for p in fg.keyframes],
    )
    prefix.with_suffix(".events").write_text(json.dumps(sorted(set(loops.events))))
    np.save(prefix.with_suffix(".motion.npy"), fg.measurements)
    counts = {"queued": len(candidates)}
    for name in ("tested", "supported", "positive", "inserted"):
        counts[name] = len({(i, j) for _, i, j, stage in loops.events if stage == name})
    assert counts["inserted"] == loops.counters["cam_inserted"]
    summary = dict(
        verified_auxiliary=fg.matched,
        counts=counts,
        audit=history.counts(),
        tag=tag,
        frames=len(frames),
        cam=len(candidates),
        exact_cam=sum(p.exact for p in candidates.values()),
        inserted=loops.counters["inserted"],
        counters=loops.counters,
    )
    prefix.with_suffix(".json").write_text(json.dumps(summary, indent=2))
    print(
        tag,
        len(poses),
        "sonar",
        fg.matched,
        "nav fallback",
        fg.fallback,
        "inserted",
        loops.counters["inserted"],
        history.counts(),
    )


if __name__ == "__main__":
    cv2.setNumThreads(1)
    name, attitude, *paths = argv[1:]
    if not paths or not name.isalnum():
        raise ValueError(
            "Expected output label, timestamped attitudes and run directories"
        )
    for item in paths:
        tag, path = item.split("=", 1)
        if not tag.isalnum():
            raise ValueError(tag)
        run(tag, Path(path), name, Path(attitude))
