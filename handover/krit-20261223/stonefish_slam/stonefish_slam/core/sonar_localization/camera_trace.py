"""Read-only sidecar for camera retests with a fixed sequence of candidate arrivals."""

import json
from .loops import SonarLoops


def snapshot(key, camera, queue):
    """After the camera attempt, before a possible PCM run, even with zero arrivals."""
    if queue.maxlen is not None and camera.top_k > queue.maxlen:
        raise ValueError("Camera arrivals could exceed queue capacity")
    ready = bool(camera.ready())
    critical = int(camera.critical()) if ready else None
    if ready and critical < 0:
        raise ValueError("Ready camera with insufficient null draws")
    return dict(
        key=int(key),
        draws=len(camera.null),
        alpha=float(camera.alpha),
        critical=critical,
        arrivals=[
            dict(
                target=int(r.target_key),
                inliers=int(r.ov),
                pose=r.estimated_transform.matrix().tolist(),
                covariance=r.cov.tolist(),
            )
            for r in queue
            if r.source_key == key
        ],
    )


def encode(row):
    return json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n"


def read(lines, expected_count):
    """Require a count from the independent key log to detect silent tail loss."""
    count = 0
    for line in lines:
        row = json.loads(line)
        if row["key"] != count or count >= expected_count:
            raise ValueError(f"Expected camera record {count}, got {row['key']}")
        count += 1
        yield row
    if count != expected_count:
        raise ValueError(f"Got {count} camera records, expected {expected_count}")


def verdict(row, n):
    threshold = row["critical"]
    return None if threshold is None else n >= threshold


class ObservedLoops(SonarLoops):
    """Record every arrival before retesting, even when no new candidate is queued."""

    def _camera_attempt(self, i):
        queued = super()._camera_attempt(i)
        row = snapshot(i, self.camera, self.cam_queue)
        stamp = self.fg.keyframes[i].time
        row["ns"] = stamp.sec * 10**9 + stamp.nanosec
        self.trace_stream.write(encode(row))
        self.recorded = i
        return queued

    def on_keyframe(self, attempt, altitude):
        i = self.fg.current_key - 1
        frame = self.fg.keyframes[i]
        t = frame.time.sec + frame.time.nanosec * 1e-9
        self.source.keyframe(i, t, altitude, frame.dr_pose)
        self.recorded = None
        changed = super().on_keyframe(attempt, altitude)
        # The loop boundary logs and absorbs exceptions. A missing record invalidates this run.
        if (
            self.recorded != i
            or self.source.count["error"]
            or any(self.counters[k] for k in ("error", "insert_failed", "dump_error"))
        ):
            raise RuntimeError(f"Incomplete observation at key {i}")
        return changed
