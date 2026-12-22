#!/usr/bin/env python3
"""Timing-only entry point around the frozen location node. No score or sensor substitution."""

import json
import threading
import time
from pathlib import Path

from online_node import SonarStereoNode
from stonefish_slam.core.slam import _stamp_to_ns, main


class EventLog:
    def __init__(self, clock, file):
        self.clock = clock
        self.file = file
        self.lock = threading.Lock()

    def mark(self, event, stamp, **data):
        steady = time.monotonic_ns()
        wall = time.time_ns()
        now = self.clock.now().nanoseconds
        record = dict(
            event=event, ns=stamp, steady_ns=steady, wall_ns=wall, ros_ns=now, **data
        )
        with self.lock:
            self.file.write(json.dumps(record, separators=(",", ":")) + "\n")


class CameraInputTimes:
    def __init__(self, loops, timing):
        self.source = loops.source
        self.count = self.source.count
        self.graph = loops.fg
        self.timing = timing

    def keyframe(self, *args):
        stamp = _stamp_to_ns(self.graph.current_keyframe.time)
        self.timing.mark("camera_start", stamp)
        result = self.source.keyframe(*args)
        self.timing.mark("camera_input_done", stamp)
        return result


class TraceTimes:
    def __init__(self, loops, timing):
        self.file = loops.trace_stream
        self.graph = loops.fg
        self.timing = timing

    def write(self, data):
        self.timing.mark("candidates", _stamp_to_ns(self.graph.current_keyframe.time))
        return self.file.write(data)

    def close(self):
        self.file.close()


class OutputTimes:
    def _finalize_node_config(self):
        super()._finalize_node_config()
        loops = self.loop_closure
        path = Path(loops.dump_path).with_suffix(".timing.jsonl")
        self.timing = EventLog(self.get_clock(), path.open("x", buffering=1))
        loops.source = CameraInputTimes(loops, self.timing)
        loops.trace_stream = TraceTimes(loops, self.timing)

    def _sonar_callback(self, msg):
        self.timing.mark("receive", _stamp_to_ns(msg.header.stamp))
        return super()._sonar_callback(msg)

    def _paired(self, msg, pose, nav_msg):
        stamp = _stamp_to_ns(msg.header.stamp)
        # SonarNavPairer emits synchronously from its sole writer, before another sample can arrive.
        pairer = self.nav_pairer
        _, before, after, _ = pairer._poses.at(stamp)
        self.timing.mark(
            "paired",
            stamp,
            previous_ns=before[0],
            next_ns=after[0],
            held=after[0] - before[0] > pairer._max_gap_ns,
        )
        return super()._paired(msg, pose, nav_msg)

    def publish_trajectory(self):
        result = super().publish_trajectory()
        frame = self.fg.current_keyframe
        self.timing.mark(
            "published", _stamp_to_ns(frame.time), key=self.fg.current_key - 1
        )
        return result

    def destroy_node(self):
        timing = getattr(self, "timing", None)
        if timing is not None:
            timing.file.close()
        return super().destroy_node()


class TimedNode(OutputTimes, SonarStereoNode):
    pass


if __name__ == "__main__":
    main(node_type=TimedNode)
