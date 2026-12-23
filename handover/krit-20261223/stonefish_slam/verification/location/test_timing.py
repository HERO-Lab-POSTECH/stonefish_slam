import io
import json
from types import SimpleNamespace as NS

import gtsam
import pytest
from builtin_interfaces.msg import Time
from check_timing import aligned
from stonefish_slam.core.lignav import SonarNavPairer
from timed_node import OutputTimes, EventLog, CameraInputTimes, TraceTimes


class Source:
    count = {}

    def keyframe(self, *args):
        self.args = args
        return self


class Base:
    def _sonar_callback(self, msg):
        self.nav_pairer.add_sonar(1000000000, msg)
        return msg

    def _paired(self, msg, pose, nav):
        self.received = (msg, pose, nav)

    def publish_trajectory(self):
        self.sent = True
        return "published"


class Harness(OutputTimes, Base):
    pass


def test_exposure_to_publish():
    h = Harness()
    clock = NS(now=lambda: NS(nanoseconds=1265000000))
    h.timing = EventLog(clock, io.StringIO())
    h.nav_pairer = SonarNavPairer(h._paired, 0.25)
    stamp = Time(sec=1, nanosec=0)
    h.fg = NS(current_keyframe=NS(time=stamp), current_key=1)
    msg = NS(header=NS(stamp=stamp))
    h.nav_pairer.add_nav(940000000, gtsam.Pose3(), "prev")
    assert h._sonar_callback(msg) is msg and not hasattr(h, "received")
    h.nav_pairer.add_nav(1100000000, gtsam.Pose3(), "next")
    assert h.received[0] is msg and h.received[2] == "prev"
    old = Source()
    trace = io.StringIO()
    loops = NS(source=old, fg=h.fg, trace_stream=trace)
    camera = CameraInputTimes(loops, h.timing)
    assert camera.keyframe(1, 2, 3) is old and old.args == (1, 2, 3)
    line = json.dumps(dict(key=0, ns=10**9))
    assert TraceTimes(loops, h.timing).write(line) == len(line)
    assert trace.getvalue() == line
    assert h.publish_trajectory() == "published" and h.sent
    lines = h.timing.file.getvalue().splitlines()
    (row,) = aligned(lines, [line])
    assert (
        row["nav_lookahead_ms"] == 100 and row["ros_age_ms"] == 265 and not row["held"]
    )
    assert (
        row["arrival_to_publish_ms"]
        >= row["camera_through_candidates_ms"]
        >= row["camera_input_ms"]
        >= 0
    )
    for bad in [lines[:-1], lines + [lines[-1]], lines[::-1]]:
        with pytest.raises(ValueError):
            list(aligned(bad, [line]))
    with pytest.raises(ValueError):
        list(aligned(lines, []))
