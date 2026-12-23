"""Exercise the online loop callback with exact, correlated synthetic measurements."""

import io
from types import SimpleNamespace as NS
import gtsam
import numpy as np
import pytest
from check_camera_trace import validate
from stonefish_slam.core.sonar_localization.camera_trace import ObservedLoops, read


class Camera:
    top_k = 5
    alpha = 0.002
    null = []
    count = {"error": 0}
    z = gtsam.Pose2(0.123456789, -0.078912345, 0.000123456789)
    cov = np.array([[1.23, 0.043, 0.005], [0.043, 2.0, 0.001], [0.005, 0.001, 0.05]])

    def keyframe(self, k, t, h, dr):
        self.k = k

    def ready(self):
        return self.k != 0

    def critical(self):
        return 17 + self.k

    def p_value(self, n):
        return 0.001

    def significant(self, n):
        return n >= self.critical()

    def add_null(self, k, keys):
        return 0

    def retrieve(self, k, keys):
        return keys

    def measure(self, i, j):
        return self.z, self.cov, 37


class Probe(ObservedLoops):
    def observe(self, h):
        pass

    def select_candidate(self, i):
        return None

    def camera_candidates(self, i):
        return ([0], [1.0], [np.eye(3)]) if i == 1 else None

    def _ctx(self, i, j, eov, cov):
        return NS(
            i=i,
            j=j,
            src_t=float(i),
            tgt_t=float(j),
            prior=gtsam.Pose2(),
            cov_rel=cov,
            head=f"key={i} tgt={j}",
            pr="",
        )

    def _pcm_and_insert(self):
        # Destroy the live queue to make post-selection logging detectable.
        self.cam_queue.clear()
        return False


def model():
    fg = NS(keyframes=[], current_key=0)
    cfg = NS(
        loop_geometry=dict(
            horizontal_fov=np.radians(130),
            vertical_fov=np.radians(20),
            tilt=np.radians(30),
            range_min=0.5,
            range_max=40.0,
        )
    )
    log = []
    obj = Probe(fg, NS(), cfg, camera=Camera(), log=log.append)
    obj.lines = log
    obj.source = obj.camera
    obj.trace_stream = io.StringIO()
    return obj


def tick(loops, attempt=True):
    i = loops.fg.current_key
    loops.fg.keyframes.append(
        NS(time=NS(sec=i, nanosec=123456789), dr_pose=gtsam.Pose2())
    )
    loops.fg.current_key += 1
    loops.log(f"[INSTR] drop t={i * 10**9 + 123456789} h=4.0")
    return loops.on_keyframe(attempt, 4.0)


def test_trace_before_retest():
    loops = model()
    for _ in range(3):
        assert not tick(loops)
    lines = loops.trace_stream.getvalue().splitlines()
    assert validate(loops.lines, lines) == (3, 1)
    with pytest.raises(AssertionError):
        validate(loops.lines, [s.replace('"target":0', '"target":1') for s in lines])
    records = list(read(lines, 3))
    assert [r["ns"] for r in records] == [123456789, 1123456789, 2123456789]
    assert [r["critical"] for r in records] == [None, 18, 19]
    assert [len(r["arrivals"]) for r in records] == [0, 1, 0]
    assert not loops.cam_queue
    a = records[1]["arrivals"][0]
    assert a["target"] == 0 and a["inliers"] == 37
    np.testing.assert_array_equal(a["pose"], Camera.z.matrix())
    np.testing.assert_array_equal(a["covariance"], Camera.cov)
    with pytest.raises(ValueError):
        list(read(lines[:-1], 3))


def test_incomplete_attempt_is_visible():
    loops = model()
    tick(loops)
    with pytest.raises(RuntimeError, match="Incomplete observation"):
        tick(loops, False)
    loops = model()
    tick(loops)
    loops.camera.critical = lambda: -1
    with pytest.raises(RuntimeError, match="Incomplete observation"):
        tick(loops)
    assert loops.counters["error"] == 1
