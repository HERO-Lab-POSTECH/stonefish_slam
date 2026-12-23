"""Exercise the actual node's frame update, with synthetic sonar and no image retrieval."""

import io
import pickle
from types import SimpleNamespace as NS

import cv2
import gtsam
import numpy as np
from builtin_interfaces.msg import Time

from check_camera_trace import validate
from graph_audit import AuditedGraph, xyz
from online_node import SonarStereoNode
from replay_settings import parameters, profile
from stonefish_slam.core.localization import Localization
from stonefish_slam.core.sonar_localization.graph import FrameUpdates
from stonefish_slam.core.types import Keyframe


class MissingImages:
    """Only the no-image case, without a model load or access to a recording."""

    null = ()
    top_k = 5
    alpha = 0.002

    def __init__(self, graph):
        self.graph = graph
        self.count = {"error": 0}
        self.seen = []

    def keyframe(self, k, t, alt, dr):
        assert self.graph.current_key == k + 1
        assert self.graph.keyframes[k].dr_pose is dr
        self.seen.append((k, t, alt))

    def sector(self, k):
        return None

    def ready(self):
        return False


def test_keyframe_commit_and_camera_dump(tmp_path):
    cv2.setNumThreads(1)
    p = parameters()
    p["loop.dump_path"] = str(tmp_path / "loop_dump.pkl")
    cfg, _ = profile()
    log = []
    fg = AuditedGraph(cfg)
    node = NS(
        fg=fg,
        localization=Localization(fg),
        get_parameter=lambda key: NS(value=p[key]),
        get_logger=lambda: NS(info=log.append),
    )
    loops = SonarStereoNode._make_loop_closure(node)
    assert cfg == loops.cfg
    loops.source = MissingImages(fg)
    loops.attach_camera(loops.source)
    loops.trace_stream = io.StringIO()

    def sig(s):
        return gtsam.noiseModel.Diagonal.Sigmas(np.array(s))

    fg.set_noise_models(sig(cfg.prior), sig(cfg.navigation), sig(cfg.sonar))
    node.estimator = FrameUpdates(fg, loops)
    rng = np.random.default_rng(42)
    image = rng.integers(0, 255, (cfg.bins, cfg.beams), dtype=np.uint8)
    points = rng.uniform([4.0, -3.0], [10.0, 3.0], (200, 2))
    causal = []
    for k in range(3):
        stamp = Time(sec=10 + k, nanosec=123456789)
        pose = gtsam.Pose3(
            gtsam.Rot3.Ypr(0.0, -0.02, 0.01), np.array([k * 0.1, 0.0, 1.5])
        )
        frame = Keyframe(True, stamp, pose)
        if k:
            prev = fg.keyframes[-1]
            frame.update(prev.pose.compose(prev.dr_pose.between(frame.dr_pose)))
        frame.points = points.copy()
        frame.labels = np.zeros(len(frame.points), np.uint8)
        frame.altitude = 4.0
        frame.image = image.copy()
        frame.sonar_attitude = (0.01, -0.02)
        log.append(f"[INSTR] drop t={(10 + k) * 10**9 + stamp.nanosec} h=4.0")
        SonarStereoNode._localize_frame(node, frame)
        assert np.isfinite(xyz(frame.pose)).all()
        assert fg.keyframes[-1] is frame
        causal.append(xyz(frame.pose))
    assert len(loops.source.seen) == len(fg.keyframes) == 3
    assert fg.matched + fg.fallback == 2
    assert validate(log, loops.trace_stream.getvalue().splitlines()) == (3, 0)
    with open(p["loop.dump_path"], "rb") as f:
        frames = []
        while True:
            try:
                r = pickle.load(f)
            except EOFError:
                break
            if r[0] == "keyframe":
                frames.append(r)
    assert [r[2] for r in frames] == [t for _, t, _ in loops.source.seen]
    np.testing.assert_array_equal(
        np.asarray([r[4] for r in frames]),
        np.asarray(causal),
    )
