#!/usr/bin/env python3
"""ROS entry point for the fixed sonar and stereo localization evaluation."""

from pathlib import Path

from stonefish_slam.core.slam import SLAMNode, main
from stonefish_slam.core.sonar_localization import (
    Settings,
)
from stonefish_slam.core.sonar_localization.camera_trace import ObservedLoops
from stonefish_slam.core.sonar_localization.graph import FrameUpdates


class Parameters:
    def __init__(self, node):
        self.node = node

    def __getitem__(self, key):
        return self.node.get_parameter(key).value


class SonarStereoNode(SLAMNode):
    # The registered state of `semantic.enable`. The object-detection entry point
    # (semantic_node.py) registers it on; every other condition below is shared.
    semantic_registered = False

    def _make_loop_closure(self):
        p = Parameters(self)
        return ObservedLoops(
            self.fg,
            self.localization,
            Settings.from_parameters(p),
            confidence=p["loop.confidence"],
            pcm_window=p["loop.pcm_window"],
            source_frames=p["loop.source_frames"],
            null_per_attempt=p["loop.null_per_attempt"],
            cov_scale=p["loop.covariance_scale"],
            dump_path=p["loop.dump_path"],
            log=self.get_logger().info,
        )

    def _finalize_node_config(self):
        super()._finalize_node_config()
        p = Parameters(self)
        if not (
            self.loop_closure is not None
            and self.camera_loop is not None
            and p["loop.camera.method"] == "stereo"
            and self.loop_try_interval == 1
            and self.floor_drop is not None
            and p["ssm.enable"]
            and self.ssm_sequential == "sonar_main"
            and self.fft_enable
            and self.camera_vo is None
            and self.fg.heading_bias is None
            and self._gyro is None
            and self.semantic_enable == self.semantic_registered
            and self.loop_closure.dump_path
        ):
            raise ValueError(
                "Expected the registered sonar, stereo, independent heading and dump configuration"
            )
        loops = self.loop_closure
        loops.source = self.camera_loop
        self.estimator = FrameUpdates(self.fg, loops)
        path = Path(loops.dump_path).with_suffix(".camera.jsonl")
        loops.trace_stream = path.open("x", buffering=1)
        self.get_logger().info(
            f"Sonar localization with auxiliary stereo, arrival log {path}"
        )

    def _localize_frame(self, frame):
        nav = frame.dr_pose
        obs = self.estimator.sonar.step(
            frame.image,
            frame.points,
            (nav.x(), nav.y(), nav.theta()),
            frame.altitude,
            *frame.sonar_attitude,
            frame.dr_pose3.z(),
        )
        frame.points = obs.loop_points
        self.estimator.commit(frame, obs, frame.altitude)

    def destroy_node(self):
        stream = getattr(self.loop_closure, "trace_stream", None)
        if stream is not None:
            stream.close()
        return super().destroy_node()


if __name__ == "__main__":
    main(node_type=SonarStereoNode)
