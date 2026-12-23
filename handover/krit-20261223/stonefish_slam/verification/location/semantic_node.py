#!/usr/bin/env python3
"""ROS entry point for the fixed localization evaluation with object detections in the graph.

The same registered configuration as `online_node.SonarStereoNode`, except that
`semantic.enable` must be on and the detections must enter the pose graph as landmark
factors (`semantic.landmark.enable`). A run with detections off uses `timed_node.py`.
"""

from online_node import SonarStereoNode
from stonefish_slam.core.slam import main
from timed_node import OutputTimes


class SemanticStereoNode(SonarStereoNode):
    semantic_registered = True

    def _finalize_node_config(self):
        super()._finalize_node_config()
        if not self.landmark_enable:
            raise ValueError("Expected detections to enter the graph (semantic.landmark.enable)")
        self.get_logger().info(
            "Sonar localization with object-detection landmark factors: "
            f"assoc_radius={self.fg.landmark_assoc_radius} "
            f"sigmas={self.fg.landmark_sigmas.tolist()} robust_c={self.fg.robust_landmark_c}"
        )

    def _process_keyframe(self, *args, **kwargs):
        """After every keyframe: the detection counters, as a time series in the log.

        This entry point never reaches the product node's `_log_instrumentation` (that is
        called from the product's own scan matching), so without this line the counters of
        a run would only appear when a detection happens to arrive late.
        """
        result = super()._process_keyframe(*args, **kwargs)
        self.get_logger().info(
            "[INSTR] semantic " + " ".join(f"{k}={v}" for k, v in self.semantic_instr.items())
            + f" pending={len(self.pending_semantic)}"
        )
        return result


class TimedSemanticNode(OutputTimes, SemanticStereoNode):
    pass


if __name__ == "__main__":
    main(node_type=TimedSemanticNode)
