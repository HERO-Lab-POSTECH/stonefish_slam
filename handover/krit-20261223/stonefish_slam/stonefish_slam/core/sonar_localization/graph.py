"""Commit sequential estimates before seeking loop closures."""

import gtsam

from .frontend import SonarFrontend


class FrameUpdates:
    """Estimate poses sequentially, keeping the pre-loop pose for causal scoring."""

    def __init__(self, graph, loops):
        self.graph = graph
        self.loops = loops
        self.cfg = loops.cfg
        self.sonar = SonarFrontend(self.cfg)
        self.loops.features = []
        self.nav_model = gtsam.noiseModel.Diagonal.Precisions(self.cfg.nav_precision)

    def commit(self, frame, obs, drop):
        """Insert a prepared keyframe, retaining its original timestamp and vehicle state."""
        graph = self.graph
        k = len(graph.keyframes)
        if k == 0:
            graph.add_prior_factor(frame)
        else:
            matched = obs.sonar is not None
            if matched:
                graph.add_icp_factor(
                    k, k - 1, gtsam.Pose2(*obs.sonar), None, insert_value=True
                )
            graph.add_odometry_factor(frame, self.nav_model, insert_value=not matched)
            graph.add_heading_factor(frame, self.cfg.heading, self.nav_model)
        if graph.update_graph(frame) is False:
            raise RuntimeError("Sequential graph update failed")
        causal = frame.pose
        self.loops.features.append(obs.loop_features)
        if self.loops.on_keyframe(attempt=True, altitude=drop):
            if graph.update_graph() is False:
                raise RuntimeError("Loop graph update failed")
        return causal


class LocalizationStream(FrameUpdates):
    """Construct the same graph updates from recorded frame measurements."""

    def __init__(self, graph, loops, keyframe_factory):
        super().__init__(graph, loops)
        self.keyframe = keyframe_factory

    def step(self, time, nav, points, image, drop, roll, pitch, depth):
        graph = self.graph
        k = len(graph.keyframes)
        dr = gtsam.Pose2(*nav)
        pose = dr
        if k:
            prev = graph.keyframes[-1]
            pose = prev.pose.compose(prev.dr_pose.between(dr))
        obs = self.sonar.step(image, points, nav, drop, roll, pitch, depth)
        frame = self.keyframe(time, dr, pose, obs.loop_points)
        frame.image = image
        return self.commit(frame, obs, drop)
