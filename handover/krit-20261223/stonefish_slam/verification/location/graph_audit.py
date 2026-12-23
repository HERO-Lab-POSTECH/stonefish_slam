"""Independent checks on the factors about to be added for each keyframe."""

import numpy as np
from gtsam.symbol_shorthand import X
from stonefish_slam.core.factor_graph import FactorGraph


def xyz(p):
    return p.x(), p.y(), p.theta()


class AuditedGraph(FactorGraph):
    def __init__(self, cfg):
        super().__init__()
        self.matched = 0
        self.fallback = 0
        self.measurements = []
        self.cfg = cfg

    def update_graph(self, keyframe=None):
        k = len(self.keyframes)
        if k and keyframe is not None:
            graph = self.graph
            assert graph.size() in (2, 3)

            def check(idx, keys, precision):
                f = graph.at(idx)
                assert list(f.keys()) == keys
                np.testing.assert_allclose(
                    f.noiseModel().information(), np.diag(precision), atol=1.0e-10
                )
                return f

            if graph.size() == 3:
                m = check(0, [X(k - 1), X(k)], [1.0 / v**2 for v in self.cfg.sonar])
                self.measurements.append(xyz(m.measured()))
                self.matched += 1
            else:
                self.fallback += 1
                self.measurements.append([np.nan] * 3)
            f = check(graph.size() - 2, [X(k - 1), X(k)], self.cfg.nav_precision)
            nav = self.keyframes[-1].dr_pose.between(keyframe.dr_pose)
            np.testing.assert_allclose(xyz(f.measured()), xyz(nav), atol=1.0e-10)
            check(graph.size() - 1, [X(k)], [0.0, 0.0, 1 / self.cfg.heading**2])
        return super().update_graph(keyframe)
