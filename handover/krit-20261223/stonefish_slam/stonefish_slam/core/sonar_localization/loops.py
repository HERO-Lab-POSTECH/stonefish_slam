"""Geometric loop verification, independent sonar support and conditional stereo selection."""

from collections import defaultdict

import gtsam
import numpy as np
from stonefish_slam.core.loop_closure import (
    LoopClosure,
    mahalanobis2,
    overlap_fn,
    pcm_error,
    pcm_error_cov,
)

from .matching import associate
from .prediction import scorer
from .registration import p_value, register


def log_ratio(error, prior, measurement, cutoff):
    """Log Gaussian density divided by one clutter event per prior ellipsoid."""
    cov = prior + measurement
    signs, logs = np.linalg.slogdet(np.stack([prior, cov]))
    if not np.all(signs > 0):
        raise ValueError("non-positive determinant")
    log_volume = np.log(4 * np.pi / 3) + 1.5 * np.log(cutoff) + 0.5 * logs[0]
    return log_volume - 0.5 * (
        mahalanobis2(error, cov) + logs[1] + 3 * np.log(2 * np.pi)
    )


class SonarLoops(LoopClosure):
    """GMM registration and a permutation test of weighted geometric information."""

    statistic = staticmethod(p_value)

    def register(self, source, target, tree, f, mu, cov):
        x, status = register(source, target, tree, self.rho, mu)
        self.log(f"[GMM] key={self.fg.current_key - 1} status={status}")
        return x, f(x)

    def __init__(self, fg, localization, cfg, **kwargs):
        self.cfg = cfg
        super().__init__(fg, localization, cfg.loop_geometry, **kwargs)
        self.events = []

    def record(self, win, keys, stage):
        for k in keys:
            r = win[k]
            if r.source == "camera" and not r.inserted:
                self.events.append(
                    (self.fg.current_key - 1, r.source_key, r.target_key, stage)
                )

    def evidence(self, r, error, prior):
        return log_ratio(error, prior, r.cov, self.chi2_3)

    def _sonar_candidate(self, ctx, unseen):
        i, j = ctx.i, ctx.j
        source = self.cloud(i, range(i - self.source_frames + 1, i + 1))
        target, tree = self._target(j)
        if min(len(source), len(target)) < 3:
            self.counters["few_points"] += 1
            return False
        f = overlap_fn(source, target, self.rho, tree)
        mu = np.array([ctx.prior.x(), ctx.prior.y(), ctx.prior.theta()])
        x, ov = self.register(source, target, tree, f, mu, ctx.cov_search)
        obs = associate(
            self.features[i],
            [(self.features[j], (0.0, 0.0, 0.0))],
            *self.cfg.resolution,
        )
        p = (
            1.0
            if obs is None
            else self.statistic(*obs[:2], x, self.rho, self.null.maxlen, i * 100003 + j)
        )
        line = f"[LOOP] {ctx.head} p={p:.6f} ov={ov:.4f} z={x[0]:.3f},{x[1]:.3f},{x[2]:.4f}"
        if p > 1 - self.confidence:
            self.counters["no_structure"] += 1
            self.log(line + " stage=no_structure")
            return False
        z = gtsam.Pose2(*x)
        cov = self.peak_cov(f, x, source, ctx.cov_rel)
        d2, ok = self._gate(ctx, z, cov)
        if not ok:
            self.counters["gate_reject"] += 1
            self.log(line + f" stage=gate_reject d2={d2}")
            return False
        self.counters["verified"] += 1
        self.log(line + f" stage=verified d2={d2}")
        # A fixed pair-specific null has no warmup or time-varying retests.
        self._queue(ctx, z, cov, None, "sonar")
        return True

    def run_pcm(self):
        assert not self._guarded()
        self.counters["pcm_runs"] += 1
        self._pcm_ranked = []
        win = self.window()
        ids = [k for k, r in enumerate(win) if self.tested(r)]
        self.record(win, ids, "tested")
        if not ids:
            return [], 0
        path = self._path_cov_fn()
        graph = defaultdict(list)
        weights = {}
        for pos, i in enumerate(ids):
            a = win[i]
            pred, prior = path(a.target_key, a.source_key)
            err = gtsam.Pose2.Logmap(pred.between(a.estimated_transform))
            weights[i] = 0.0 if a.inserted else self.evidence(a, err, prior)
            for j in ids[pos + 1 :]:
                b = win[j]
                pt, ct = path(b.target_key, a.target_key)
                ps, cs = path(a.source_key, b.source_key)
                err, E = pcm_error(a.estimated_transform, b.estimated_transform, pt, ps)
                cov = pcm_error_cov(E, a.estimated_transform, ps, a.cov, b.cov, ct, cs)
                if mahalanobis2(err, cov) <= self.chi2_3:
                    graph[i].append(j)
                    graph[j].append(i)
        best, chosen = (0.0, 0.0), []
        if graph and len(ids) >= self.min_pcm:
            select = scorer(self, win, weights, path)
            for clique in self.fg.find_cliques(graph):
                score, subset = select(clique)
                if np.isfinite(score[0]):
                    self.record(win, clique, "supported")
                    if score[0] >= 0:
                        self.record(win, subset, "positive")
                if score > best or (score == best and len(subset) > len(chosen)):
                    best, chosen = score, subset
        votes = self.independent_count([win[k] for k in chosen])
        assert not chosen or votes >= self.min_pcm
        self.record(win, chosen, "inserted")
        return chosen, votes
