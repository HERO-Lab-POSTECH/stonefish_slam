"""Score each camera candidate under the same primary sonar hypothesis."""

from functools import lru_cache

import gtsam
import numpy as np
from gtsam.symbol_shorthand import X
from stonefish_slam.core.loop_closure import se2_adjoint

from .selection import cached_select


def condition(e, P, cross, S, residual):
    K = np.linalg.solve(S, cross.T).T
    C = P - K @ cross.T
    return e - K @ residual, 0.5 * (C + C.T)


def greedy(keys, selected, predict, identity):
    remaining = tuple(sorted(keys, key=identity))
    used = ()
    total = 0.0
    while remaining:
        values = [predict(k, selected + used) for k in remaining]
        best = int(np.argmax(values))
        if values[best] <= 0.0:
            break
        used += (remaining[best],)
        total += values[best]
        remaining = remaining[:best] + remaining[best + 1 :]
    return total, list(used)


def scorer(model, win, weights, path):
    primary = cached_select(
        win, weights, model.independent_count, model.min_pcm, model.source_frames
    )
    jm = model._pcm_jm
    assert jm is not None

    @lru_cache(None)
    def item(k):
        r = win[k]
        a, b = r.target_key, r.source_key
        T, P = path(a, b)
        e = gtsam.Pose2.Logmap(T.between(r.estimated_transform))
        return a, b, -se2_adjoint(T.inverse()), e, P

    @lru_cache(None)
    def cov(i, j):
        return jm.at(X(i), X(j))

    @lru_cache(None)
    def block(i, j):
        a, b, H, _, P = item(i)
        c, d, G, _, _ = item(j)
        v = (H @ cov(a, c) + cov(b, c)) @ G.T + H @ cov(a, d) + cov(b, d)
        if i == j:
            np.testing.assert_allclose(v, P, rtol=1.0e-8, atol=1.0e-10)
            return P
        return v

    @lru_cache(None)
    def joint(sonar):
        S = np.block(
            [
                [block(i, j) + win[i].cov if i == j else block(i, j) for j in sonar]
                for i in sonar
            ]
        )
        residual = np.concatenate([item(k)[3] for k in sonar])
        return 0.5 * (S + S.T), residual

    @lru_cache(None)
    def camera(k, sonar):
        if not sonar:
            return weights[k]
        e = item(k)[3]
        P = block(k, k)
        cross = np.hstack([block(k, j) for j in sonar])
        ec, Pc = condition(e, P, cross, *joint(sonar))
        r = win[k]
        value = model.evidence(r, ec, Pc)
        model.log(
            f"[COND] key={model.fg.current_key - 1} i={r.source_key} j={r.target_key} conditioned={','.join(str(win[t].source_key) for t in sonar)} old={weights[k]:.9g} new={value:.9g}"
        )
        return value

    def score(clique):
        (value, _), picked = primary([k for k in clique if win[k].source == "sonar"])
        if not np.isfinite(value) or value < 0:
            return (value, 0.0), picked
        new = tuple(k for k in picked if not win[k].inserted)
        keys = [k for k in clique if win[k].source == "camera" and not win[k].inserted]

        def identity(k):
            return win[k].source_key, win[k].target_key

        bonus, included = greedy(keys, new, camera, identity)
        return (value, bonus), picked + included

    return score
