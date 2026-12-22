"""Conditional determinant for overlapping sonar scan windows."""

from functools import lru_cache

import numpy as np


def scans(r, width):
    half = width // 2
    return (
        set(range(max(0, r.source_key - width + 1), r.source_key + 1)),
        set(range(max(0, r.target_key - half), r.target_key + half + 1)),
    )


def conditional(win, width):
    ids = [k for k, r in enumerate(win) if r.source == "sonar"]
    frames = {k: scans(win[k], width) for k in ids}
    cols = sorted(set().union(*(a | b for a, b in frames.values())))
    X = np.zeros((len(win), len(cols)))
    for k, (a, b) in frames.items():
        X[k] = [(j in a) - (j in b) for j in cols]
        X[k] /= np.linalg.norm(X[k])
    old = [k for k in ids if win[k].inserted]
    if old:
        B = X[old]
        X -= X @ np.linalg.pinv(B) @ B
    return X @ X.T


def optimum(clique, win, weights, independent_count, minimum, K):
    ordered = sorted(
        (k for k in clique if win[k].source == "sonar"), key=lambda k: win[k].source_key
    )
    camera = sorted(k for k in clique if win[k].source == "camera" and weights[k] > 0)
    best = (-np.inf, ())
    # An earlier overlapping witness can block later disjoint windows.
    eps = len(win) * np.finfo(float).eps

    @lru_cache(None)
    def extends(witnesses, k):
        return independent_count([win[v] for v in witnesses + (k,)]) > len(witnesses)

    @lru_cache(None)
    def feasible(keys, witnesses):
        if len(witnesses) >= minimum:
            return True
        if len(keys) + len(witnesses) < minimum:
            return False
        for pos, k in enumerate(keys):
            if extends(witnesses, k) and feasible(
                tuple(keys[pos + 1 :]), witnesses + (k,)
            ):
                return True
        return False

    def search(keys, G, witnesses, selected, score):
        nonlocal best
        need = minimum - len(witnesses)
        if need <= 0 and (
            score > best[0] or (score == best[0] and len(selected) > len(best[1]))
        ):
            best = score, selected
        if not keys or len(keys) < need or not feasible(tuple(keys), witnesses):
            return
        gains = []
        for k, pivot in zip(keys, np.diag(G)):
            if win[k].inserted:
                gains.append(0.0)
            else:
                gains.append(
                    weights[k] + np.log(min(1.0, pivot)) if pivot > eps else -np.inf
                )
        if score + sum(max(0.0, x) for x in gains) < best[0]:
            return
        k, rest = keys[0], keys[1:]
        tail = G[1:, 1:]
        if np.isfinite(gains[0]):
            witnesses2 = witnesses
            if need > 0 and extends(witnesses, k):
                witnesses2 = witnesses + (k,)
            reduced = (
                tail
                if win[k].inserted
                else tail - np.outer(G[1:, 0], G[0, 1:]) / G[0, 0]
            )
            search(rest, reduced, witnesses2, selected + (k,), score + gains[0])
        if not win[k].inserted or need > 0:
            search(rest, tail, witnesses, selected, score)

    search(ordered, K[np.ix_(ordered, ordered)], (), (), 0.0)
    return (best[0], sum(weights[k] for k in camera)), list(best[1]) + camera


def cached_select(win, weights, count, minimum, width):
    K = conditional(win, width)

    @lru_cache(None)
    def choose(sonar):
        return optimum(sonar, win, weights, count, minimum, K)

    def select(clique):
        ids = tuple(
            sorted(
                (k for k in clique if win[k].source == "sonar"),
                key=lambda k: win[k].source_key,
            )
        )
        (score, _), picked = choose(ids)
        cameras = sorted(
            k for k in clique if win[k].source == "camera" and weights[k] > 0
        )
        return (score, sum(weights[k] for k in cameras)), picked + cameras

    return select
