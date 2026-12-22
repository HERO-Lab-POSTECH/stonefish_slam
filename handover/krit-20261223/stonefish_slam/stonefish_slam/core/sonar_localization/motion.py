"""Marginalize shared reflector depths under a common relative heading error."""

from functools import lru_cache

import numpy as np
from scipy.special import logsumexp

from . import geometry as arc
from .matching import point_cov, rotation


@lru_cache(None)
def quadrature(n):
    z, w = np.polynomial.legendre.leggauss(n)
    return z, w / 2


def components(ra, rb, now, old, lo, hi, R, n, cfg):
    nodes, w = quadrature(n)
    z = (lo + hi + (hi - lo) * nodes[:, None]) / 2

    # The original inverse projection uses feature rows. Flatten nodes and features.
    def points(ray, depth):
        stacked = tuple(np.tile(v, (n, 1)) for v in ray)
        x = arc.at_depth(stacked, depth.ravel())
        C = point_cov(x, *cfg.resolution)
        return x.reshape(n, -1, 2), C.reshape(n, -1, 2, 2)

    a, ca = points(ra, z - now[3])
    b, cb = points(rb, z - old[3])
    p = a @ R.T
    d = b - p
    return p, d, R @ ca @ R.T + cb, w


def summarize(p, d, C, w):
    def mean(x):
        return np.einsum("i,i...->...", w, x)

    m = mean(d)
    e = d - m
    scatter = mean(e[:, :, :, None] * e[:, :, None, :])
    return mean(p), m, mean(C) + scatter, scatter


def samples(original, now, old, R, cfg, n=8):
    a, b = original[:2]
    ra, rb = arc.axes(a, now, cfg), arc.axes(b, old, cfg)
    low_a, high_a = arc.interval(ra, now[3], cfg)
    low_b, high_b = arc.interval(rb, old[3], cfg)
    lo, hi = np.maximum(low_a, low_b), np.minimum(high_a, high_b)
    assert (lo <= hi).all()
    return components(ra, rb, now, old, lo, hi, R, n, cfg)


def common(p, d, w, C, sigma):
    keep = w > 0
    p, d, w, C = (v[keep] for v in (p, d, w, C))
    H = np.empty((len(p), 2, 3))
    H[:, :, :2] = np.eye(2)
    H[:, :, 2] = p @ rotation(np.pi / 2).T
    P = np.linalg.inv(C)
    A = H.transpose(0, 2, 1) @ P
    B = A @ H
    b = np.einsum("nij,nj->ni", A, d)

    def centre(weights):
        M = np.einsum("n,nij->ij", weights, B)
        M[2, 2] += 1 / (2 * sigma**2)
        return np.linalg.solve(M, weights @ b)

    x = centre(w)
    for _ in range(128):
        e = np.einsum("nij,j->ni", H, x) - d
        dist = np.sqrt(np.einsum("ni,nij,nj->n", e, P, e))
        u = centre(np.sqrt(3) * w / np.maximum(dist, np.finfo(float).eps))
        if np.linalg.norm(x - u) < np.sqrt(np.finfo(float).eps):
            return u
        x = u
    return x


def optimize(points, offset, C, quadrature, weights, sigma):
    mean, disp, cov, _ = summarize(points, offset, C, quadrature)
    initial = common(mean, disp, weights, cov, sigma)
    good = weights > 0
    p = points[:, good]
    d = offset[:, good]
    w = weights[good]
    cov = C[:, good]
    P = np.linalg.inv(cov)
    H = np.empty(p.shape + (3,))
    H[..., :2] = np.eye(2)
    H[..., 2] = p @ rotation(np.pi / 2).T
    left = H.swapaxes(-1, -2) @ P
    M = left @ H
    b = (left @ d[..., None])[..., 0]
    base = np.log(quadrature[:, None]) - 0.5 * np.linalg.slogdet(cov)[1]
    scale = np.sqrt(3.0)

    def evaluate(x):
        diff = H @ x - d
        r = np.sqrt(np.einsum("...i,...ij,...j->...", diff, P, diff))
        log = base - scale * r
        den = logsumexp(log, axis=0)
        cost = x[2] ** 2 / (4 * sigma**2) - w @ den
        posterior = np.exp(log - den)
        assert np.max(np.abs(posterior.sum(axis=0) - 1)) < 1.0e-9
        return cost, posterior * w * scale / np.maximum(r, np.finfo(float).eps)

    x = initial
    cost, alpha = evaluate(x)
    for _ in range(128):
        A = np.einsum("ki,kijl->jl", alpha, M)
        A[2, 2] += 1 / (2 * sigma**2)
        u = np.linalg.solve(A, np.einsum("ki,kij->j", alpha, b))
        value, alpha = evaluate(u)
        # At a data point a Weiszfeld weight can reach machine precision.
        # Backtrack the numerical solve along the segment, retaining the best iterate.
        while value > cost:
            trial = (x + u) / 2
            if np.array_equal(trial, x) or np.array_equal(trial, u):
                return x, initial
            u = trial
            value, alpha = evaluate(u)
        assert value <= cost
        if np.linalg.norm(x - u) < np.sqrt(np.finfo(float).eps):
            x = u
            break
        x, cost = u, value
    return x, initial
