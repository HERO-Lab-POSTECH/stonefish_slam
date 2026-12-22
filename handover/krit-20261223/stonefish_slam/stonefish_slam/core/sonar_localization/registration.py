"""Rigid registration of two Gaussian mixtures with identical kernel widths."""

import numpy as np
from scipy.optimize import minimize
from scipy.spatial import cKDTree
from scipy.spatial.distance import cdist


def rotation(theta):
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s], [s, c]])


def objective(x, a, b, tree, rho):
    p = a @ rotation(x[2]).T
    moved = p + x[:2]
    radius = rho * np.sqrt(-2 * np.log(np.finfo(float).eps))
    edges = cKDTree(moved).sparse_distance_matrix(tree, radius, output_type="ndarray")
    i, j = edges["i"], edges["j"]
    kernel = np.exp(-0.5 * (edges["v"] / rho) ** 2) / np.sqrt(len(a) * len(b))
    residual = moved[i] - b[j]
    dxy = (
        np.array(
            [np.bincount(i, weights=kernel * r, minlength=len(a)) for r in residual.T]
        )
        / rho**2
    )
    dx, dy = dxy
    return -kernel.sum(), np.array([dx.sum(), dy.sum(), dy @ p[:, 0] - dx @ p[:, 1]])


def register(a, b, tree, rho, mu):
    scale = np.array([1.0, 1.0, max(rho, np.median(np.linalg.norm(a, axis=1)))])

    def f(v):
        value, g = objective(v / scale, a, b, tree, rho)
        return value, g / scale

    r = minimize(f, scale * mu, jac=True, method="BFGS", options={"maxiter": 400})
    assert np.isfinite(r.fun) and np.isfinite(r.x).all()
    return r.x / scale, r.status


def information(points, weights):
    # Weighted central moment. Row chunks keep memory linear in feature count.
    mass = weights.sum(axis=1)
    center = (weights @ points) / np.where(mass > 0, mass, 1.0)[:, None]
    delta = points[None] - center[:, None]
    scatter = np.einsum("bi,bij,bij->b", weights, delta, delta)
    return np.where((weights > 0).sum(axis=1) > 1, mass**2 * scatter, 0.0)


def p_value(a, b, pose, rho, samples, seed):
    n = len(a)
    if n < 2:
        return 1.0
    c, s = np.cos(pose[2]), np.sin(pose[2])
    p = a @ np.array([[c, s], [-s, c]]) + pose[:2]
    kernel = np.exp(-0.5 * cdist(p, b, "sqeuclidean") / rho**2)
    ix = np.arange(n)
    observed = information(a, kernel[ix, ix][None])[0]
    rng = np.random.default_rng(seed)
    perm = rng.permuted(np.broadcast_to(ix, (samples, n)), axis=1)
    hits = 0
    for start in range(0, samples, 64):
        scores = information(a, kernel[ix, perm[start : start + 64]])
        hits += np.count_nonzero(scores >= observed)
    return (1.0 + hits) / (samples + 1.0)
