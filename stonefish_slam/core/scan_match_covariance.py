"""Uncertainty of a 2D scan-matching result and of a navigation increment.

ICP — Gauss-Newton (Hessian) estimates at the converged transform
------------------------------------------------------------------
With the correspondences of the converged solution held fixed, a least-squares
alignment cost has, for a right perturbation T' = T Exp(xi), xi = (v_x, v_y,
omega) — the tangent convention of gtsam.Pose2, so the result can be handed to a
BetweenFactorPose2 directly — the point Jacobian

    d(T' p_i)/dxi = R [ I_2 | p_i_perp ],   p_i_perp = (-p_iy, p_ix)  (source frame)

and the estimate Cov(xi) = s^2 H^-1, H = sum J_i^T J_i, s^2 = residual variance.

    point_to_point   residual T p_i - q_i (2 per pair)      — what our ICP minimises
    point_to_line    residual n_i . (T p_i - q_i) (1 per pair), n_i the target's local
                     normal (PCA of its 5 nearest target neighbours, the knn default of
                     libpointmatcher's SurfaceNormalDataPointsFilter)

This is the closed form of Censi (ICRA 2007) with the correspondences held
fixed. Bonnabel, Barczyk & Goulette (arXiv:1410.7632) show that for the
point-to-point cost it ignores re-matching — points may slide along a surface
at no cost, which the fixed-pair Hessian does not see — and gives "completely
erroneous" (over-confident) covariances, while the point-to-plane (2D: point-to-
line) form is valid. The point-to-line estimate is therefore the one meant for
the graph; the point-to-point one is kept for comparison on the [INSTR] kf line.

Correspondences are rebuilt the way the libpointmatcher chain in config/icp*.yaml
keeps them: nearest neighbour, MaxDistOutlierFilter (maxDist), then
TrimmedDistOutlierFilter (keep the closest `ratio` share).

Navigation increment — random walk in time
------------------------------------------
Dead reckoning integrates rates, so the error of the increment between two
keyframes grows with the time between them: Cov = diag(q)^2 * dt, q per sqrt(s)
from the navigation sensor's specification. Only with odom_covariance: random_walk.

Pure numpy + scipy.
"""
from __future__ import annotations

from typing import Optional, Tuple

import numpy as np
import yaml
from scipy.spatial import cKDTree

NORMAL_KNN = 5   # libpointmatcher SurfaceNormalDataPointsFilter default knn


def outlier_params_from_icp_yaml(path: str) -> Tuple[float, float]:
    """(maxDist, trim ratio) of the libpointmatcher chain in `path`.

    Missing filters mean "keep everything": (inf, 1.0).
    """
    with open(path) as fh:
        cfg = yaml.safe_load(fh) or {}
    max_dist, ratio = float('inf'), 1.0
    for entry in cfg.get('outlierFilters') or []:
        if not isinstance(entry, dict):
            continue
        for name, params in entry.items():
            params = params or {}
            if name == 'MaxDistOutlierFilter' and 'maxDist' in params:
                max_dist = float(params['maxDist'])
            elif name == 'TrimmedDistOutlierFilter' and 'ratio' in params:
                ratio = float(params['ratio'])
    return max_dist, ratio


def _matches(source, target, x, y, theta, max_dist, trim_ratio):
    """Gated nearest-neighbour pairs at the converged transform.

    Returns (p source points kept, residuals T p - q, target tree, matched target
    indices, rotation R) or None with fewer than 3 pairs.
    """
    src = np.asarray(source, dtype=float)[:, :2]
    tgt = np.asarray(target, dtype=float)[:, :2]
    if len(src) < 3 or len(tgt) < 3:
        return None
    c, s = np.cos(theta), np.sin(theta)
    rot = np.array([[c, -s], [s, c]])
    moved = src @ rot.T + np.array([x, y])
    tree = cKDTree(tgt)
    dist, idx = tree.query(moved, k=1)
    keep = np.flatnonzero(dist <= max_dist)
    if trim_ratio < 1.0 and len(keep):
        keep = keep[np.argsort(dist[keep], kind='stable')[:int(len(keep) * trim_ratio)]]
    if len(keep) < 3:
        return None
    return src[keep], moved[keep] - tgt[idx[keep]], tree, tgt, idx[keep], rot


def _finish(jac: np.ndarray, res: np.ndarray, n_pairs: int) -> Optional[dict]:
    """s^2 H^-1 from stacked scalar residual rows."""
    dof = len(res) - 3
    if dof <= 0:
        return None
    h = jac.T @ jac
    try:
        h_inv = np.linalg.inv(h)
    except np.linalg.LinAlgError:
        return None
    s2 = float(np.sum(res ** 2)) / dof
    if not np.all(np.isfinite(h_inv)) or not np.isfinite(s2) or np.linalg.cond(h) > 1e12:
        return None
    return {'cov': s2 * h_inv, 'n': n_pairs, 'sigma': float(np.sqrt(s2))}


def icp_hessian_covariance(source: np.ndarray, target: np.ndarray, x: float, y: float,
                           theta: float, max_dist: float = float('inf'),
                           trim_ratio: float = 1.0) -> Optional[dict]:
    """Point-to-point Hessian covariance of a converged 2D ICP (optimistic — see module doc).

    Args:
        source: (N, >=2) source points, source frame (only x, y used).
        target: (M, >=2) target points, target frame.
        x, y, theta: the converged transform, target <- source.
        max_dist: correspondence distance gate (m).
        trim_ratio: share of the closest gated correspondences kept.

    Returns:
        ``{'cov': (3, 3) in the right-perturbation tangent (x, y, theta),
        'n': correspondences used, 'sigma': residual std per component (m)}``,
        or None with fewer than 3 correspondences or a singular H.
    """
    m = _matches(source, target, x, y, theta, max_dist, trim_ratio)
    if m is None:
        return None
    p, r, _, _, _, rot = m
    n = len(p)
    jac = np.zeros((2 * n, 3))
    jac[0::2, :2] = rot[0]          # row x of R [I | p_perp]
    jac[1::2, :2] = rot[1]
    perp = np.column_stack([-p[:, 1], p[:, 0]])
    jac[0::2, 2] = perp @ rot[0]
    jac[1::2, 2] = perp @ rot[1]
    return _finish(jac, r.reshape(-1), n)


def icp_point_to_line_covariance(source: np.ndarray, target: np.ndarray, x: float, y: float,
                                 theta: float, max_dist: float = float('inf'),
                                 trim_ratio: float = 1.0, knn: int = NORMAL_KNN) -> Optional[dict]:
    """Point-to-line Hessian covariance of a converged 2D ICP (same arguments and result
    as `icp_hessian_covariance`). A displacement along the local structure costs
    nothing, so that direction gets the large variance it deserves."""
    m = _matches(source, target, x, y, theta, max_dist, trim_ratio)
    if m is None:
        return None
    p, r, tree, tgt, matched, rot = m
    k = min(knn, len(tgt))
    _, nb = tree.query(tgt[matched], k=k)
    nbr = tgt[nb] - tgt[nb].mean(axis=1, keepdims=True)           # (n, k, 2)
    scatter = np.einsum('nki,nkj->nij', nbr, nbr)
    _, vecs = np.linalg.eigh(scatter)
    normals = vecs[:, :, 0]                                         # smallest eigenvalue
    a = normals @ rot                                              # R^T n_i, as rows
    perp = np.column_stack([-p[:, 1], p[:, 0]])
    jac = np.column_stack([a, np.sum(a * perp, axis=1)])
    res = np.sum(normals * r, axis=1)
    return _finish(jac, res, len(p))


def random_walk_covariance(noise_density, dt: float) -> np.ndarray:
    """diag(q)^2 * dt for a navigation increment over `dt` seconds."""
    q = np.asarray(noise_density, dtype=float)
    return np.diag(q ** 2 * max(float(dt), 0.0))


def position_only_precisions(cov) -> np.ndarray:
    """1/variance of x and y of a diagonal increment covariance, and 0 for the heading: the
    increment constrains position only (its heading is carried by unary heading factors)."""
    c = np.asarray(cov, dtype=float)
    return np.array([1.0 / c[0, 0], 1.0 / c[1, 1], 0.0])
