"""Probabilistic loop closure for the forward-looking-sonar pose graph.

Replaced (2026-12-08) the hand gates of the old NSSM search, deleted with this change,
with tests derived from the pose uncertainty and from the run's own data, at one confidence
level shared with PCM:

1. **Eligibility** — a past keyframe j can close a loop only after the vehicle's sonar
   footprint has left j's footprint entirely once (estimated poses). This replaces the
   ``min_st_sep`` keyframe count: "came back" is the definition itself. A footprint is the
   range band the keyframe's own points span (central 90 %) over the horizontal FOV.
2. **Candidate** — for every eligible j, the expected footprint overlap E[ov] between the
   newest keyframe i and j under the relative-pose distribution N(mu, Sigma) (unscented
   sigma points). The j with the largest E[ov] is tried; E[ov] == 0 means no attempt.
3. **Registration** — the local maximum, nearest the graph's prediction mu, of the overlap
   f(x) = fraction of source points with a target point within rho (Nelder-Mead from mu).
   rho is half the configured voxel size (``point_downsample_resolution``): a point and its
   re-observation fall within half a voxel. Measured on v2.7 (tracks/loop.md §6.3): the
   previous global search (SHGO grid + ICP) locked onto the sonar fan's shape 6 m off; the
   local maximum from mu is within 1 m of the true relative pose for 77 % of candidates.
4. **Significance** — f at the result against an empirical null: the same local search from
   the same mu against keyframes that cannot share the view (E[ov] = 0), each drawn at most once
   per attempt (the search is deterministic: a target drawn twice is the same value twice).
   p = (1 + #{null >= observed}) / (N + 1) <= 1 - confidence. No test is made until the pool
   holds 1/(1 - confidence) - 1 distinct values (99 at 0.99). A candidate met before that (the
   warm-up) is registered, given its covariance and gated, then waits untested in the PCM
   window, out of PCM; once the pool is ready it is tested against it like every waiting
   candidate. The pool mixes sources and mu, so the draws are not exchangeable with the
   observation and the level is nominal (known limit).
   The pool grows with every attempt, so candidates still waiting for PCM are re-tested
   against it before each PCM run (on v2.7 the three candidates verified against the first
   ~100 draws were the three wrong ones).
5. **Covariance** — Laplace: -log f is taken as an unnormalised negative log-likelihood and
   its Hessian at the registration (central differences on x, y and theta, steps rho, rho,
   rho / median source range) is the measurement information. A direction with no curvature
   (a floor that slides along-track) carries no information: there the variance is the
   prior's chi-square box, the region the local search explores. -log f is a log-likelihood
   only up to a scale (how many independent observations the overlap holds), so the
   covariance is ``cov_scale`` x the inverse Hessian. The scale is fitted without ground
   truth on short baselines (``fit_cov_scale``): every keyframe registered, exactly as a
   loop, against the nearest keyframe whose data it does not share, where the navigation's
   own prediction is accurate and its covariance small — median NIS = median chi2_3. On a
   long loop the graph's prediction covariance swamps the measurement's and the scale
   cannot be told apart (fitted there it sticks at 0).
6. **Verification** — Mahalanobis test against the graph prediction,
   d^2 = e^T (Sigma_prior + Sigma_z)^-1 e <= chi2_3(confidence).
7. **Consistency** — PCM (Mangelson et al., ICRA 2018) with the paper's error covariance:
   both measurements plus the two path covariances (target-target and source-source),
   taken from the joint marginals of the iSAM2 graph, added as independent (known limit:
   in one robot's graph the two paths are correlated). The window counts candidates, so
   it no longer collapses when ``loop.try_interval`` > 1; the minimum is counted over loops
   that share no sensor data.

A second source, the camera (``camera``, core/camera_place_recognition.py), has its own
candidates. Among the keyframes whose camera footprint the vehicle has left (1, on the camera
footprint), those with expected camera-footprint overlap 0 are null-only and the others
candidate-only (as 2 and 4); the camera retrieves its top_k of each set by appearance, registers
them, and the candidates are tested against the null draws' inlier counts, then take the same
verification (6), then the camera's precision requirement (its own covariance must keep the error within
the loop tolerance at the confidence level — ``camera.precise``; an honest but wide covariance passes
6 at any error), and join PCM (7) in a window of their own size: camera candidates cannot push sonar
ones out. Sonar and camera loops share no sensor data; two camera loops do when their keyframes'
camera footprints overlap.

Ground truth is never read here: inputs are keyframe estimates, their marginal
covariances, the sonar points, the altimeter and the camera module's registrations.
"""

from __future__ import annotations

import logging
import time
from collections import OrderedDict, defaultdict, deque
from math import comb
from types import SimpleNamespace
from typing import Callable, Optional

import gtsam
import numpy as np
from scipy.optimize import brentq, minimize
from scipy.spatial import cKDTree
from scipy.stats import chi2

from stonefish_slam.utils.conversions import X

_log = logging.getLogger('LoopClosure')


# --------------------------------------------------------------------------- SE(2) helpers
def se2_adjoint(pose: gtsam.Pose2) -> np.ndarray:
    """Adjoint of a Pose2 in GTSAM's (x, y, theta) tangent ordering (== Pose2.AdjointMap)."""
    c, s = np.cos(pose.theta()), np.sin(pose.theta())
    return np.array([[c, -s, pose.y()], [s, c, -pose.x()], [0.0, 0.0, 1.0]])


def between_cov(rel: gtsam.Pose2, cov_a: np.ndarray, cov_b: np.ndarray,
                cov_ab: Optional[np.ndarray] = None) -> np.ndarray:
    """Covariance of rel = a^-1 b in rel's tangent space (GTSAM right perturbations).

    delta_rel = -Ad(rel^-1) delta_a + delta_b, so
    Sigma = Ad S_aa Ad^T + S_bb - Ad S_ab - S_ab^T Ad^T. Without ``cov_ab`` the two poses
    are taken as independent, which over-states the spread of a SLAM graph (its poses
    are positively correlated through shared history) — the conservative side.
    """
    A = se2_adjoint(rel.inverse())
    S = A @ cov_a @ A.T + cov_b
    if cov_ab is not None:
        S = S - A @ cov_ab - cov_ab.T @ A.T
    return 0.5 * (S + S.T)


def se2_exp_batch(xi: np.ndarray) -> np.ndarray:
    """Exp map of an (N, 3) twist array to (N, 3) poses (x, y, theta)."""
    vx, vy, w = xi[:, 0], xi[:, 1], xi[:, 2]
    small = np.abs(w) < 1e-9
    ws = np.where(small, 1.0, w)
    a = np.where(small, 1.0, np.sin(ws) / ws)
    b = np.where(small, 0.0, (1.0 - np.cos(ws)) / ws)
    return np.c_[a * vx - b * vy, b * vx + a * vy, w]


def compose_batch(mu: np.ndarray, d: np.ndarray) -> np.ndarray:
    """mu (x, y, theta) composed with each row of d (N, 3)."""
    c, s = np.cos(mu[2]), np.sin(mu[2])
    return np.c_[mu[0] + c * d[:, 0] - s * d[:, 1], mu[1] + s * d[:, 0] + c * d[:, 1], mu[2] + d[:, 2]]


def sigma_offsets(cov: np.ndarray) -> np.ndarray:
    """Symmetric unscented sigma offsets (6, 3) of a 3x3 covariance.

    Scaled unscented transform with alpha = 1, kappa = 0 (lambda = 0): points at
    +-sqrt(n) columns of a matrix square root, equal weights 1/(2n), centre weight 0.
    The symmetric square root (eigen-decomposition, negative round-off clipped to 0)
    keeps a semi-definite marginal from raising where Cholesky would.
    """
    w, V = np.linalg.eigh(0.5 * (cov + cov.T))
    root = V * np.sqrt(np.clip(w, 0.0, None))  # columns = scaled eigenvectors
    k = np.sqrt(3.0)
    return np.vstack([k * root.T, -k * root.T])


# --------------------------------------------------------------------------- sonar footprint
def footprint_band(altitude: Optional[float], tilt: float, vfov: float,
                   range_min: float, range_max: float):
    """Ground-range band (g_min, g_max) the FLS beam hits on a flat floor.

    The beam spans depression angles tilt +- vfov/2 (sensor mounting + beam aperture).
    Without an altitude the whole slant range is used — no floor model, widest footprint.
    """
    if altitude is None or not np.isfinite(altitude) or altitude <= 0.0:
        return float(range_min), float(range_max)
    h = float(altitude)
    dep_lo, dep_hi = tilt - vfov / 2.0, tilt + vfov / 2.0
    g_floor_max = np.sqrt(max(range_max ** 2 - h ** 2, 0.0))
    g_floor_min = np.sqrt(max(range_min ** 2 - h ** 2, 0.0))
    g_min = max(h / np.tan(dep_hi), g_floor_min) if dep_hi > 0 else g_floor_min
    g_max = min(h / np.tan(dep_lo), g_floor_max) if dep_lo > 0 else g_floor_max
    return float(g_min), float(max(g_max, g_min))


def footprint_samples(band, half_fov: float, n_range: int = 12, n_bearing: int = 26) -> np.ndarray:
    """Area-uniform sample points (M, 2) of the footprint sector, sensor frame."""
    g0, g1 = band
    u = (np.arange(n_range) + 0.5) / n_range
    r = np.sqrt(g0 ** 2 + u * (g1 ** 2 - g0 ** 2))
    b = (np.arange(n_bearing) + 0.5) / n_bearing * 2.0 * half_fov - half_fov
    R, B = np.meshgrid(r, b, indexing='ij')
    return np.c_[(R * np.cos(B)).ravel(), (R * np.sin(B)).ravel()]


def in_footprint(points: np.ndarray, band, half_fov: float) -> np.ndarray:
    """Which points (..., 2), in the footprint owner's frame, lie inside its sector."""
    r = np.hypot(points[..., 0], points[..., 1])
    return (r >= band[0]) & (r <= band[1]) & (np.abs(np.arctan2(points[..., 1], points[..., 0])) <= half_fov)


def expected_overlap(samples_i: np.ndarray, mu: np.ndarray, cov: np.ndarray,
                     bands_j: np.ndarray, half_fov: float) -> np.ndarray:
    """E[ov(i -> j)] for J candidates at once.

    Args:
        samples_i: (M, 2) footprint samples of keyframe i in i's frame.
        mu: (J, 3) mean of j^-1 i (pose of i in j's frame).
        cov: (J, 3, 3) covariance of that relative pose.
        bands_j: (J, 2) footprint band of each j.

    Returns:
        (J,) expected fraction of i's footprint inside j's footprint.
    """
    out = np.zeros(len(mu))
    for k in range(len(mu)):
        poses = compose_batch(mu[k], se2_exp_batch(sigma_offsets(cov[k])))  # (6, 3)
        c, s = np.cos(poses[:, 2])[:, None], np.sin(poses[:, 2])[:, None]
        px = poses[:, 0:1] + c * samples_i[None, :, 0] - s * samples_i[None, :, 1]
        py = poses[:, 1:2] + s * samples_i[None, :, 0] + c * samples_i[None, :, 1]
        out[k] = in_footprint(np.stack([px, py], -1), bands_j[k], half_fov).mean()
    return out


def sector_samples(sector, n_range: int = 12, n_bearing: int = 26) -> np.ndarray:
    """Area-uniform samples (M, 2) of a sector (g_min, g_max, bearing_min, bearing_max), own frame.

    The asymmetric form of footprint_samples, for a sensor whose footprint is measured per
    keyframe in range and bearing (the stereo camera: its triangulated points' percentiles).
    """
    g0, g1, b0, b1 = sector
    u = (np.arange(n_range) + 0.5) / n_range
    r = np.sqrt(g0 ** 2 + u * (g1 ** 2 - g0 ** 2))
    b = b0 + (np.arange(n_bearing) + 0.5) / n_bearing * (b1 - b0)
    R, B = np.meshgrid(r, b, indexing='ij')
    return np.c_[(R * np.cos(B)).ravel(), (R * np.sin(B)).ravel()]


def in_sector(points: np.ndarray, sector) -> np.ndarray:
    g0, g1, b0, b1 = sector
    r = np.hypot(points[..., 0], points[..., 1])
    b = np.arctan2(points[..., 1], points[..., 0])
    return (r >= g0) & (r <= g1) & (b >= b0) & (b <= b1)


def expected_sector_overlap(samples_i: np.ndarray, mu: np.ndarray, cov: np.ndarray, sectors_j) -> np.ndarray:
    """expected_overlap for per-keyframe sectors (see sector_samples)."""
    out = np.zeros(len(mu))
    for k in range(len(mu)):
        poses = compose_batch(mu[k], se2_exp_batch(sigma_offsets(cov[k])))
        c, s = np.cos(poses[:, 2])[:, None], np.sin(poses[:, 2])[:, None]
        px = poses[:, 0:1] + c * samples_i[None, :, 0] - s * samples_i[None, :, 1]
        py = poses[:, 1:2] + s * samples_i[None, :, 0] + c * samples_i[None, :, 1]
        out[k] = in_sector(np.stack([px, py], -1), sectors_j[k]).mean()
    return out


# --------------------------------------------------------------------------- PCM
def pcm_error(z_a: gtsam.Pose2, z_b: gtsam.Pose2, path_t: gtsam.Pose2, path_s: gtsam.Pose2):
    """Cycle error of two loops a, b (z = target^-1 source).

    path_t = x_tb^-1 x_ta, path_s = x_sa^-1 x_sb. Predicted z_b = path_t z_a path_s.
    Returns (e, E) with E = z_b^-1 * prediction and e = Log(E).
    """
    E = z_b.between(path_t.compose(z_a).compose(path_s))
    return gtsam.Pose2.Logmap(E), E


def pcm_error_cov(E: gtsam.Pose2, z_a: gtsam.Pose2, path_s: gtsam.Pose2,
                  cov_za, cov_zb, cov_path_t, cov_path_s) -> np.ndarray:
    """First-order covariance of the PCM cycle error (Mangelson et al. 2018, Sec. IV).

    All four terms enter as right perturbations of E:
      z_b    : -Ad(E^-1)           z_a    : Ad(path_s^-1)
      path_s : I                    path_t : Ad((z_a path_s)^-1)
    The four are taken as independent, as in the paper's block-diagonal Sigma.
    """
    Ae = se2_adjoint(E.inverse())
    As = se2_adjoint(path_s.inverse())
    At = se2_adjoint(z_a.compose(path_s).inverse())
    S = Ae @ cov_zb @ Ae.T + As @ cov_za @ As.T + cov_path_s + At @ cov_path_t @ At.T
    return 0.5 * (S + S.T)


def mahalanobis2(e: np.ndarray, cov: np.ndarray) -> float:
    """Squared Mahalanobis norm e^T cov^-1 e (inf if cov is singular)."""
    try:
        return float(e @ np.linalg.solve(cov, e))
    except np.linalg.LinAlgError:
        return float('inf')


def translation_only_record(info: np.ndarray) -> np.ndarray:
    """The dump's covariance of a Pose2 factor whose information has a zero heading row and column (a
    sequential relative motion with the heading-bias state): [[Sigma_tt, 0], [0, inf]], Sigma_tt the
    inverse of the translation block. The offline replay rebuilds HeadingBiasModel.translation_only
    from it (an infinite heading variance)."""
    cov = np.zeros((3, 3))
    St = np.linalg.inv(np.asarray(info, float)[:2, :2])
    cov[:2, :2] = 0.5 * (St + St.T)
    cov[2, 2] = np.inf
    return cov


def robust_parts(factor):
    """(base covariance, Cauchy constant) of a robust BetweenFactorPose2.

    The python wrapper exposes neither, so both are read back through the factor itself:
    linearised at its own measurement the Cauchy weight is 1 and the information block of the
    second key is the base information; at a one-sigma offset error() = c^2/2 log(1 + e^2/c^2)
    is solved for c. Cauchy is the only kernel the SLAM node puts on pose factors.

    A factor whose heading is left free (a sequential relative motion with the heading-bias state,
    HeadingBiasModel.translation_only) gives [[Sigma_tt, 0], [0, inf]] — see translation_only_record.
    """
    k0, k1 = factor.keys()
    m = factor.measured()
    v = gtsam.Values()
    v.insert(k0, gtsam.Pose2())
    v.insert(k1, m)
    info = np.asarray(factor.linearize(v).information())[3:6, 3:6]
    if info[2, 2] == 0.0:
        cov = translation_only_record(info)
        v.update(k1, m.compose(gtsam.Pose2.Expmap(np.r_[np.sqrt(np.diag(cov[:2, :2])), 0.0])))
        e = np.asarray(factor.unwhitenedError(v))[:2]
        e2, err = float(e @ info[:2, :2] @ e), float(factor.error(v))
        c = brentq(lambda c: 0.5 * c * c * np.log1p(e2 / (c * c)) - err, 1e-3, 1e3)
        return cov, float(c)
    cov = np.linalg.inv(info)
    cov = 0.5 * (cov + cov.T)
    v.update(k1, m.compose(gtsam.Pose2.Expmap(np.sqrt(np.diag(cov)))))
    e = np.asarray(factor.unwhitenedError(v))
    e2, err = float(e @ np.linalg.solve(cov, e)), float(factor.error(v))
    c = brentq(lambda c: 0.5 * c * c * np.log1p(e2 / (c * c)) - err, 1e-3, 1e3)
    return cov, float(c)


def measurement_cov(H: np.ndarray, cov_prior: np.ndarray, scale: float, box_k: float) -> np.ndarray:
    """scale x H^-1, each eigen-direction of H capped at the prior's chi-square box.

    H is the Laplace information of the overlap at scale 1. Along an eigen-direction with less
    curvature than the box (a floor sliding along-track, or z not a strict maximum) the local
    search could find nothing: the variance there is the box's, box_k^2 v' Sigma_prior v.
    """
    w, V = np.linalg.eigh(np.asarray(H, float) / float(scale))
    box = box_k ** 2 * np.asarray(cov_prior, float)
    floor = np.array([1.0 / max(float(v @ box @ v), 1e-12) for v in V.T])
    w = np.maximum(w, floor)
    return V @ np.diag(1.0 / w) @ V.T


def fit_cov_scale(records, box_k: float, lo: float = 1e-6, hi: float = 1e6):
    """Scale s with median(nu' (Sigma_pred + measurement_cov(H, Sigma_prior, s))^-1 nu) = median(chi2_3).

    No reference: each record (nu, H, Sigma_prior, Sigma_pred) is a registration's innovation
    against a prediction that does not use the registered data, with that prediction's own
    covariance. Medians, so that the tail (wrong registrations) does not set the scale — the
    form of eval/noise_calibration.icp_scale_from_innovation. The median NIS falls
    monotonically in s; returns (s, median NIS at s, median NIS of the prediction alone), with
    s = lo when the prediction alone already explains the innovations (not identified) and hi
    when no scale in range does.
    """
    target = float(chi2.ppf(0.5, 3))
    recs = [(np.asarray(nu, float), np.asarray(H, float), np.asarray(cp, float), np.asarray(cq, float))
            for nu, H, cp, cq in records]

    def nis(s):
        return float(np.median([mahalanobis2(nu, cq + measurement_cov(H, cp, s, box_k)) for nu, H, cp, cq in recs]))

    pred_only = float(np.median([mahalanobis2(nu, cq) for nu, _, _, cq in recs]))
    if nis(lo) <= target:
        return lo, nis(lo), pred_only
    if nis(hi) > target:
        return hi, nis(hi), pred_only
    a, b = np.log(lo), np.log(hi)
    for _ in range(50):   # log-bisection: 27.6 / 2^50 in log s
        m = 0.5 * (a + b)
        a, b = (m, b) if nis(np.exp(m)) > target else (a, m)
    s = float(np.exp(0.5 * (a + b)))
    return s, nis(s), pred_only


class _CycleRecord:
    """One cycle record of fit_cycle_scale, its s-free parts computed once: each loop's information
    eigen-decomposition and box floor (measurement_cov's), and the path part of the cycle covariance."""

    def __init__(self, rec, box_k: float):
        self.e = np.asarray(rec['e'], float)
        self.Ae, self.As = np.asarray(rec['Ae'], float), np.asarray(rec['As'], float)
        At = np.asarray(rec['At'], float)
        self.S0 = np.asarray(rec['Sps'], float) + At @ np.asarray(rec['Spt'], float) @ At.T
        self.parts = []
        for H, P, A in ((rec['Hb'], rec['Pb'], self.Ae), (rec['Ha'], rec['Pa'], self.As)):
            w, V = np.linalg.eigh(np.asarray(H, float))
            box = box_k ** 2 * np.asarray(P, float)
            floor = np.array([1.0 / max(float(v @ box @ v), 1e-12) for v in V.T])
            self.parts.append((w, V, floor, A))
        self._U = {}

    def u(self, s: float, pit: bool = True):
        """F_chi2_d(NIS) of the cycle error at scale s on the annihilator of the box-capped directions
        (d = 3 - their rank; None when d = 0); pit False: all three directions, d = 3."""
        S = self.S0.copy()
        flags, capped = [], []
        for w, V, floor, A in self.parts:
            ws = w / s
            cap = ws < floor
            Sz = V @ np.diag(1.0 / np.maximum(ws, floor)) @ V.T
            S += A @ Sz @ A.T
            flags.append(tuple(cap))
            capped += [A @ V[:, k] for k in np.flatnonzero(cap)]
        if not pit or not capped:
            return float(chi2.cdf(mahalanobis2(self.e, S), 3))
        key = tuple(flags)
        if key not in self._U:
            C = np.array(capped)
            _, sv, Vt = np.linalg.svd(C)
            rank = int(np.sum(sv > 1e-9 * max(sv[0], 1e-300)))
            self._U[key] = Vt[rank:].T          # 3 x d: U^T c = 0 for every capped direction c
        U = self._U[key]
        if U.shape[1] == 0:
            return None
        y = U.T @ self.e
        return float(chi2.cdf(mahalanobis2(y, U.T @ S @ U), U.shape[1]))


def fit_cycle_scale(records, box_k: float, lo: float = 1e-6, hi: float = 1e6, pit: bool = True, grid=None):
    """Loop covariance scale from the cycle errors of nearby loop pairs sharing no data (krit
    tracks/cov-consistency-design.md §4.4): median_k F_chi2_dk(NIS_k(s)) = 0.5.

    Each record is a pair a, b: e = Log(z_b^-1 path_t z_a path_s) and PCM's first-order covariance
    S(s) = Ae Sigma_zb(s) Ae^T + As Sigma_za(s) As^T + Sigma_path_s + At Sigma_path_t At^T with
    Sigma_z(s) = measurement_cov(H, Sigma_prior, s, box_k) (record keys e, Ae, As, At, Ha, Pa, Hb, Pb, Sps,
    Spt). A direction capped at the box (no curvature: its variance is the prior's box whatever s) carries
    no information on s and its share of the NIS is near 0 — counted in a chi2_3 it pulls s low; so the
    NIS is taken on the annihilator of the capped directions (mapped into the cycle) with its own degrees
    of freedom, through its chi-square CDF (PIT). With nothing capped this is median NIS = median chi2_3.
    Log-bisection as fit_cov_scale. Returns (s, median u at s, info): info n (records with d > 0 at the
    returned s) and, with ``grid``, the median-u curve (the capped set changes with s: monotonicity is not
    guaranteed). Where every record is capped the median is undefined (NaN); the bisection then looks lower,
    and if it ends on that boundary rather than on a crossing of 0.5 the scale is not identified: s = NaN and
    info['failed'] says why (code review S4)."""
    recs = [r if isinstance(r, _CycleRecord) else _CycleRecord(r, box_k) for r in records]

    def med(s):
        us = [u for u in (r.u(s, pit) for r in recs) if u is not None]
        return (float(np.median(us)) if us else float('nan')), len(us)

    info = {}
    if grid is not None:
        info['curve'] = [(float(g), *med(g)) for g in grid]
    m_lo, n_lo = med(lo)
    info['n'] = n_lo
    if not n_lo:
        info['failed'] = f'every record capped already at s = {lo:g}'
        return float('nan'), float('nan'), info
    if m_lo <= 0.5:
        return lo, m_lo, info
    m_hi, n_hi = med(hi)
    if m_hi > 0.5:   # NaN compares false: an all-capped hi goes to the bisection
        info['n'] = n_hi
        return hi, m_hi, info
    a, b = np.log(lo), np.log(hi)
    for _ in range(50):
        m = 0.5 * (a + b)
        a, b = (m, b) if med(np.exp(m))[0] > 0.5 else (a, m)   # NaN (all capped): look lower
    if np.isnan(med(np.exp(b))[0]):
        info['n'] = med(np.exp(a))[1]
        info['failed'] = (f'no crossing of 0.5: the median stays above it up to s = {np.exp(a):.4g}, where every '
                          f'record becomes capped')
        return float('nan'), float('nan'), info
    s = float(np.exp(0.5 * (a + b)))
    m_s, info['n'] = med(s)
    return s, m_s, info


def cycle_scale_interval(records, box_k: float, confidence: float, n_boot: int = 200, seed: int = 0,
                         lo: float = 1e-6, hi: float = 1e6, pit: bool = True):
    """Bootstrap interval (pairs resampled) of fit_cycle_scale at ``confidence``, and how many resamples
    found no crossing. Those count as an unbounded scale (+inf), so an end at lo, hi or inf means the scale is
    not identified by these pairs."""
    recs = [_CycleRecord(r, box_k) for r in records]
    rng = np.random.default_rng(seed)
    fits = np.array([fit_cycle_scale([recs[k] for k in rng.integers(0, len(recs), len(recs))], box_k, lo, hi, pit)[0]
                     for _ in range(n_boot)])
    n_nan = int(np.sum(np.isnan(fits)))
    fits = np.sort(np.where(np.isnan(fits), np.inf, fits))
    a = (1.0 - confidence) / 2.0   # order statistics (an interpolated quantile is undefined next to inf)
    return float(fits[int(np.floor(a * (n_boot - 1)))]), float(fits[int(np.ceil((1.0 - a) * (n_boot - 1)))]), n_nan


def _stamp(t) -> float:
    """Seconds from a builtin_interfaces Time, an rclpy Time or a number."""
    if hasattr(t, 'sec'):
        return t.sec + t.nanosec * 1e-9
    if hasattr(t, 'nanoseconds'):
        return t.nanoseconds * 1e-9
    return float(t)


# --------------------------------------------------------------------------- the module


def overlap_fn(source: np.ndarray, target: np.ndarray, rho: float, tree=None):
    """f(x) = fraction of source points, placed at pose x in the target frame, with a target
    point within rho. ``tree``: a k-d tree already built on ``target``."""
    tree = cKDTree(target) if tree is None else tree

    def f(x) -> float:
        c, s = np.cos(x[2]), np.sin(x[2])
        q = np.c_[x[0] + c * source[:, 0] - s * source[:, 1], x[1] + s * source[:, 0] + c * source[:, 1]]
        d, _ = tree.query(q, distance_upper_bound=rho)
        return float(np.mean(np.isfinite(d)))
    return f


def thin(points: np.ndarray, rho: float) -> np.ndarray:
    """One point per rho x rho cell."""
    if len(points) == 0:
        return points
    _, idx = np.unique(np.floor(points / rho).astype(np.int64), axis=0, return_index=True)
    return points[idx]


def pcm_min_independent(window: int, confidence: float) -> int:
    """Smallest k with C(window, k) * alpha^k <= alpha, alpha = 1 - confidence.

    PCM accepts a clique only if it holds k loops sharing no sensor data. A wrong clique needs k
    of the window's loops to be wrong at once: each passes the significance test by chance with
    probability alpha, and (the conservative bound) any k of them agree with each other. So
    P(wrong clique) <= C(window, k) alpha^k, and k is the first that brings it to the level the
    whole module works at, alpha. Window 20 at 0.99 gives 3 (k = 2 would be 0.019, k = 3 is
    0.0011). The bound inherits the nominal level of the significance test (known limit there).
    """
    alpha = 1.0 - confidence
    k = 1
    while k < window and comb(int(window), k) * alpha ** k > alpha:
        k += 1
    return k


class LoopClosure:
    """Uncertainty-gated loop closure with PCM. One instance per SLAM node.

    Args:
        fg: FactorGraph (keyframes, ISAM2, factor insertion, Bron-Kerbosch).
        localization: Localization — only its ``point_resolution`` is read (rho = half of it).
        sonar: dict with horizontal_fov, vertical_fov, tilt (rad), range_min, range_max (m).
        confidence: one level for every test here (significance, verification, PCM).
        min_pcm: minimum clique size to accept; None (the node's way) = ``pcm_min_independent``
            of the window and ``confidence``. An explicit value is for offline experiments.
        pcm_window: number of verified candidates kept for PCM. It also sets the derived
            min_pcm (the smallest k with C(window, k) (1 - confidence)^k <= 1 - confidence), so a
            larger window raises k. The window used is raised to min_pcm x source_frames:
            sonar loops of consecutive keyframes share their source clouds, so a window of
            fewer entries can never hold min_pcm independent ones when every keyframe verifies.
        source_frames: keyframes aggregated into each side's cloud.
        null_per_attempt: null draws added per attempt once the pool holds the minimum
            (a compute bound; the first attempt draws the whole minimum).
        cov_scale: measurement covariance = cov_scale x the overlap's inverse Laplace
            information. Fitted without ground truth (``fit_cov_scale`` on ``short_baseline``
            pairs, ``scripts/loop_closure_offline.py --calibrate``); the node's value is
            ``loop.covariance_scale``.
        log: callable for one-line instrumentation (the node passes get_logger().info).
        camera: optional second loop source, a CameraPlaceRecognition
            (core/camera_place_recognition.py): sector(key) -> camera footprint (range_min,
            range_max, bearing_min, bearing_max) in the keyframe frame or None, retrieve(i,
            eligible) -> keys, measure(i, j) -> (gtsam.Pose2 z of i in j's frame, 3x3 covariance,
            inlier count) or None, add_null(i, keys) (registers the retrieved null-only keys),
            ready(), p_value(n), critical(), significant(n), precise(cov) (the measurement can meet
            the loop tolerance at the confidence level). A keyframe without a camera entry is
            no camera candidate. attach_camera() sets it after construction (the node).
        dump_path: if set, every keyframe (stamp, odometry pose, points, altitude, sonar image)
            and every factor pushed to ISAM2 is appended to this file (pickle records), so the
            graph can be rebuilt offline and loop-closure variants compared on identical input
            (scripts/loop_closure_offline.py).
        heading_bias: core/heading_bias.HeadingBiasModel (the node's ``heading_bias.enable``) or None
            (off: every path below as before). On, the prediction's covariance splits in two
            (krit tracks/cov-consistency-design.md §4.3): the gate prior Sigma_rel — the navigation
            model's relative covariance with the heading bias and the DVL scale — sets the chi-square
            gate (6), E[ov] (2) and the measurement covariance's box (5); the search (3) and the null
            draws (4) keep today's independent sum of the keyframe marginals (which hold no bias part:
            FactorGraph stores the Theta-conditional marginal). Before a PCM clique goes in, its new
            loops take a joint chi-square test against the graph's joint marginals (shared Theta and
            path), the DVL scale term and their measurement covariances, chi2_{3N}(confidence); a clique
            that fails gives way to the next in PCM's order, and with none left nothing goes in this time.
        joint_guard, sonar_tolerance, search_prior: offline experiments (scripts/loop_closure_offline.py).
            joint_guard False drops that test; sonar_tolerance (m) adds the camera's precision
            requirement to sonar loops; search_prior True searches with Sigma_rel.
    """

    def __init__(self, fg, localization, sonar: dict, confidence: float = 0.99,
                 min_pcm: Optional[int] = None, pcm_window: int = 20, source_frames: int = 5,
                 null_per_attempt: int = 5, cov_scale: float = 1.0,
                 log: Optional[Callable[[str], None]] = None,
                 dump_path: str = '', camera=None, heading_bias=None, joint_guard: bool = True,
                 sonar_tolerance: Optional[float] = None, search_prior: bool = False):
        self.fg = fg
        self.heading_bias = heading_bias
        self.joint_guard = bool(joint_guard)
        self.sonar_tolerance = sonar_tolerance
        self.search_prior = bool(search_prior)
        self._pcm_jm, self._pcm_ranked = None, []
        self.trace = None   # a list: every sonar attempt's (i, j, ov) (scripts/loop_closure_offline.py --calibrate-loops)
        self.camera = camera
        self.cam_sector, self.cam_samples, self.cam_pending, self.cam_left = {}, {}, [], []
        self.loc = localization
        self.rho = 0.5 * float(getattr(localization, 'point_resolution', 0.5) or 0.5)
        self.half_fov = 0.5 * sonar['horizontal_fov']
        self.sonar = sonar
        self.confidence = confidence
        self.chi2_3 = float(chi2.ppf(confidence, 3))
        self.box_k = float(np.sqrt(self.chi2_3))
        self.null_min = int(np.ceil(1.0 / (1.0 - confidence))) - 1   # 99 at 0.99
        self.null = deque(maxlen=10 * self.null_min)   # memory of the pool (x10: a hand bound)
        self._targets = OrderedDict()   # j -> (window poses, target cloud, k-d tree)
        self.null_per_attempt = max(1, int(null_per_attempt))
        self.cov_scale = float(cov_scale)
        self.pcm_window = int(pcm_window)
        self._min_pcm = None if min_pcm is None else int(min_pcm)
        self.source_frames = max(1, int(source_frames))
        k = pcm_min_independent(self.pcm_window, confidence) if min_pcm is None else int(min_pcm)
        self.queue = deque(maxlen=max(self.pcm_window, k * self.source_frames))   # sonar candidates
        self.cam_queue = deque(maxlen=self.pcm_window)   # camera candidates, a capacity of their own
        self.log = log or _log.info
        self.band = {}        # key -> footprint band (g_min, g_max)
        self.samples = {}     # key -> footprint samples in its own frame
        self.pending = []     # keys whose footprint the vehicle has not left yet
        self.left = []        # keys it has left (eligible targets), ascending
        self.observed_upto = -1
        self.dump_path = dump_path
        self.dumped_keys = 0
        self.dumped_factors = 0
        self.counters = {k: 0 for k in (
            'attempted', 'no_candidate', 'few_points', 'null_warmup', 'no_structure', 'gate_reject',
            'verified', 'retest_drop', 'inserted', 'insert_failed', 'pcm_runs', 'marginals_fallback',
            'error', 'dump_error',
            'cam_no_candidate', 'cam_none', 'cam_null_warmup', 'cam_no_structure', 'cam_gate_reject',
            'cam_imprecise', 'cam_verified', 'cam_inserted')}
        if heading_bias is not None:   # off keeps today's counters (and [INSTR] line) unchanged
            self.counters.update(guard_reject=0, guard_blocked=0)
        if sonar_tolerance is not None:
            self.counters.update(imprecise=0)

    @property
    def min_pcm(self) -> int:
        """PCM's minimum of loops sharing no sensor data: the explicit value, or pcm_min_independent of
        every candidate PCM may hold (the sonar window, plus the camera's when there is a camera)."""
        if self._min_pcm is not None:
            return self._min_pcm
        return pcm_min_independent(self.pcm_window * (2 if self.camera is not None else 1), self.confidence)

    @min_pcm.setter
    def min_pcm(self, value) -> None:
        self._min_pcm = None if value is None else int(value)

    def attach_camera(self, camera) -> None:
        """The camera source, when it is built after the module (the node)."""
        self.camera = camera

    def window(self) -> list:
        """The candidates PCM considers: sonar window, then camera window."""
        return list(self.queue) + list(self.cam_queue)

    # ----------------------------------------------------------------- eligibility
    def _register(self, key: int, altitude) -> None:
        """Footprint of a keyframe: where its sonar actually returned points.

        The ground-range band is the central 90 % (5th-95th percentile) of the keyframe's
        own point ranges — measured, so a mounting that differs from ``sonar.*`` (the v2.7
        FLS returns 12-36 m where tilt 30 deg / vfov 20 deg predicts 6-14 m at 4.7 m
        altitude) does not mislead it. With too few points it falls back to the beam
        geometry of ``sonar.*`` at the current altitude.
        """
        s = self.sonar
        pts = np.asarray(getattr(self.fg.keyframes[key], 'points', np.zeros((0, 2))))
        if len(pts) >= 20:
            r = np.hypot(pts[:, 0], pts[:, 1])
            band = (float(np.percentile(r, 5)), float(np.percentile(r, 95)))
        else:
            band = footprint_band(altitude, s['tilt'], s['vertical_fov'], s['range_min'], s['range_max'])
        self.band[key] = band
        self.samples[key] = footprint_samples(band, self.half_fov)

    def observe(self, altitude) -> None:
        """Register every keyframe added since the last call and update eligibility."""
        kfs = self.fg.keyframes
        for k in range(self.observed_upto + 1, len(kfs)):
            self._register(k, altitude)
            pose_k = kfs[k].pose
            still = []
            for j in self.pending:
                rel = kfs[j].pose.between(pose_k)  # k in j's frame
                c, s = np.cos(rel.theta()), np.sin(rel.theta())
                P = self.samples[k]
                pts = np.c_[rel.x() + c * P[:, 0] - s * P[:, 1], rel.y() + s * P[:, 0] + c * P[:, 1]]
                if in_footprint(pts, self.band[j], self.half_fov).any():
                    still.append(j)
                else:
                    self.left.append(j)
            self.pending = still + [k]
            if self.camera is not None:
                self._observe_camera(k)
            self.observed_upto = k
        self.left.sort()
        self.cam_left.sort()

    def _observe_camera(self, k: int) -> None:
        """The same eligibility for the camera footprint (a keyframe without one never becomes
        a camera candidate, and cannot tell whether earlier footprints have been left)."""
        sector = self.camera.sector(k)
        if sector is None:
            return
        self.cam_sector[k] = tuple(float(v) for v in sector)
        self.cam_samples[k] = sector_samples(self.cam_sector[k])
        kfs = self.fg.keyframes
        still = []
        for j in self.cam_pending:
            rel = kfs[j].pose.between(kfs[k].pose)
            c, s = np.cos(rel.theta()), np.sin(rel.theta())
            P = self.cam_samples[k]
            pts = np.c_[rel.x() + c * P[:, 0] - s * P[:, 1], rel.y() + s * P[:, 0] + c * P[:, 1]]
            (still if in_sector(pts, self.cam_sector[j]).any() else self.cam_left).append(j)
        self.cam_pending = still + [k]

    def camera_candidates(self, i: int):
        """Camera-left keyframes j < i with E[camera-footprint overlap] and Sigma_rel, or None.

        Returns (eligible keys, E[ov] per key, Sigma_rel per key)."""
        if i not in self.cam_samples:
            return None
        eligible = [j for j in self.cam_left if j < i]
        if not eligible:
            return None
        kfs = self.fg.keyframes
        pose_i, cov_i = kfs[i].pose, self._cov(i)
        mus, covs = [], []
        for j in eligible:
            rel = kfs[j].pose.between(pose_i)
            mus.append([rel.x(), rel.y(), rel.theta()])
            covs.append(self._prior_cov(j, i, rel, cov_i))
        mus, covs = np.asarray(mus), np.asarray(covs)
        eov = expected_sector_overlap(self.cam_samples[i], mus, covs, [self.cam_sector[j] for j in eligible])
        return eligible, eov, covs

    def _camera_attempt(self, i: int) -> bool:
        """Keyframe i's camera attempt. The camera-left keyframes split by E[camera ov]: those it
        cannot be seeing (0) are null-only, the rest candidate-only; the camera retrieves its top_k of
        each set alike, so the null passes the same selection as the candidates."""
        t0 = time.perf_counter()
        cc = self.camera_candidates(i)
        queued, drawn = False, 0
        if cc is None:
            self.counters['cam_no_candidate'] += 1
        else:
            eligible, eov, covs = cc
            unseen = [j for j, e in zip(eligible, eov) if e == 0.0]
            drawn = self.camera.add_null(i, self.camera.retrieve(i, unseen))
            at = {j: k for k, j in enumerate(eligible)}
            seen = [j for j, e in zip(eligible, eov) if e > 0.0]
            if not seen:
                self.counters['cam_no_candidate'] += 1
            for j in self.camera.retrieve(i, seen):
                k = at[j]
                queued = self._camera_candidate(self._ctx(i, j, float(eov[k]), covs[k])) or queued
        self.log(f"[LOOPCAM] key={i} stage=time attempt_s={time.perf_counter() - t0:.3f} "
                 f"entry_s={getattr(self.camera, 'last_add_s', 0.0):.3f} "
                 f"dt_img={getattr(self.camera, 'last_dt_img', float('nan')):.3f} "
                 f"null_drawn={drawn} null={len(self.camera.null)}")
        return queued

    # ----------------------------------------------------------------- candidate
    def _cov(self, key: int) -> np.ndarray:
        cov = self.fg.keyframes[key].cov
        return np.asarray(cov) if cov is not None else self.fg._default_covariance()

    def _prior_cov(self, j: int, i: int, rel: gtsam.Pose2, cov_i: np.ndarray) -> np.ndarray:
        """The gate prior of rel = x_j^-1 x_i: today's independent sum, or with the heading-bias state the
        navigation model's relative covariance (core/heading_bias.py)."""
        if self.heading_bias is not None:
            return self.heading_bias.relative_cov(j, i, rel)
        return between_cov(rel, self._cov(j), cov_i)

    def select_candidate(self, i: int):
        """Eligible j with the largest expected footprint overlap, or None.

        Returns (j, E[ov], Sigma_rel, keys with E[ov] = 0) — the last are the null pool's
        source: places the newest keyframe cannot be seeing.
        """
        first_source = i - self.source_frames + 1
        half = self.source_frames // 2
        eligible = [j for j in self.left if j + half < first_source]
        if not eligible:
            return None
        kfs = self.fg.keyframes
        pose_i, cov_i = kfs[i].pose, self._cov(i)
        mus, covs = [], []
        for j in eligible:
            rel = kfs[j].pose.between(pose_i)
            mus.append([rel.x(), rel.y(), rel.theta()])
            covs.append(self._prior_cov(j, i, rel, cov_i))
        mus, covs = np.asarray(mus), np.asarray(covs)
        bands = np.asarray([self.band[j] for j in eligible])
        eov = expected_overlap(self.samples[i], mus, covs, bands, self.half_fov)
        k = int(np.argmax(eov))
        if eov[k] <= 0.0:
            return None
        unseen = [j for j, e in zip(eligible, eov) if e == 0.0]
        return eligible[k], float(eov[k]), covs[k], unseen

    # ----------------------------------------------------------------- registration
    def cloud(self, ref: int, keys) -> np.ndarray:
        """Points of ``keys`` in keyframe ``ref``'s frame (current estimates), thinned at rho."""
        kfs = self.fg.keyframes
        out = []
        for k in keys:
            if 0 <= k < len(kfs):
                rel = kfs[ref].pose.between(kfs[k].pose)
                c, s = np.cos(rel.theta()), np.sin(rel.theta())
                p = np.asarray(kfs[k].points, np.float64)
                if len(p):
                    out.append(np.c_[rel.x() + c * p[:, 0] - s * p[:, 1], rel.y() + s * p[:, 0] + c * p[:, 1]])
        return thin(np.vstack(out), self.rho) if out else np.zeros((0, 2))

    # ponytail: least-recently-used cap on cached target clouds (~50 kB each); a long mission
    # rebuilds the oldest ones on demand. Raise it if profiling shows misses on revisits.
    TARGET_CACHE = 256

    def _target(self, j: int):
        """Target cloud of keyframe j and its k-d tree, reused while every pose of the window is
        unchanged bit for bit (a stored keyframe pose moves only when the graph refreshes it), so
        the result equals cloud(j, target_keys(j)). Most of an attempt's time is null draws whose
        targets are old keyframes: their clouds and trees no longer need rebuilding."""
        kfs = self.fg.keyframes
        keys = tuple(k for k in self.target_keys(j) if 0 <= k < len(kfs))
        poses = tuple((kfs[k].pose.x(), kfs[k].pose.y(), kfs[k].pose.theta()) for k in (j,) + keys)
        hit = self._targets.get(j)
        if hit is not None and hit[0] == poses:
            self._targets.move_to_end(j)
            return hit[1], hit[2]
        cloud = self.cloud(j, keys)
        tree = cKDTree(cloud) if len(cloud) >= 3 else None
        self._targets[j] = (poses, cloud, tree)
        self._targets.move_to_end(j)
        if len(self._targets) > self.TARGET_CACHE:
            self._targets.popitem(last=False)
        return cloud, tree

    def target_keys(self, j: int):
        half = self.source_frames // 2
        return range(j - half, j + half + 1)

    def local_max(self, f, mu: np.ndarray, cov: np.ndarray):
        """Nelder-Mead on -f from the prior mean, initial simplex = the prior's 1-sigma steps.

        xatol rho/4 and maxfev 400 are numerical settings (resolution, compute bound).
        """
        sx = float(np.sqrt(max(cov[0, 0], cov[1, 1])))
        st = float(np.sqrt(cov[2, 2]))
        simplex = np.array([mu, mu + [sx, 0, 0], mu + [0, sx, 0], mu + [0, 0, st]])
        res = minimize(lambda x: -f(x), mu, method='Nelder-Mead',
                       options={'xatol': self.rho / 4, 'fatol': 1e-4, 'initial_simplex': simplex,
                                'maxfev': 400})
        return np.asarray(res.x, float), -float(res.fun)

    def add_null(self, source: np.ndarray, mu: np.ndarray, cov: np.ndarray, unseen, seed: int) -> None:
        """Null draws: the same local search from the same mu against places not in view.

        Each place at most once per attempt. The search is deterministic, so drawing a place
        twice only copies a value; with few places in the warm-up the pool used to be one
        value repeated 99 times (review 12-08 #1).
        """
        if not unseen:
            return
        need = max(self.null_per_attempt, self.null_min - self.null_distinct())
        rng = np.random.default_rng(seed)
        for k in rng.choice(unseen, size=min(need, len(unseen)), replace=False):
            target, tree = self._target(int(k))
            if len(target) >= 3:
                self.null.append(self.local_max(overlap_fn(source, target, self.rho, tree), mu, cov)[1])

    def peak_cov(self, f, z: np.ndarray, source: np.ndarray, cov_prior: np.ndarray) -> np.ndarray:
        """Measurement covariance from the curvature of the overlap at the registration (Laplace):
        cov_scale x the inverse of laplace_information, capped at the prior's chi-square box."""
        return measurement_cov(self.laplace_information(f, z, source), cov_prior, self.cov_scale, self.box_k)

    def laplace_information(self, f, z: np.ndarray, source: np.ndarray) -> np.ndarray:
        """Hessian of g = -log f at z, the overlap's information at scale 1.

        g is an unnormalised negative log-likelihood (no per-point independence is assumed, so
        the information does not grow with the point count; cov_scale carries the size). Its
        Hessian at z in the tangent space (right perturbation, as gtsam's Pose2 factors) by
        central differences, steps rho, rho, rho / median source range — the resolution f is
        computed at. f is floored at one source point (1/N) so a step off the overlap stays
        finite.
        """
        n = max(len(source), 1)
        r_typ = float(np.median(np.hypot(source[:, 0], source[:, 1]))) if len(source) else 1.0
        h = np.array([self.rho, self.rho, self.rho / max(r_typ, self.rho)])
        zp = gtsam.Pose2(*z)

        def g(d):
            p = zp.compose(gtsam.Pose2.Expmap(np.asarray(d, float)))
            return -np.log(max(float(f([p.x(), p.y(), p.theta()])), 1.0 / n))

        g0 = g(np.zeros(3))
        E = np.diag(h)
        H = np.zeros((3, 3))
        for a in range(3):
            H[a, a] = (g(E[a]) - 2.0 * g0 + g(-E[a])) / h[a] ** 2
            for b in range(a + 1, 3):
                H[a, b] = H[b, a] = (g(E[a] + E[b]) - g(E[a] - E[b]) - g(E[b] - E[a]) + g(-E[a] - E[b])) \
                    / (4.0 * h[a] * h[b])
        return H

    def short_baseline(self, i: int, rng: Optional[np.random.Generator] = None):
        """Keyframe i registered against the nearest earlier keyframe it shares no data with — the
        calibration pair of ``fit_cov_scale``.

        j = i - source_frames - source_frames // 2: its target window ends right before i's source
        window. Everything else is a loop attempt's: the same clouds, the same local search with
        the candidate's independent-sum covariance (also the box of measurement_cov). The search
        starts where a loop's would stand: at the graph's prediction moved by a draw from that
        covariance (``rng``) — over a short baseline the prediction is far better than a loop's,
        and a search started on it keeps part of its start (z would agree with the prediction it
        is checked against and the scale would come out too small). Returns (j, z, ov, H at
        scale 1, that covariance, start) or None.
        """
        j = i - self.source_frames - self.source_frames // 2
        kfs = self.fg.keyframes
        if j < 0 or i >= len(kfs):
            return None
        rel = kfs[j].pose.between(kfs[i].pose)
        cov_search = between_cov(rel, self._cov(j), self._cov(i))
        # with the heading-bias state the start is drawn from, and the box set by, the gate prior; the
        # search keeps the independent sum (as a loop attempt's, design §4.3)
        cov_rel = cov_search if self.heading_bias is None else self._prior_cov(j, i, rel, self._cov(i))
        source = self.cloud(i, range(i - self.source_frames + 1, i + 1))
        target, tree = self._target(j)
        if len(source) < 3 or len(target) < 3:
            return None
        if rng is not None:
            rel = rel.compose(gtsam.Pose2.Expmap(rng.multivariate_normal(np.zeros(3), cov_rel)))
        start = np.array([rel.x(), rel.y(), rel.theta()])
        f = overlap_fn(source, target, self.rho, tree)
        x, ov = self.local_max(f, start, cov_rel if self.search_prior else cov_search)
        return j, x, ov, self.laplace_information(f, x, source), cov_rel, start

    # ----------------------------------------------------------------- PCM
    def _path_cov_fn(self):
        """Joint-marginal relative covariance between two keys, or the independent bound."""
        keys = sorted({k for r in self.window() for k in (r.source_key, r.target_key)})
        kfs = self.fg.keyframes
        jm = None
        try:
            marg = gtsam.Marginals(self.fg.isam.getFactorsUnsafe(), self.fg.isam.calculateEstimate())
            kv = gtsam.KeyVector()
            for k in keys:
                kv.append(X(k))
            jm = marg.jointMarginalCovariance(kv)
        except (RuntimeError, IndexError) as e:  # indeterminate system / missing key
            self.counters['marginals_fallback'] += 1
            _log.warning('joint marginals failed, using independent bound: %s', e)
        self._pcm_jm = jm   # the joint guard reads the same joint marginal

        def fn(a: int, b: int):
            rel = kfs[a].pose.between(kfs[b].pose)
            if a == b:
                return rel, np.zeros((3, 3))
            if jm is not None:
                return rel, between_cov(rel, jm.at(X(a), X(a)), jm.at(X(b), X(b)), jm.at(X(a), X(b)))
            if self.heading_bias is not None:   # the navigation model's relative covariance (intended)
                return rel, self.heading_bias.relative_cov(a, b, rel)
            return rel, between_cov(rel, self._cov(a), self._cov(b))
        return fn

    def _null_state(self, r):
        """(pool ready, significant) of a queued candidate against its own sensor's null; one without
        a null statistic (ov None) counts as tested."""
        ov = getattr(r, 'ov', None)
        if ov is None:
            return True, True
        if getattr(r, 'source', 'sonar') == 'camera':
            return self.camera.ready(), self.camera.significant(ov)
        ready = self.null_distinct() >= self.null_min
        return ready, ready and self.significant(ov)

    def tested(self, r) -> bool:
        """A queued candidate PCM may use: inserted, or its sensor's null pool is ready."""
        return r.inserted or self._null_state(r)[0]

    def run_pcm(self):
        """Max clique of pairwise-consistent candidates (indices into window(): sonar, then camera).

        Candidates still waiting for their sensor's null pool (the warm-up) take no part."""
        self.counters['pcm_runs'] += 1
        self._pcm_ranked = []
        win = self.window()
        idx = [k for k, r in enumerate(win) if self.tested(r)]
        q = [win[k] for k in idx]
        if len(q) < self.min_pcm:
            return [], 0
        path = self._path_cov_fn()
        G = defaultdict(list)
        for a in range(len(q)):
            for b in range(a + 1, len(q)):
                ra, rb = q[a], q[b]
                pt, cov_pt = path(rb.target_key, ra.target_key)   # x_tb^-1 x_ta
                ps, cov_ps = path(ra.source_key, rb.source_key)   # x_sa^-1 x_sb
                e, E = pcm_error(ra.estimated_transform, rb.estimated_transform, pt, ps)
                S = pcm_error_cov(E, ra.estimated_transform, ps, ra.cov, rb.cov, cov_pt, cov_ps)
                if mahalanobis2(e, S) <= self.chi2_3:
                    G[a].append(b)
                    G[b].append(a)
        cliques = list(self.fg.find_cliques(G)) if G else []
        if not cliques:
            return [], 0
        if self._guarded():
            # every clique PCM would accept, in its order (a stable sort: the first is max's choice)
            scored = [((self.independent_count([q[k] for k in c]), len(c)), c) for c in cliques]
            self._pcm_ranked = [([idx[k] for k in c], s[0]) for s, c in sorted(scored, key=lambda x: x[0], reverse=True)
                                if s[0] >= self.min_pcm]
        best = max(cliques, key=lambda c: (self.independent_count([q[k] for k in c]), len(c)))
        n = self.independent_count([q[k] for k in best])
        return ([idx[k] for k in best] if n >= self.min_pcm else []), n

    def _guarded(self) -> bool:
        return self.heading_bias is not None and self.joint_guard

    def joint_test(self, loops):
        """Joint chi-square of loops not yet in the graph (records with source_key, target_key,
        estimated_transform, cov): e = [Log(pred_k^-1 z_k)], Sigma_e = A Sigma_X A^T + the DVL scale term
        (cross blocks included: one scale for all) + blkdiag(Sigma_z,k), with Sigma_X the graph's joint
        marginal of their keyframes (PCM's, so Theta's and the shared path's cross terms are in it) and
        A_k = [-Ad(pred_k^-1) on the target, I on the source]. Without the joint marginal: the model's
        block form (core/heading_bias.joint_block_cov). Returns (d2, dof, passes, joint marginal used)."""
        kfs = self.fg.keyframes
        hb = self.heading_bias
        trip = [(r.target_key, r.source_key, kfs[r.target_key].pose.between(kfs[r.source_key].pose)) for r in loops]
        e = np.concatenate([gtsam.Pose2.Logmap(pred.between(r.estimated_transform)) for (_, _, pred), r in zip(trip, loops)])
        n = len(loops)
        jm = self._pcm_jm
        if jm is not None:
            keys = sorted({k for j, i, _ in trip for k in (j, i)})
            at = {k: m for m, k in enumerate(keys)}
            SX = np.block([[np.asarray(jm.at(X(a), X(b))) for b in keys] for a in keys])
            A = np.zeros((3 * n, 3 * len(keys)))
            for m, (j, i, pred) in enumerate(trip):
                A[3 * m:3 * m + 3, 3 * at[j]:3 * at[j] + 3] = -se2_adjoint(pred.inverse())
                A[3 * m:3 * m + 3, 3 * at[i]:3 * at[i] + 3] += np.eye(3)
            S = A @ SX @ A.T + hb.scale_block(trip)
        else:
            S = hb.joint_block_cov(trip)
        for m, r in enumerate(loops):
            S[3 * m:3 * m + 3, 3 * m:3 * m + 3] += np.asarray(r.cov, float)
        d2 = mahalanobis2(e, 0.5 * (S + S.T))
        return d2, 3 * n, d2 <= float(chi2.ppf(self.confidence, 3 * n)), jm is not None

    def _guarded_clique(self, clique, size):
        """The first clique in PCM's order whose new loops pass the joint test; none: ([], 0)."""
        win = self.window()
        for idxs, n in self._pcm_ranked:
            new = [win[k] for k in idxs if not win[k].inserted]
            if not new:
                return idxs, n
            d2, dof, ok, joint = self.joint_test(new)
            self.log(f"[LOOP] guard loops={[(r.source_key, r.target_key) for r in new]} d2={d2:.2f} dof={dof} "
                     f"crit={chi2.ppf(self.confidence, dof):.2f} pass={ok} joint_marginals={joint}")
            if ok:
                return idxs, n
            self.counters['guard_reject'] += 1
        self.counters['guard_blocked'] += 1
        return [], 0

    def independent_count(self, loops) -> int:
        """How many of these loops share no sensor data (greedy, so a lower bound).

        A sonar loop is measured from the source keyframes i-source_frames+1..i and the target
        keyframes j-half..j+half; two sonar loops any of whose windows overlap (source-source,
        target-target, or one's source with the other's target — a third pass closing onto the
        second) are partly the same measurement, so their errors agree whether right or wrong — PCM's
        pairwise test cannot separate them, and min_pcm would be met by one registration
        counted several times (eval-a-r1: five loops from sources 71-75 onto targets 36-37, all
        1-2 m off, formed a clique). A camera loop uses the two keyframes' images; two camera loops
        share data when a keyframe of one and a keyframe of the other see overlapping floor (camera
        footprints overlap at the current estimates — consecutive keyframes do; a keyframe without a
        known footprint is taken as overlapping). Loops from different sensors share no data.
        Disjoint data is not independent error: the same terrain repeated can still mislead disjoint
        windows the same way (known limit).
        """
        half = self.source_frames // 2

        def cam_shares(r, k):
            return any(self._cam_footprints_overlap(a, b)
                       for a in (r.source_key, r.target_key) for b in (k.source_key, k.target_key))

        def windows(r):
            if getattr(r, 'source', 'sonar') == 'sonar':
                return ((r.source_key - self.source_frames + 1, r.source_key),
                        (r.target_key - half, r.target_key + half))
            return (r.source_key, r.source_key), (r.target_key, r.target_key)

        def shares(r, k):
            if getattr(r, 'source', 'sonar') != getattr(k, 'source', 'sonar'):
                return False
            if getattr(r, 'source', 'sonar') == 'camera':
                return cam_shares(r, k)
            return any(a[0] <= b[1] and b[0] <= a[1] for a in windows(r) for b in windows(k))

        kept = []
        for r in sorted(loops, key=lambda r: r.source_key):
            if not any(shares(r, k) for k in kept):
                kept.append(r)
        return len(kept)

    def _cam_footprints_overlap(self, a: int, b: int) -> bool:
        """Whether keyframes a and b see overlapping floor: a sample of a's camera footprint inside
        b's, or b's inside a's, at the current estimates (the eligibility relation of 1)."""
        if a == b:
            return True
        if a not in self.cam_samples or b not in self.cam_samples:
            return True
        kfs = self.fg.keyframes

        def inside(x, y):
            rel = kfs[y].pose.between(kfs[x].pose)
            c, s = np.cos(rel.theta()), np.sin(rel.theta())
            P = self.cam_samples[x]
            pts = np.c_[rel.x() + c * P[:, 0] - s * P[:, 1], rel.y() + s * P[:, 0] + c * P[:, 1]]
            return bool(in_sector(pts, self.cam_sector[y]).any())
        return inside(a, b) or inside(b, a)

    # ----------------------------------------------------------------- one keyframe
    def on_keyframe(self, attempt: bool, altitude) -> bool:
        """Call once per keyframe after the graph update. True if loop factors went in.

        Any failure inside one attempt (a singular covariance, a camera callback's own error)
        drops that attempt and is counted; the loop module must not take the SLAM callback
        down with it.
        """
        try:
            return self._on_keyframe(attempt, altitude)
        except Exception as e:  # noqa: BLE001 — module boundary: count, log, keep the node alive
            self.counters['error'] += 1
            self.log(f"[LOOP] error {type(e).__name__}: {e}")
            return False

    def dump(self, altitude) -> None:
        """Append new keyframes and new ISAM2 factors to dump_path (no-op when unset)."""
        if not self.dump_path:
            return
        import pickle
        recs = []
        kfs = self.fg.keyframes
        for k in range(self.dumped_keys, len(kfs)):
            kf = kfs[k]
            dr = getattr(kf, 'dr_pose', kf.pose)
            img = getattr(kf, 'image', None)
            recs.append(('keyframe', k, _stamp(kf.time), (dr.x(), dr.y(), dr.theta()),
                         (kf.pose.x(), kf.pose.y(), kf.pose.theta()),
                         np.asarray(kf.points, np.float32), altitude,
                         None if img is None else np.asarray(img)))
        factors = self.fg.isam.getFactorsUnsafe()
        for n in range(self.dumped_factors, factors.size()):
            f = factors.at(n)
            if f is None:
                continue
            if self.heading_bias is not None:   # the bias variable's prior and heading factors
                rec = self.heading_bias.dump_record(f)
                if rec is not None:
                    recs.append(rec)
                    continue
            if hasattr(f, 'measured'):    # BetweenFactor
                m = f.measured()
            elif hasattr(f, 'prior'):     # PriorFactor
                m = f.prior()
            else:
                continue
            if not isinstance(m, gtsam.Pose2):  # landmark factors are not part of the dump
                continue
            keys = [gtsam.Symbol(k).index() for k in f.keys()]
            nm = f.noiseModel()
            if isinstance(nm, gtsam.noiseModel.Robust):
                try:
                    cov, robust = robust_parts(f)
                except (ValueError, RuntimeError, np.linalg.LinAlgError):
                    # not a two-key Cauchy factor: kept without its noise, as older dumps did
                    # (the offline rebuild drops it) — the dump must not stop loop closure
                    cov, robust = None, True
            else:
                cov, robust = np.asarray(nm.covariance()), False
                if not np.all(np.isfinite(cov)) and isinstance(nm, gtsam.noiseModel.Diagonal):
                    # a direction left free (zero precision, e.g. odom_heading_sigma's position-only
                    # increment and heading-only prior): covariance() is NaN, keep the precisions (1-D)
                    cov = np.asarray(nm.precisions())
                elif not np.all(np.isfinite(cov)) and np.asarray(nm.information())[2, 2] == 0.0:
                    # a translation-only sequential factor without a kernel (ssm.icp_robust_c 0, heading-bias state)
                    cov = translation_only_record(nm.information())
            recs.append(('factor', type(f).__name__, keys, (m.x(), m.y(), m.theta()), cov, robust))
        with open(self.dump_path, 'ab') as fh:
            for r in recs:
                pickle.dump(r, fh)
        # advanced only after the write: a failed write is retried, not left as a hole
        self.dumped_keys, self.dumped_factors = len(kfs), factors.size()


    def p_value(self, ov: float) -> float:
        """(1 + #{null >= ov}) / (N + 1): the permutation-style p of an observed overlap."""
        null = np.asarray(self.null)
        return float((1.0 + np.sum(null >= ov)) / (len(null) + 1.0))

    def null_distinct(self) -> int:
        return int(np.unique(np.asarray(self.null)).size)

    def significant(self, ov: float) -> bool:
        """p <= 1 - confidence, tested only once the pool holds null_min distinct values."""
        return self.null_distinct() >= self.null_min and self.p_value(ov) <= 1.0 - self.confidence

    def _on_keyframe(self, attempt: bool, altitude) -> bool:
        try:
            self.dump(altitude)
        except Exception as e:  # noqa: BLE001 — a dump problem must not switch loop closure off
            self.counters['dump_error'] += 1
            self.log(f"[LOOP] dump_error {type(e).__name__}: {e}")
        self.observe(altitude)
        if not attempt or not self.fg.keyframes:
            return False
        i = self.fg.current_key - 1
        self.counters['attempted'] += 1
        queued = False
        cand = self.select_candidate(i)
        if cand is None:
            self.counters['no_candidate'] += 1
            self.log(f"[LOOP] key={i} src_t={_stamp(self.fg.keyframes[i].time):.3f} stage=no_candidate "
                     f"eligible={len(self.left)}")
        else:
            j, eov, cov_rel, unseen = cand
            queued = self._sonar_candidate(self._ctx(i, j, eov, cov_rel), unseen)
        if self.camera is not None:
            queued = self._camera_attempt(i) or queued
        return self._pcm_and_insert() if queued else False

    def _ctx(self, i: int, j: int, eov: float, cov_rel: np.ndarray):
        kfs = self.fg.keyframes
        src_t, tgt_t = _stamp(kfs[i].time), _stamp(kfs[j].time)
        prior = kfs[j].pose.between(kfs[i].pose)
        pr = f"pred={prior.x():.3f},{prior.y():.3f},{prior.theta():.4f} " \
             f"sp={np.sqrt(cov_rel[0, 0]):.3f},{np.sqrt(cov_rel[1, 1]):.3f},{np.sqrt(cov_rel[2, 2]):.4f}"
        head = f"key={i} tgt={j} src_t={src_t:.3f} tgt_t={tgt_t:.3f} eov={eov:.3f}"
        cov_search = cov_rel
        if self.heading_bias is not None:   # the search keeps today's independent sum (design §4.3, F2)
            if not self.search_prior:
                cov_search = between_cov(prior, self._cov(j), self._cov(i))
            pr += f" ss={np.sqrt(cov_search[0, 0]):.3f},{np.sqrt(cov_search[1, 1]):.3f},{np.sqrt(cov_search[2, 2]):.4f}"
        return SimpleNamespace(i=i, j=j, prior=prior, cov_rel=cov_rel, cov_search=cov_search, head=head, pr=pr,
                               src_t=src_t, tgt_t=tgt_t)

    def _gate(self, ctx, z: gtsam.Pose2, cov: np.ndarray):
        """d^2 of a measurement against the graph prediction and whether it passes chi2_3."""
        e = gtsam.Pose2.Logmap(ctx.prior.between(z))
        d2 = mahalanobis2(e, ctx.cov_rel + cov)
        return d2, d2 <= self.chi2_3

    def _queue(self, ctx, z: gtsam.Pose2, cov: np.ndarray, ov, source: str) -> None:
        (self.cam_queue if source == 'camera' else self.queue).append(SimpleNamespace(source_key=ctx.i, target_key=ctx.j, estimated_transform=z, cov=cov,
                                          inserted=False, src_t=ctx.src_t, tgt_t=ctx.tgt_t, ov=ov, source=source))

    def _camera_candidate(self, ctx) -> bool:
        """One retrieved keyframe: the camera's registration, its inlier count against the camera
        null (waiting untested, like a sonar candidate, while the pool is short), then the shared
        chi2 gate and PCM window. Logged as [LOOPCAM] so the sonar attempt line stays one per attempt.
        """
        m = self.camera.measure(ctx.i, ctx.j)
        if m is None:
            self.counters['cam_none'] += 1
            return False
        z, cov, n = m[0], np.asarray(m[1], float), int(m[2])
        zs = f"z={z.x():.3f},{z.y():.3f},{z.theta():.4f} inl={n} " \
             f"sz={np.sqrt(cov[0, 0]):.3f},{np.sqrt(cov[1, 1]):.3f},{np.sqrt(cov[2, 2]):.4f}"
        warm = not self.camera.ready()
        if warm:
            st = f"null={len(self.camera.null)}"
        else:
            st = f"p={self.camera.p_value(n):.4f} crit={self.camera.critical()}"
            if not self.camera.significant(n):
                self.counters['cam_no_structure'] += 1
                self.log(f"[LOOPCAM] {ctx.head} stage=no_structure {st} {zs} {ctx.pr}")
                return False
        d2, ok = self._gate(ctx, z, cov)
        if not ok:
            self.counters['cam_gate_reject'] += 1
            self.log(f"[LOOPCAM] {ctx.head} stage=gate_reject d2={d2:.2f} {st} {zs} {ctx.pr}")
            return False
        if not self.camera.precise(cov):
            self.counters['cam_imprecise'] += 1
            self.log(f"[LOOPCAM] {ctx.head} stage=imprecise d2={d2:.2f} {st} {zs} {ctx.pr}")
            return False
        self.counters['cam_null_warmup' if warm else 'cam_verified'] += 1
        self.log(f"[LOOPCAM] {ctx.head} stage={'deferred' if warm else 'verified'} d2={d2:.2f} {st} {zs} {ctx.pr}")
        self._queue(ctx, z, cov, n, 'camera')
        return True

    def _sonar_candidate(self, ctx, unseen) -> bool:
        i, j, head, pr = ctx.i, ctx.j, '[LOOP] ' + ctx.head, ctx.pr
        if self.heading_bias is not None:   # the null's source count per attempt (design §4.5, T24)
            pr += f" null_src={len(unseen)}"
        mu = np.array([ctx.prior.x(), ctx.prior.y(), ctx.prior.theta()])
        source = self.cloud(i, range(i - self.source_frames + 1, i + 1))
        target, tree = self._target(j)
        if len(source) < 3 or len(target) < 3:
            self.counters['few_points'] += 1
            self.log(f"{head} stage=few_points src={len(source)} tgt={len(target)} {pr}")
            return False
        f = overlap_fn(source, target, self.rho, tree)
        x, ov = self.local_max(f, mu, ctx.cov_search)
        z = gtsam.Pose2(*x)
        self.add_null(source, mu, ctx.cov_search, unseen, seed=i * 100003 + j)
        null = np.asarray(self.null)
        if self.trace is not None:   # offline calibration: every sonar attempt, tested afterwards
            self.trace.append((i, j, float(ov)))
        zs = f"z={z.x():.3f},{z.y():.3f},{z.theta():.4f} ov={ov:.3f}"
        warm = self.null_distinct() < self.null_min   # tested later, against the ready pool
        if warm:
            st = f"null={len(null)} distinct={self.null_distinct()}"
        else:
            p = self.p_value(ov)
            crit = float(np.quantile(null, self.confidence))
            st = f"p={p:.4f} crit={crit:.3f} null_med={np.median(null):.3f}"
            if not self.significant(ov):
                self.counters['no_structure'] += 1
                self.log(f"{head} stage=no_structure {st} {zs} {pr}")
                return False
        cov = self.peak_cov(f, x, source, ctx.cov_rel)
        d2, ok = self._gate(ctx, z, cov)
        zs += f" sz={np.sqrt(cov[0, 0]):.3f},{np.sqrt(cov[1, 1]):.3f},{np.sqrt(cov[2, 2]):.4f}"
        if not ok:
            self.counters['gate_reject'] += 1
            self.log(f"{head} stage=gate_reject d2={d2:.2f} {st} {zs} {pr}")
            return False
        if self.sonar_tolerance is not None:   # offline experiment: the camera's precision requirement
            from stonefish_slam.core.camera_place_recognition import meets_tolerance
            if not meets_tolerance(cov[:2, :2], self.sonar_tolerance, self.confidence):
                self.counters['imprecise'] += 1
                self.log(f"{head} stage=imprecise d2={d2:.2f} {st} {zs} {pr}")
                return False
        stage = 'deferred' if warm else 'verified'
        self.counters['null_warmup' if warm else 'verified'] += 1
        self.log(f"{head} stage={stage} d2={d2:.2f} {st} {zs} {pr}")
        self._queue(ctx, z, cov, ov, 'sonar')
        return True

    def _pcm_and_insert(self) -> bool:
        # Re-test the waiting candidates against their sensor's pool as it is now: one verified
        # early was tested against the first ~100 null draws only, one deferred in the warm-up
        # not at all. Before the pool is ready they wait (run_pcm leaves them out).
        def keep(r):
            ready, significant = self._null_state(r)
            return r.inserted or not ready or significant

        def retest(q):
            kept = [r for r in q if keep(r)]
            if len(kept) < len(q):
                self.counters['retest_drop'] += len(q) - len(kept)
                self.log(f"[LOOP] retest dropped={[(r.source_key, r.target_key) for r in q if r not in kept]}")
            return deque(kept, maxlen=q.maxlen)
        self.queue, self.cam_queue = retest(self.queue), retest(self.cam_queue)
        clique, size = self.run_pcm()
        if clique and self._guarded():
            clique, size = self._guarded_clique(clique, size)
        kfs = self.fg.keyframes
        win = self.window()
        new = [win[idx] for idx in clique if not win[idx].inserted]
        pending = self.fg.graph.size()
        try:
            for r in new:
                self.fg.add_icp_factor(r.source_key, r.target_key, r.estimated_transform, r.cov, robust=True)
        except Exception:
            # Factors added so far would wait for the next keyframe's update_graph while their
            # candidates stay un-inserted: the next PCM would add them a second time.
            self.fg.graph.resize(pending)
            raise
        # A loop moves old poses: push the factors and refresh every keyframe, not only
        # FactorGraph.update_graph's trailing window. A failed ISAM2 update drops the pending
        # factors (FactorGraph returns False): then nothing went in and the candidates stay.
        if new and self.fg.update_graph() is False:
            self.counters['insert_failed'] += len(new)
            self.log(f"[LOOP] insert_failed n={len(new)} (ISAM2 update failed, factors dropped)")
            self.log(f"[LOOP] pcm window={len(win)} clique={size} inserted=0")
            return False
        for r in new:
            kfs[r.source_key].constraints.append((r.target_key, r.estimated_transform))
            r.inserted = True
            self.fg.pcm_inserted_count += 1
            if r.source == 'camera':
                self.counters['cam_inserted'] += 1
            self.log(f"[LOOP] insert key={r.source_key} tgt={r.target_key} src_t={r.src_t:.3f} "
                     f"tgt_t={r.tgt_t:.3f} z={r.estimated_transform.x():.3f},"
                     f"{r.estimated_transform.y():.3f},{r.estimated_transform.theta():.4f} source={r.source}")
        self.log(f"[LOOP] pcm window={len(win)} clique={size} inserted={len(new)}")
        if not new:
            return False
        self.counters['inserted'] += len(new)
        values = self.fg.isam.calculateEstimate()
        for k in range(len(kfs)):
            if values.exists(X(k)):
                kfs[k].update(values.atPose2(X(k)))
        return True
