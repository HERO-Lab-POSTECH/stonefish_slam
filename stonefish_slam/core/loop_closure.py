"""Probabilistic loop closure for the forward-looking-sonar pose graph.

Replaces the hand gates of the legacy NSSM path (``SLAMNode.add_nonsequential_scan_matching``)
with tests derived from the pose uncertainty, at one confidence level shared with PCM:

1. **Eligibility** — a past keyframe j can close a loop only after the vehicle's sonar
   footprint has left j's footprint entirely once (estimated poses). This replaces the
   ``min_st_sep`` keyframe count: "came back" is the definition itself. A footprint is the
   range band the keyframe's own points span (central 90 %) over the horizontal FOV.
2. **Candidate** — for every eligible j, the expected footprint overlap E[ov] between the
   newest keyframe i and j under the relative-pose distribution N(mu, Sigma) (unscented
   sigma points). The j with the largest E[ov] is tried; E[ov] == 0 means no attempt.
3. **Initialisation** — the existing SHGO global search, inside the chi-square box of
   Sigma instead of +-5 sigma.
4. **Registration and covariance** — multi-start ICP + MinCovDet sample covariance, fitted
   in the SE(2) tangent space so opposite-heading loops (theta near +-pi) do not wrap
   (``LoopClosure.icp_sample_cov``; ``Localization.compute_icp_with_cov`` fits raw angles).
5. **Verification** — Mahalanobis test of the ICP result against the graph prediction,
   d^2 = e^T (Sigma_prior + Sigma_icp)^-1 e <= chi2_3(confidence); replaces the 5 m / 30 deg
   and overlap-count gates. Then a permutation test that the overlap at the result comes
   from shared world structure and not from the sonar fan's shape (``structure_test``),
   at the same confidence.
6. **Consistency** — PCM (Mangelson et al., ICRA 2018) with the paper's error covariance:
   both measurements plus the two path covariances (target-target and source-source),
   taken from the joint marginals of the iSAM2 graph. The window counts candidates, so
   it no longer collapses when ``nssm.try_interval`` > 1.

Ground truth is never read here: inputs are keyframe estimates, their marginal
covariances, the sonar points and the altimeter.
"""

from __future__ import annotations

import logging
import time
from collections import defaultdict, deque
from typing import Callable, Optional

import gtsam
import numpy as np
from scipy.optimize import shgo
from scipy.stats import chi2
from sklearn.covariance import MinCovDet

from stonefish_slam.core.types import STATUS, ICPResult, InitializationResult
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


def _stamp(t) -> float:
    """Seconds from a builtin_interfaces Time, an rclpy Time or a number."""
    if hasattr(t, 'sec'):
        return t.sec + t.nanosec * 1e-9
    if hasattr(t, 'nanoseconds'):
        return t.nanoseconds * 1e-9
    return float(t)


# --------------------------------------------------------------------------- the module
class LoopClosure:
    """Uncertainty-gated loop closure with PCM. One instance per SLAM node.

    Args:
        fg: FactorGraph (keyframes, ISAM2, factor insertion, Bron-Kerbosch).
        localization: Localization (point aggregation, SHGO cost, multi-start ICP).
        sonar: dict with horizontal_fov, vertical_fov, tilt (rad), range_min, range_max (m).
        confidence: one level for every chi-square test here (search box, verification, PCM).
        min_pcm: minimum clique size to accept (kept from the legacy path, finding/048).
        pcm_window: number of verified candidates kept for PCM (a compute bound for the
            max-clique search, not a decision threshold).
        source_frames: keyframes aggregated into each side's cloud.
        cov_samples: multi-start ICP runs for the sample covariance.
        log: callable for one-line instrumentation (the node passes get_logger().info).
        dump_path: if set, every keyframe (stamp, odometry pose, points, altitude, sonar image)
            and every
            factor pushed to ISAM2 is appended to this file (pickle records), so the graph can
            be rebuilt offline and loop-closure variants compared on identical input
            (scripts/loop_closure_offline.py).
    """

    def __init__(self, fg, localization, sonar: dict, confidence: float = 0.99,
                 min_pcm: int = 4, pcm_window: int = 10, source_frames: int = 5,
                 cov_samples: int = 30, log: Optional[Callable[[str], None]] = None,
                 dump_path: str = ''):
        self.fg = fg
        self.loc = localization
        self.half_fov = 0.5 * sonar['horizontal_fov']
        self.sonar = sonar
        self.confidence = confidence
        self.chi2_3 = float(chi2.ppf(confidence, 3))
        self.box_k = float(np.sqrt(self.chi2_3))
        self.min_pcm = int(min_pcm)
        self.queue = deque(maxlen=max(int(pcm_window), int(min_pcm)))
        self.source_frames = max(1, int(source_frames))
        self.cov_samples = int(cov_samples)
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
            'attempted', 'no_candidate', 'init_fail', 'icp_fail', 'gate_reject', 'no_structure',
            'verified', 'inserted', 'pcm_runs', 'marginals_fallback', 'error')}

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
            self.observed_upto = k
        self.left.sort()

    # ----------------------------------------------------------------- candidate
    def _cov(self, key: int) -> np.ndarray:
        cov = self.fg.keyframes[key].cov
        return np.asarray(cov) if cov is not None else self.fg._default_covariance()

    def select_candidate(self, i: int):
        """Eligible j with the largest expected footprint overlap, or None."""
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
            covs.append(between_cov(rel, self._cov(j), cov_i))
        mus, covs = np.asarray(mus), np.asarray(covs)
        bands = np.asarray([self.band[j] for j in eligible])
        eov = expected_overlap(self.samples[i], mus, covs, bands, self.half_fov)
        k = int(np.argmax(eov))
        if eov[k] <= 0.0:
            return None
        return eligible[k], float(eov[k]), covs[k]

    # ----------------------------------------------------------------- registration
    def _initialize(self, i: int, j: int, cov_rel: np.ndarray) -> InitializationResult:
        loc, kfs = self.loc, self.fg.keyframes
        ret = InitializationResult()
        ret.status = STATUS.SUCCESS
        ret.source_key, ret.target_key = i, j
        ret.source_pose, ret.target_pose = kfs[i].pose, kfs[j].pose
        ret.estimated_source_pose = ret.source_pose
        ret.cov = cov_rel
        ret.source_points = loc.get_points(range(i, max(i - self.source_frames, -1), -1), i)
        # Same aggregation size on both sides. select_candidate keeps j + half before the
        # first source frame, so the two clouds never share a keyframe.
        half = self.source_frames // 2
        ret.target_points = loc.get_points(range(max(0, j - half), j + half + 1), j)
        if len(ret.source_points) < 3 or len(ret.target_points) < 3:
            ret.status = STATUS.NOT_ENOUGH_POINTS
            ret.status.description = f"source {len(ret.source_points)} target {len(ret.target_points)}"
            return ret
        t_std = np.sqrt(np.max(np.linalg.eigvalsh(cov_rel[:2, :2])))
        r_std = np.sqrt(cov_rel[2, 2])
        stds = np.array([t_std, t_std, r_std])
        bounds = np.c_[-self.box_k * stds, self.box_k * stds]
        subroutine, samples = loc.get_matching_cost_subroutine1(
            ret.source_points, ret.source_pose, ret.target_points, ret.target_pose, cov_rel)
        n, iters, ftol = loc.nssm_params.initialization_params
        result = shgo(func=subroutine, bounds=bounds, n=n, iters=iters, sampling_method='sobol',
                      minimizer_kwargs={'options': {'ftol': ftol}})
        if not result.success:
            ret.status = STATUS.INITIALIZATION_FAILURE
            ret.status.description = str(result.message)
            return ret
        ret.estimated_source_pose = ret.source_pose.compose(gtsam.Pose2(*result.x))
        ret.source_pose_samples = np.array(samples)
        return ret

    def icp_sample_cov(self, source: np.ndarray, target: np.ndarray, guesses):
        """Multi-start ICP; mean and covariance of the converged results on SE(2).

        ``Localization.compute_icp_with_cov`` fits MinCovDet to raw (x, y, theta): for a loop
        seen with opposite headings theta sits near +-pi, the samples straddle the wrap and
        the fitted mean angle lands anywhere in between (measured: 112 deg off on the
        end-to-end test, translation still right) with a variance that lets it through
        every chi-square test. Here every sample is a tangent vector Log(ref^-1 T) at the
        best-cost start ref, so nothing wraps; the mean is ref Exp(m) and the covariance is
        moved to the mean's tangent space. Same 2 s budget and the same floor
        (``slam_icp_noise``) as the legacy function.

        Returns (message, Pose2 or None, 3x3 covariance or None).
        """
        src, tgt = np.asarray(source, np.float32), np.asarray(target, np.float32)
        samples, start = [], time.time()
        for g in guesses:
            msg, T = self.loc.icp.compute(src, tgt, g.matrix())
            if msg == 'success':
                samples.append(gtsam.Pose2(float(T[0, 2]), float(T[1, 2]), float(np.arctan2(T[1, 0], T[0, 0]))))
            if time.time() - start >= 2.0:
                break
        if len(samples) < 5:
            return 'Too few samples for covariance computation', None, None
        ref = samples[0]
        xi = np.array([gtsam.Pose2.Logmap(ref.between(s)) for s in samples])
        try:
            fit = MinCovDet(store_precision=False, support_fraction=0.8).fit(xi)
        except (ValueError, np.linalg.LinAlgError):
            return 'Failed to calculate covariance', None, None
        step = gtsam.Pose2.Expmap(fit.location_)
        A = se2_adjoint(step.inverse())
        cov = A @ fit.covariance_ @ A.T
        floor = np.diag(self.loc.icp_odom_sigmas) ** 2
        if np.linalg.det(cov) < np.linalg.det(floor):
            cov = floor
        return 'success', ref.compose(step), 0.5 * (cov + cov.T)

    def structure_test(self, source: np.ndarray, target: np.ndarray, z: gtsam.Pose2, seed: int):
        """Is the alignment driven by shared world structure, or by the footprint shape alone?

        Two dense clouds that each fill the sonar fan overlap well wherever the fans overlap,
        so ICP can lock onto the fan shape (measured on v2.7: ~13,000 points per keyframe,
        88 % of them in body-frame cells occupied in over a quarter of all keyframes; every
        loop PCM accepted was 2-10 m off). Permutation test: keep each target point's range
        and redraw its bearing uniformly over the target's bearing span — the fan shape and
        the point density stay, the world structure goes. ICP from the same pose z on each
        permuted target gives the null overlaps. p = (1 + #{null >= observed}) / (K + 1)
        with K = 1/(1 - confidence) - 1, the fewest draws that can reach p = 1 - confidence.

        Returns (p, observed overlap fraction, median null overlap fraction).
        """
        src, tgt = np.asarray(source, np.float32), np.asarray(target, np.float32)
        n = max(len(src), 1)
        m_obs = self.loc.get_overlap(src, tgt, source_pose=z) / n
        r = np.hypot(tgt[:, 0], tgt[:, 1])
        b = np.arctan2(tgt[:, 1], tgt[:, 0])
        rng = np.random.default_rng(seed)
        k_draws = int(np.ceil(1.0 / (1.0 - self.confidence))) - 1
        null = []
        for _ in range(k_draws):
            bp = rng.uniform(b.min(), b.max(), size=len(b))
            perm = np.c_[r * np.cos(bp), r * np.sin(bp)].astype(np.float32)
            msg, T = self.loc.icp.compute(src, perm, z.matrix())
            pose = gtsam.Pose2(float(T[0, 2]), float(T[1, 2]), float(np.arctan2(T[1, 0], T[0, 0]))) \
                if msg == 'success' else z
            null.append(self.loc.get_overlap(src, perm, source_pose=pose) / n)
        null = np.asarray(null)
        return (1.0 + np.sum(null >= m_obs)) / (k_draws + 1.0), float(m_obs), float(np.median(null))

    # ----------------------------------------------------------------- PCM
    def _path_cov_fn(self):
        """Joint-marginal relative covariance between two keys, or the independent bound."""
        keys = sorted({k for r in self.queue for k in (r.source_key, r.target_key)})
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

        def fn(a: int, b: int):
            rel = kfs[a].pose.between(kfs[b].pose)
            if a == b:
                return rel, np.zeros((3, 3))
            if jm is not None:
                return rel, between_cov(rel, jm.at(X(a), X(a)), jm.at(X(b), X(b)), jm.at(X(a), X(b)))
            return rel, between_cov(rel, self._cov(a), self._cov(b))
        return fn

    def run_pcm(self):
        """Max clique of pairwise-consistent candidates in the window (indices into queue)."""
        self.counters['pcm_runs'] += 1
        q = list(self.queue)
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
        best = max(cliques, key=len)
        return (best if len(best) >= self.min_pcm else []), len(best)

    # ----------------------------------------------------------------- one keyframe
    def on_keyframe(self, attempt: bool, altitude) -> bool:
        """Call once per keyframe after the graph update. True if loop factors went in.

        A numerical failure inside one attempt (singular covariance, SHGO/ICP errors) drops
        that attempt and is counted; it must not take the SLAM callback down with it.
        """
        try:
            return self._on_keyframe(attempt, altitude)
        except (np.linalg.LinAlgError, ValueError, RuntimeError, OSError) as e:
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
        self.dumped_keys = len(kfs)
        factors = self.fg.isam.getFactorsUnsafe()
        for n in range(self.dumped_factors, factors.size()):
            f = factors.at(n)
            if f is None:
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
            robust = isinstance(nm, gtsam.noiseModel.Robust)
            cov = None if robust else np.asarray(nm.covariance())
            recs.append(('factor', type(f).__name__, keys, (m.x(), m.y(), m.theta()), cov, robust))
        self.dumped_factors = factors.size()
        with open(self.dump_path, 'ab') as fh:
            for r in recs:
                pickle.dump(r, fh)

    def _on_keyframe(self, attempt: bool, altitude) -> bool:
        self.dump(altitude)
        self.observe(altitude)
        if not attempt or not self.fg.keyframes:
            return False
        i = self.fg.current_key - 1
        self.counters['attempted'] += 1
        kfs = self.fg.keyframes
        src_t = _stamp(kfs[i].time)
        cand = self.select_candidate(i)
        if cand is None:
            self.counters['no_candidate'] += 1
            self.log(f"[LOOP] key={i} src_t={src_t:.3f} stage=no_candidate eligible={len(self.left)}")
            return False
        j, eov, cov_rel = cand
        tgt_t = _stamp(kfs[j].time)
        head = f"[LOOP] key={i} tgt={j} src_t={src_t:.3f} tgt_t={tgt_t:.3f} eov={eov:.3f}"
        prior = kfs[j].pose.between(kfs[i].pose)
        pr = f"pred={prior.x():.3f},{prior.y():.3f},{prior.theta():.4f} " \
             f"sp={np.sqrt(cov_rel[0, 0]):.3f},{np.sqrt(cov_rel[1, 1]):.3f},{np.sqrt(cov_rel[2, 2]):.4f}"
        init = self._initialize(i, j, cov_rel)
        if not init.status:
            self.counters['init_fail'] += 1
            self.log(f"{head} stage=init_fail why={init.status.description} {pr}")
            return False
        ret = ICPResult(init, use_samples=True)
        guesses = (ret.initial_transforms or [])[: self.cov_samples]
        msg, z, cov = self.icp_sample_cov(ret.source_points, ret.target_points, guesses)
        if msg != 'success':
            self.counters['icp_fail'] += 1
            self.log(f"{head} stage=icp_fail why={msg} {pr}")
            return False
        ret.estimated_transform, ret.cov = z, np.asarray(cov)
        e = gtsam.Pose2.Logmap(prior.between(z))
        d2 = mahalanobis2(e, cov_rel + ret.cov)
        zs = f"z={z.x():.3f},{z.y():.3f},{z.theta():.4f} " \
             f"sz={np.sqrt(ret.cov[0, 0]):.3f},{np.sqrt(ret.cov[1, 1]):.3f},{np.sqrt(ret.cov[2, 2]):.4f}"
        if d2 > self.chi2_3:
            self.counters['gate_reject'] += 1
            self.log(f"{head} stage=gate_reject d2={d2:.2f} {zs} {pr}")
            return False
        p, m_obs, m_null = self.structure_test(ret.source_points, ret.target_points, z, seed=i * 100003 + j)
        st = f"p={p:.3f} ov={m_obs:.3f} ov_null={m_null:.3f}"
        if p > 1.0 - self.confidence:
            self.counters['no_structure'] += 1
            self.log(f"{head} stage=no_structure d2={d2:.2f} {st} {zs} {pr}")
            return False
        self.counters['verified'] += 1
        self.log(f"{head} stage=verified d2={d2:.2f} {st} {zs} {pr}")
        ret.src_t, ret.tgt_t = src_t, tgt_t
        self.queue.append(ret)
        clique, size = self.run_pcm()
        inserted = 0
        for idx in clique:
            r = self.queue[idx]
            if r.inserted:
                continue
            self.fg.add_icp_factor(r.source_key, r.target_key, r.estimated_transform, r.cov, robust=True)
            kfs[r.source_key].constraints.append((r.target_key, r.estimated_transform))
            r.inserted = True
            inserted += 1
            self.fg.pcm_inserted_count += 1
            self.log(f"[LOOP] insert key={r.source_key} tgt={r.target_key} src_t={r.src_t:.3f} "
                     f"tgt_t={r.tgt_t:.3f} z={r.estimated_transform.x():.3f},"
                     f"{r.estimated_transform.y():.3f},{r.estimated_transform.theta():.4f}")
        self.log(f"[LOOP] pcm window={len(self.queue)} clique={size} inserted={inserted}")
        if not inserted:
            return False
        self.counters['inserted'] += inserted
        # A loop moves old poses: push the factors and refresh every keyframe, not only
        # FactorGraph.update_graph's trailing window.
        self.fg.update_graph()
        values = self.fg.isam.calculateEstimate()
        for k in range(len(kfs)):
            if values.exists(X(k)):
                kfs[k].update(values.atPose2(X(k)))
        return True
