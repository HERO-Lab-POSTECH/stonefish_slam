"""Camera place recognition — the loop module's second source next to the sonar (core/loop_closure.py).

Over a flat floor the forward-looking sonar re-observes no points and closes almost nothing
(tracks/loop.md §12.7); the camera sees the floor's texture. Per keyframe, from the left image,
the altitude and the vehicle's roll and pitch (no ground truth, no scene model):

1. **Retrieval** — ORB bag of words: the image's descriptors quantised on a vocabulary trained on a
   different recording (``scripts/train_camera_vocabulary.py``), tf-idf weights, DBoW2's L1 score.
   The ``top_k`` best-scoring keyframes of a set are verified (``top_k`` is a compute bound).
2. **Registration** — the left image remapped onto the level floor at the altitude and turned by the
   roll and pitch (a bird's-eye image, ``GroundImage``); ORB on it gives floor points in metres, body
   frame. The level floor at the DVL altitude is right below the vehicle only: where the floor in view
   (2-14 m ahead) lies higher or lower — a structure, a slope — the image's points are scaled about the
   camera's nadir c by k = h_DVL / h_view (a point h_view below the camera, drawn on the plane h_DVL below
   it, lands h_DVL / h_view as far from the nadir), a different k per image (tracks/camera-loop.md §10.3: the
   error of a rigid fit followed that scale, Spearman 0.85, not the inliers' spread). So the fit is a
   similarity about c, b - c = s R (a - c) + tau, and the scale is a nuisance: RANSAC (similarity
   model) on cross-checked matches, whose inlier count is the significance statistic (3), then a
   least-squares similarity refit (Umeyama 1991) on its inliers and again on its own inliers within the
   gate. The pose is the rigid part with the relative scale s = k_j / k_i split evenly — log k_j = log s
   / 2, the posterior mean when log k is independent and alike in the two images: theta, t = tau /
   sqrt(s) - R c + c. The gate is sqrt(chi2_2(confidence)) x ``ground_sigma``, the loop module's level.
   ``ground_sigma`` is the floor-point noise, fitted without ground truth: consecutive keyframes, their
   dead-reckoning relative pose, Gaussian + uniform mixture by EM (``ground_residuals`` / ``em_sigma``).
3. **Significance** — the inlier count against an empirical null. The loop module splits the
   eligible keyframes by their expected camera-footprint overlap under the graph's relative-pose
   distribution: those with overlap 0 (the vehicle cannot be seeing them) are null-only, the others
   candidate-only. Both sets go through the same retrieval (top_k of each), so a null draw is what a
   candidate would be if the place were not the same; each pair is drawn once.
   p = (1 + #{null >= n}) / (N + 1) <= alpha, tested once N >= 1/alpha - 1, with
   alpha = (1 - confidence) / top_k — the Bonferroni share of one keyframe's top_k tests at the level
   the loop module works at. Known limit: the pool mixes queries and their unseen sets (unseen places
   are mostly older and farther), so the draws are not exchangeable with one query's candidates and
   the level is nominal, as for the sonar.
   Until the run's own pool holds that minimum, the test uses a prior pool carried over from the
   calibration recordings (``null_prior``: the same draws of the calibration runs, pooled), so the camera
   does not idle through its first ~100 keyframes; then the run's own pool. Checked on the calibration
   recordings: one recording's draws against the other two's pool, 2 of 1,292 significant (0.0015 at
   alpha 0.002) — tracks/camera-loop.md §10.4. Known limit: exchangeability with an unseen scene. The pool
   is stored with the conditions it was drawn under (``null_conditions``: inlier gate, top_k, vocabulary,
   ORB feature count, bird's-eye grid) and refused when they differ from the run's (``load_null_prior``).
4. **Covariance** — ``cov_scale`` x ground_sigma^2 x (J^T J / n)^-1 of the 4-parameter similarity fit
   (tau, theta, log s) at its inliers, mapped to the pose (t, theta) with the scale marginalised, plus
   the even split's own uncertainty: Var(log k_j | s) = ``scale_sigma``^2 / 2 along dt / dlog k_j =
   -tau / sqrt(s) — it grows with the distance between the two camera positions. The inliers' layout
   gives the shape, the information does not grow with their count (floor-point errors are not
   independent — they grow with range, along-track, camera-core Q3), ``cov_scale`` carries the size.
   Both numbers are fitted without ground truth (scripts/camera_calibration_pool.py,
   ``fit_camera_covariance``): the two terms' shapes from the spread (MAD) of log s over the camera
   candidates that pass the null in calibration runs (log s = log k_j - log k_i: variance 2
   scale_sigma^2) and from consecutive keyframes, where the navigation's prediction is accurate; their
   common size on the camera's own loop candidates against the navigation alone (``fit_scale``: median
   NIS = median chi2_3) — the population the covariance serves. Each step is a median and needs
   ``min_median_count(confidence)`` values (8 at 0.99); fewer, or a fit with no solution in its bracket,
   gives no numbers.
5. **Precision** — a registration is a loop only if it can meet the loop tolerance: P(|e_xy| > tolerance)
   <= 1 - confidence under its own covariance (``precise``). tolerance = 1 m is the project's correct-loop
   bound (the localisation-rate tau, PLAN §2.1; eval_loops.py). Without it an honest covariance only
   widens the chi-square gate: a registration far from its target with a covariance as wide passes
   it (tracks/camera-loop.md §10.4: 10 of 82 gate-passing calibration revisits > 1 m off).

Images are taken at the image instant; D (the body at the image instant in the body at the keyframe
instant, from dead reckoning) carries a registration and the footprint to the keyframe, and its error
joins the covariance (``d_covariance``): the navigation increment's random walk over the image-to-keyframe
interval (core/scan_match_covariance.random_walk_covariance, ``odom_noise_density`` — the graph's navigation
factor model only without a reported navigation covariance and with ``odom_heading_sigma`` 0; how it differs in
the default setting: the ponytail note in core/camera_loop_input.py). So an image far from its keyframe is used with a wider covariance rather than
dropped by a threshold (tracks/camera-loop.md §13).

Registration (2) and the covariance it carries (4) are a backend of this class: ``GroundRegistration`` is the
bird's-eye floor method above; ``StereoRegistration`` (core/stereo_camera_backend.py) registers learned stereo
features by the visual odometry's stereo geometry (core/stereo_registration.py). Retrieval, the footprint
sector, the null, the significance test, the precision requirement, D's carrying and ``d_covariance`` stay here
and are the same for both. The footprint is the floor points' either way (``footprint_sector``): it needs an
altitude and a level floor under the vehicle, which the stereo method itself does not.
"""

from __future__ import annotations

import hashlib
import json
from collections import deque

import cv2
import gtsam
import numpy as np
from scipy.stats import chi2


def kmajority(D: np.ndarray, k: int, iters: int, rng: np.random.Generator) -> np.ndarray:
    """k binary words of descriptors D (N, 32) uint8: Hamming nearest word, per-bit majority."""
    C = D[rng.choice(len(D), k, replace=False)].copy()
    bf = cv2.BFMatcher(cv2.NORM_HAMMING)
    bits = np.unpackbits(D, axis=1)
    for _ in range(iters):
        lab = np.array([m.trainIdx for m in bf.match(D, C)])
        cnt = np.bincount(lab, minlength=k)
        acc = np.zeros((k, bits.shape[1]))
        np.add.at(acc, lab, bits)
        keep = cnt > 0
        C[keep] = np.packbits((acc[keep] / cnt[keep, None]) > 0.5, axis=1)
    return C


class Vocabulary:
    """Binary visual words with idf weights; DBoW2-style L1-normalised tf-idf vectors."""

    def __init__(self, words: np.ndarray, idf: np.ndarray):
        self.words = np.ascontiguousarray(words, np.uint8)
        self.idf = np.asarray(idf, np.float64)
        if self.words.ndim != 2 or self.words.shape[1] != 32 or self.idf.shape != (len(self.words),):
            raise ValueError(f'vocabulary: words {self.words.shape}, idf {self.idf.shape}')
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING)

    @classmethod
    def load(cls, path: str) -> 'Vocabulary':
        with np.load(path) as z:
            return cls(z['words'], z['idf'])

    def save(self, path: str) -> None:
        np.savez(path, words=self.words, idf=self.idf)

    def digest(self) -> str:
        """Content hash of the words and their idf: which vocabulary a null pool was drawn with."""
        return hashlib.sha256(self.words.tobytes() + self.idf.tobytes()).hexdigest()[:16]

    def quantise(self, des: np.ndarray) -> np.ndarray:
        return np.array([m.trainIdx for m in self.matcher.match(des, self.words)], int)

    def vector(self, des) -> np.ndarray:
        v = np.zeros(len(self.idf), np.float32)
        if des is None or len(des) == 0:
            return v
        tf = np.bincount(self.quantise(des), minlength=len(self.idf)) / len(des)
        v[:] = tf * self.idf
        s = float(np.abs(v).sum())
        return v / s if s > 0 else v

    @staticmethod
    def score(v: np.ndarray, V: np.ndarray) -> np.ndarray:
        """DBoW2 L1 score 1 - |v - w|_1 / 2 of v against each row of V (1 = same, 0 = disjoint)."""
        return 1.0 - 0.5 * np.abs(np.asarray(V, np.float64) - v).sum(-1)


def train_vocabulary(docs, k: int = 1024, iters: int = 8, max_descriptors: int = 120000,
                     seed: int = 0) -> Vocabulary:
    """Vocabulary from per-image descriptor arrays (k-majority on a sample, idf over the images).

    k, iters and the sample size are computation settings (tracks/camera-core.md Q3 used these)."""
    rng = np.random.default_rng(seed)
    D = np.concatenate([d for d in docs if d is not None and len(d)])
    if len(D) > max_descriptors:
        D = D[rng.choice(len(D), max_descriptors, replace=False)]
    voc = Vocabulary(kmajority(D, k, iters, rng), np.zeros(k))
    df = np.zeros(k)
    for d in docs:
        if d is not None and len(d):
            df += np.bincount(voc.quantise(d), minlength=k) > 0
    voc.idf = np.log(len(docs) / np.maximum(df, 1.0))
    return voc


def image_descriptors(gray: np.ndarray, orb) -> np.ndarray:
    """ORB descriptors of the histogram-equalised image (as VisualOdometry.features)."""
    _, des = orb.detectAndCompute(cv2.equalizeHist(gray), None)
    return des


def level_from_body(R_wb: np.ndarray) -> np.ndarray:
    """Roll and pitch part of an attitude: R_lb = Rz(-yaw) R_wb (level frame <- body)."""
    yaw = np.arctan2(R_wb[1, 0], R_wb[0, 0])
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]]) @ R_wb


class GroundImage:
    """Bird's-eye image of the floor and its ORB points (metres, body frame x forward, y right).

    The grid (``res``, ``fwd``, ``lat``: 4 cm over 2-14 m ahead and +-9 m aside) covers where the
    stereo points of the lawnmower runs lie (4.1-13.0 m, tracks/camera-core.md Q1); resolution and
    extent are computation settings."""

    def __init__(self, K, T_bc: np.ndarray, res: float = 0.04, fwd=(2.0, 14.0), lat=(-9.0, 9.0),
                 n_features: int = 2000):
        self.K = np.asarray(K, np.float64).reshape(3, 3)
        self.T_cb = np.linalg.inv(np.asarray(T_bc, np.float64))
        self.res, self.fwd, self.lat = float(res), fwd, lat
        nu = int(round((lat[1] - lat[0]) / res))
        nv = int(round((fwd[1] - fwd[0]) / res))
        u, v = np.meshgrid(np.arange(nu), np.arange(nv))
        self.y = lat[0] + (u + 0.5) * res
        self.x = fwd[1] - (v + 0.5) * res
        self.orb = cv2.ORB_create(nfeatures=int(n_features))

    def image(self, gray: np.ndarray, altitude: float, R_lb: np.ndarray):
        """(bird's-eye image, valid mask) of a grey image at ``altitude`` (m above a level floor)."""
        Pl = np.stack([self.x, self.y, np.full_like(self.x, altitude)], -1)   # level frame, z down
        Pc = (Pl @ np.asarray(R_lb, np.float64)) @ self.T_cb[:3, :3].T + self.T_cb[:3, 3]
        z = Pc[..., 2]
        ok = z > 1e-6
        zs = np.where(ok, z, 1.0)
        mx = np.where(ok, self.K[0, 0] * Pc[..., 0] / zs + self.K[0, 2], -1.0).astype(np.float32)
        my = np.where(ok, self.K[1, 1] * Pc[..., 1] / zs + self.K[1, 2], -1.0).astype(np.float32)
        h, w = gray.shape[:2]
        im = cv2.remap(cv2.equalizeHist(gray), mx, my, cv2.INTER_LINEAR,
                       borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        mask = ((mx >= 0) & (mx < w - 1) & (my >= 0) & (my < h - 1)).astype(np.uint8) * 255
        return im, cv2.erode(mask, np.ones((7, 7), np.uint8))

    def features(self, gray: np.ndarray, altitude: float, R_lb: np.ndarray):
        """(floor points (N, 2) float32, descriptors) or None without an altitude or features."""
        if altitude is None or not np.isfinite(altitude) or altitude <= 0.0:
            return None
        im, mask = self.image(gray, float(altitude), R_lb)
        kp, des = self.orb.detectAndCompute(im, mask)
        if des is None or len(kp) < 3:
            return None
        uv = np.array([k.pt for k in kp])
        P = np.c_[self.fwd[1] - (uv[:, 1] + 0.5) * self.res, self.lat[0] + (uv[:, 0] + 0.5) * self.res]
        return P.astype(np.float32), des


_MATCHER = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)


_JROT = np.array([[0.0, -1.0], [1.0, 0.0]])     # d/dtheta R = R J


def _rot(th: float) -> np.ndarray:
    return np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])


def similarity_fit(A: np.ndarray, B: np.ndarray, c) -> tuple:
    """Least squares B - c = s R (A - c) + tau (Umeyama 1991, in 2-D): (s, theta, tau)."""
    A0, B0 = A - c, B - c
    ma, mb = A0.mean(0), B0.mean(0)
    Ac, Bc = A0 - ma, B0 - mb
    U, D, Vt = np.linalg.svd(Bc.T @ Ac / len(A))
    S = np.eye(2)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        S[1, 1] = -1.0
    R = U @ S @ Vt
    s = float(np.trace(np.diag(D) @ S) / np.mean((Ac ** 2).sum(1)))
    return s, float(np.arctan2(R[1, 0], R[0, 0])), mb - s * R @ ma


def similarity_pose(s: float, th: float, tau: np.ndarray, c) -> np.ndarray:
    """The rigid part (x, y, theta) of b - c = s R (a - c) + tau when the relative scale s = k_j / k_i is
    split evenly (k_j = sqrt(s)): true points P_j = R P_i + t with a = c + k_i (P_i - c), b = c + k_j (P_j - c)
    give tau = k_j (R c + t - c), so t = tau / sqrt(s) - R c + c."""
    t = np.asarray(tau) / np.sqrt(s) - _rot(th) @ c + c
    return np.array([t[0], t[1], th])


def similarity_covariance(A: np.ndarray, c, s: float, th: float, tau: np.ndarray):
    """(U, f) of the pose similarity_pose gives, in Pose2 right-perturbation coordinates (x, y, theta).

    U: (J^T J / n)^-1 of the 4-parameter fit (tau, theta, log s) at source points A, mapped to the pose
    — the scale marginalised (x sigma^2 = the fit's covariance per point of independent noise sigma, as
    the module's convention n = 1). f: the translation's derivative along log k_j (the even split): the
    pose moves by f d(log k_j), d(log k_j) ~ N(0, Var(log k_j | s))."""
    R = _rot(th)
    P = np.asarray(A, np.float64) - c
    J = np.zeros((len(P), 2, 4))
    J[:, :, 0:2] = -np.eye(2)
    J[:, :, 2] = -s * (P @ (R @ _JROT).T)
    J[:, :, 3] = -s * (P @ R.T)
    cov_q = np.linalg.inv(np.einsum('nki,nkj->ij', J, J) / len(P))
    k = np.sqrt(s)
    G = np.zeros((3, 4))                          # d (t, theta) / d (tau, theta, log s), t in image j's frame
    G[0:2, 0:2] = np.eye(2) / k
    G[0:2, 2] = -(R @ _JROT) @ c
    G[0:2, 3] = -np.asarray(tau) / (2.0 * k)
    G[2, 2] = 1.0
    H = np.eye(3)
    H[0:2, 0:2] = R.T                             # -> right perturbation (body frame of image i)
    U = H @ G @ cov_q @ G.T @ H.T
    return 0.5 * (U + U.T), R.T @ (-np.asarray(tau) / k)


def register(fi, fj, gate: float, c=(0.0, 0.0)):
    """Pose of image i in image j's frame from their floor points, the relative scale a nuisance.

    Cross-checked matches, RANSAC (similarity model, ``gate`` m; maxIters 2000 and confidence 0.999
    are computation settings) for the initial set, a least-squares similarity about ``c`` (the camera's
    nadir, body frame) on it, then that model's own inliers — residual <= ``gate`` — and the refit on
    those. Returns (z, n, fit): z = (x, y, theta) or None (similarity_pose); n = the RANSAC inlier count
    — the significance statistic, the same count for null draws and candidates; fit = dict(points,
    scale, U, f) (similarity_covariance) or None.
    """
    if fi is None or fj is None:
        return None, 0, None
    m = _MATCHER.match(fi[1], fj[1])
    if len(m) < 3:
        return None, 0, None
    a = np.float64([fi[0][x.queryIdx] for x in m])
    b = np.float64([fj[0][x.trainIdx] for x in m])
    M, inl = cv2.estimateAffinePartial2D(a.astype(np.float32), b.astype(np.float32), method=cv2.RANSAC,
                                         ransacReprojThreshold=float(gate), maxIters=2000, confidence=0.999)
    if M is None:
        return None, 0, None
    inl = inl.ravel().astype(bool)
    n_ransac = int(inl.sum())
    c = np.asarray(c, np.float64)
    if n_ransac < 4:                              # 4 parameters
        return None, n_ransac, None
    s, th, tau = similarity_fit(a[inl], b[inl], c)
    if not s > 0.0:
        return None, n_ransac, None
    inl = np.hypot(*(b - (c + s * (a - c) @ _rot(th).T + tau)).T) <= gate
    if inl.sum() < 4:
        return None, n_ransac, None
    s, th, tau = similarity_fit(a[inl], b[inl], c)
    if not s > 0.0:
        return None, n_ransac, None
    try:
        U, f = similarity_covariance(a[inl], c, s, th, tau)
    except np.linalg.LinAlgError:                 # collinear inliers: no 4-parameter fit
        return None, n_ransac, None
    return similarity_pose(s, th, tau, c), n_ransac, dict(points=a[inl], scale=s, U=U, f=f)


def meets_tolerance(cov_xy: np.ndarray, tolerance: float, confidence: float) -> bool:
    """P(|e| > tolerance) <= 1 - confidence for e ~ N(0, cov_xy), by the bound exp(-tol^2 / (2 lambda_max))
    — e^T e <= lambda_max chi2_2 (stochastically), exact for an isotropic covariance."""
    lam = float(np.linalg.eigvalsh(0.5 * (cov_xy + cov_xy.T))[-1])
    return lam <= 0.0 or np.exp(-tolerance ** 2 / (2.0 * lam)) <= 1.0 - confidence


def ground_residuals(fa, fb, z_ba: np.ndarray) -> np.ndarray:
    """Residuals (N, 2) of cross-checked matches of b's floor points carried into a by z_ba
    (pose of image b in image a, e.g. from dead reckoning) — the input of em_sigma."""
    m = _MATCHER.match(fb[1], fa[1])
    if len(m) < 3:
        return np.zeros((0, 2))
    p = np.array([fb[0][x.queryIdx] for x in m], np.float64)
    q = np.array([fa[0][x.trainIdx] for x in m], np.float64)
    c, s = np.cos(z_ba[2]), np.sin(z_ba[2])
    return q - np.c_[z_ba[0] + c * p[:, 0] - s * p[:, 1], z_ba[1] + s * p[:, 0] + c * p[:, 1]]


def em_sigma(r: np.ndarray, iters: int = 300):
    """Isotropic 2-D Gaussian (matches) + uniform (mismatches) mixture by EM: (sigma, match share)."""
    d2 = (r ** 2).sum(1)
    area = float(np.ptp(r[:, 0]) * np.ptp(r[:, 1]))
    s2, w = float(np.median(d2)) / 2.0 + 1e-12, 0.5
    for _ in range(iters):
        g = w * np.exp(-0.5 * d2 / s2) / (2.0 * np.pi * s2)
        gam = g / (g + (1.0 - w) / area)
        s2n = float((gam * d2).sum() / (2.0 * gam.sum()))
        w = float(gam.mean())
        if abs(s2n - s2) < 1e-12:
            break
        s2 = s2n
    return float(np.sqrt(s2)), w


def fit_scale(records, lo: float = 1e-6, hi: float = 1e6):
    """s with median(nu' (Sigma_pred + s C)^-1 nu) = median(chi2_3) over records (nu, Sigma_pred, C).

    Medians, so that the tail (a wrong registration) does not set the scale; the median NIS falls
    monotonically in s. Returns (s, median NIS at s, median NIS of the prediction alone); s is nan when the
    median NIS does not cross the target inside the bracket [lo, hi] (no scale fits: a degenerate set).
    """
    target = float(chi2.ppf(0.5, 3))
    recs = [(np.asarray(nu, float), np.asarray(cp, float), np.asarray(cu, float)) for nu, cp, cu in records]

    def nis(s):
        return float(np.median([nu @ np.linalg.solve(cp + s * cu, nu) for nu, cp, cu in recs]))

    pred_only = float(np.median([nu @ np.linalg.solve(cp, nu) for nu, cp, _ in recs]))
    if nis(lo) <= target:
        return float('nan'), nis(lo), pred_only
    if nis(hi) > target:
        return float('nan'), nis(hi), pred_only
    a, b = np.log(lo), np.log(hi)
    for _ in range(50):
        m = 0.5 * (a + b)
        a, b = (m, b) if nis(np.exp(m)) > target else (a, m)
    s = float(np.exp(0.5 * (a + b)))
    return s, nis(s), pred_only


def critical_count(null, alpha: float) -> int:
    """Smallest inlier count with p = (1 + #{null >= n}) / (N + 1) <= alpha against these draws (-1: too few)."""
    null = np.sort(np.asarray(null, np.float64))
    k = int(np.floor(alpha * (len(null) + 1.0) - 1.0))   # null values allowed >= n
    if k < 0:
        return -1
    return int(null[len(null) - 1 - k] + 1) if k < len(null) else 0


def min_median_count(confidence: float) -> int:
    """Fewest values whose median has any distribution-free interval at ``confidence``: the widest one, from
    the smallest to the largest value, misses the median with probability 2 x 0.5^n — 8 values at 0.99. The
    calibration's three steps are medians (a MAD, two median NIS fits)."""
    return int(np.ceil(np.log2(2.0 / (1.0 - confidence))))


def fit_camera_covariance(consecutive, candidates, null, alpha: float, confidence: float = 0.99):
    """(scale_sigma, cov_scale, critical count, steps) without ground truth, from calibration runs.

    Records are dicts (nu: innovation against the navigation alone, cov_pred, cov_fit = ground_sigma^2 U,
    cov_split = F, inliers, scale); only those at or above the critical count of the null draws at alpha
    count — the registrations the module would test. Three steps:
    1. shape of the split's term: log s = log k_j - log k_i of two images, variance 2 scale_sigma^2,
       robustly over the candidates (1.4826 MAD / sqrt(2): a wrong registration's scale is not a floor's);
    2. the fit term against it: fit_scale over the consecutive records (small baselines — the fit term
       dominates there), the split's term added to the prediction's covariance;
    3. the size, on the population the covariance serves: one factor m on both terms, fit_scale over the
       candidates — the module's own loop registrations (tracks/camera-loop.md §10.7: fitted on consecutive
       keyframes alone, the loop registrations' NIS median was 5.9, not 2.37).
    Returns (sqrt(m) x step 1, m x step 2, critical count, dict of the three steps). Each step needs
    min_median_count(confidence) values, and a fit_scale that finds no scale in its bracket is no fit: then
    both numbers are nan and steps['failed'] says why (scripts/camera_calibration_pool.py stops on it)."""
    nan = float('nan')
    n_min = min_median_count(confidence)
    crit = critical_count(null, alpha)
    if crit < 0:
        return nan, nan, crit, dict(failed=f'{len(null)} null draws: too few for alpha {alpha:g}')
    cand = [r for r in candidates if r['inliers'] >= crit and r['scale'] > 0]
    if len(cand) < n_min:
        return nan, nan, crit, dict(failed=f'{len(cand)} camera candidates at or above the critical count {crit}: '
                                           f'a median needs {n_min} at confidence {confidence:g}')
    ls = np.log([r['scale'] for r in cand])
    sk = float(1.4826 * np.median(np.abs(ls - np.median(ls))) / np.sqrt(2.0))
    use = [(r['nu'], np.asarray(r['cov_pred']) + 0.5 * sk ** 2 * np.asarray(r['cov_split']), r['cov_fit'])
           for r in consecutive if r['inliers'] >= crit]
    steps = dict(scale_sigma_mad=sk, candidates=len(cand), consecutive=len(use))
    if len(use) < n_min:
        return nan, nan, crit, dict(steps, failed=f'{len(use)} consecutive records at or above the critical count '
                                                  f'{crit}: a median needs {n_min} at confidence {confidence:g}')
    k = fit_scale(use)[0]
    steps['cov_scale_consecutive'] = k
    if not np.isfinite(k):
        return nan, nan, crit, dict(steps, failed='the consecutive records fit no covariance scale in its bracket')
    m = fit_scale([(r['nu'], r['cov_pred'], k * np.asarray(r['cov_fit']) + 0.5 * sk ** 2 * np.asarray(r['cov_split']))
                   for r in cand])[0]
    steps['size_on_candidates'] = m
    if not np.isfinite(m):
        return nan, nan, crit, dict(steps, failed='the camera candidates fit no common size in its bracket')
    return float(np.sqrt(m) * sk), float(m * k), crit, steps


def save_null_prior(path: str, null, conditions: dict) -> None:
    """A null pool (inlier counts) with the conditions it was drawn under (CameraPlaceRecognition.null_conditions)."""
    np.savez(path, null=np.asarray(null, np.int32), conditions=json.dumps(conditions))


def load_null_prior(path: str, rec: 'CameraPlaceRecognition'):
    """(draws, '') when the file's pool was drawn under ``rec``'s null_conditions, else (None, why): a pool drawn
    with another gate, vocabulary, top_k, ORB feature count, bird's-eye grid or camera mount is the null of
    another test."""
    with np.load(path) as z:
        null = np.asarray(z['null'], np.float64)
        stored = json.loads(str(z['conditions'])) if 'conditions' in z.files else None
    if stored is None:
        return None, f'{path} stores no conditions with its draws'
    now = rec.null_conditions()
    differ = {k: (stored.get(k), v) for k, v in now.items() if not _same_condition(stored.get(k), v)}
    if differ:
        return None, f'{path} was drawn under other conditions (file, now): {differ}'
    return null, ''


def _same_condition(a, b) -> bool:
    if a is None or isinstance(b, str):
        return a == b
    a, b = np.asarray(a, np.float64), np.asarray(b, np.float64)
    return a.shape == b.shape and bool(np.allclose(a, b, rtol=1e-9, atol=0.0))


def footprint_sector(P: np.ndarray, D: gtsam.Pose2) -> tuple:
    """Camera footprint (range_min, range_max, bearing_min, bearing_max) in the keyframe frame: 5th-95th
    percentiles of the floor points P (N, 2, body frame at the image instant) carried by D (the image instant's
    body in the keyframe's). Measured, like the sonar's band."""
    P = np.asarray(P, np.float64)
    c, s = np.cos(D.theta()), np.sin(D.theta())
    Pk = np.c_[D.x() + c * P[:, 0] - s * P[:, 1], D.y() + s * P[:, 0] + c * P[:, 1]]   # keyframe frame
    r, b = np.hypot(Pk[:, 0], Pk[:, 1]), np.arctan2(Pk[:, 1], Pk[:, 0])
    return (float(np.percentile(r, 5)), float(np.percentile(r, 95)),
            float(np.percentile(b, 5)), float(np.percentile(b, 95)))


def ground_parts(fit: dict, Ad: np.ndarray):
    """(U, F) of a bird's-eye registration fit carried to the keyframe frame by ``Ad`` = Ad(D_i), each symmetrised:
    the fit's similarity-covariance part U and the outer product of its even-scale-split direction f. The
    covariance is cov_scale ground_sigma^2 U + scale_sigma^2 / 2 F (the calibration fits both numbers) — the one
    arithmetic ``GroundRegistration.covariance`` (live) and ``CameraPlaceRecognition.measure_parts`` (calibration)
    share. Raises ValueError for a fit without them (another backend's, e.g. the stereo one's dict(B=...))."""
    if 'U' not in fit or 'f' not in fit:
        raise ValueError(f"not a bird's-eye floor fit: no U / f in it (keys {sorted(fit)}); the U, F parts and "
                         f"ground_sigma / scale_sigma exist for the ground method only")
    f = np.r_[fit['f'], 0.0]
    U, F = Ad @ fit['U'] @ Ad.T, Ad @ np.outer(f, f) @ Ad.T
    return 0.5 * (U + U.T), 0.5 * (F + F.T)


class GroundRegistration:
    """Registration backend of the bird's-eye floor (module doc 2 and 4): a similarity fit of the floor points
    about the camera's nadir, its covariance from the fit and the even scale split.

    A backend serves the ``CameraPlaceRecognition`` it is bound to (``bind``): ``entry`` (what it keeps per
    keyframe), ``register`` (pose of image i in image j, the inlier count, the fit), ``carry`` (the D that
    carries its registration to the keyframes), ``covariance`` (of the registration in the keyframe frame, D's
    error not yet in) and ``conditions`` (what a null pool drawn with it depends on). The settings it uses —
    gate, nadir, ground_sigma, cov_scale, scale_sigma, mount, ORB feature count, the bird's-eye grid — are the
    recognition's own (loop.camera.*), read through it.
    """

    method = 'ground'

    def bind(self, rec: 'CameraPlaceRecognition') -> None:
        self.rec = rec

    def entry(self, floor, stereo=None) -> dict:
        return dict(floor=floor)

    def register(self, ei: dict, ej: dict):
        """(z_img, n, fit) of image i in image j (``register``)."""
        return register(ei['floor'], ej['floor'], self.rec.gate, self.rec.nadir)

    def carry(self, entry: dict) -> gtsam.Pose2:
        return entry['D']

    def covariance(self, fit: dict, Ad: np.ndarray) -> np.ndarray:
        """cov_scale ground_sigma^2 U + scale_sigma^2 / 2 F of the fit, right perturbation of the keyframe by
        ``Ad`` = Ad(D_i) (the calibration fits both numbers)."""
        U, F = ground_parts(fit, Ad)
        return self.rec.cov_scale * self.rec.ground_sigma ** 2 * U + 0.5 * self.rec.scale_sigma ** 2 * F

    def conditions(self) -> dict:
        """The inlier gate, ORB's feature count, the bird's-eye grid and the camera mount."""
        r = self.rec
        g = r.GROUND_GRID
        return dict(gate=r.gate, n_features=r.n_features, ground_grid=[g['res'], *g['fwd'], *g['lat']], mount=r.mount)


class CameraPlaceRecognition:
    """Keyframe store, retrieval, registration and the inlier-count null (see the module doc).

    Args:
        vocabulary: Vocabulary (scripts/train_camera_vocabulary.py).
        ground_sigma: floor-point noise, m (loop.camera.ground_sigma, fitted without ground truth).
        cov_scale: measurement covariance scale (loop.camera.covariance_scale, fitted likewise).
        confidence: the loop module's level (loop.confidence): the inlier gate's chi-square and,
            shared over top_k, the null test's alpha.
        top_k: keyframes retrieved and verified per keyframe, for the candidates and for the null
            alike (compute bound).
        scale_sigma: standard deviation of an image's log floor scale k (loop.camera.scale_sigma,
            fitted without ground truth): the even split's term of the covariance.
        tolerance: the loop tolerance ``precise`` holds a registration to, m (loop.camera.tolerance).
        null_prior: inlier counts of the calibration recordings' null draws (loop.camera.null_prior),
            the pool tested against until the run's own holds null_min; None or empty = none.
        mount: the left camera's mount as configured, loop.camera.camera_xyz + camera_rpy (6 values): the
            bird's-eye view, so the null's inlier counts, depend on it — a condition of a prior pool (None = not
            given). Known before the CameraInfo that ``set_camera`` waits for, when the prior is read.
        backend: the registration method (GroundRegistration — None — or StereoRegistration).
    """

    GROUND_GRID = dict(res=0.04, fwd=(2.0, 14.0), lat=(-9.0, 9.0))   # GroundImage's grid (computation settings)

    def __init__(self, vocabulary: Vocabulary, ground_sigma: float, cov_scale: float,
                 confidence: float = 0.99, top_k: int = 5, n_features: int = 2000, scale_sigma: float = 0.0,
                 tolerance: float = 1.0, null_prior=None, mount=None, backend=None):
        self.backend = GroundRegistration() if backend is None else backend
        self.backend.bind(self)
        self.vocabulary = vocabulary
        self.mount = None if mount is None else [float(v) for v in np.ravel(mount)]
        self.top_k = max(1, int(top_k))
        self.confidence = float(confidence)
        self.alpha = (1.0 - self.confidence) / self.top_k               # 0.002 at 0.99 and 5
        self.null_min = int(np.ceil(1.0 / self.alpha)) - 1                # 499 then
        self.chi2_2 = float(chi2.ppf(self.confidence, 2))
        # ponytail: memory of the pool, x10 the minimum like the sonar's (a hand bound)
        self.null = deque(maxlen=10 * self.null_min)
        self.use_null_prior(null_prior)
        self.drawn = set()
        self.cov_scale = float(cov_scale)
        self.scale_sigma = float(scale_sigma)
        self.tolerance = float(tolerance)
        self.trace = None          # a list collects (i, j, n, s) of every measure (calibration), None = off
        self.set_ground_sigma(ground_sigma)
        self.orb = cv2.ORB_create(nfeatures=int(n_features))
        self.n_features = int(n_features)
        self.ground = None
        self.nadir = np.zeros(2)   # the camera's floor nadir, body frame (set_camera)
        self.last_add_s = 0.0      # seconds the last keyframe's entry took (set by the ROS input)
        self.last_dt_img = float('nan')   # image instant - keyframe instant of the last entry, s (ROS input)
        # ponytail: every keyframe's entry is kept (~85 kB: floor points + descriptors + word vector);
        # a mission of a few thousand keyframes holds a few hundred MB — cap or page out beyond that.
        self.entries = {}

    def set_ground_sigma(self, sigma: float) -> None:
        self.ground_sigma = float(sigma)
        self.gate = float(np.sqrt(self.chi2_2) * self.ground_sigma)

    def use_null_prior(self, null) -> None:
        """The pool tested against until the run's own holds null_min (None or empty = none)."""
        self.null_prior = np.asarray([] if null is None else null, np.float64).ravel()

    def null_conditions(self) -> dict:
        """What the inlier-count null depends on, stored with a prior pool (save_null_prior) and checked when one
        is read (load_null_prior): top_k (which pairs are drawn), the vocabulary and the registration backend's
        conditions (ground: the inlier gate, ORB's feature count, the bird's-eye grid and the camera mount; stereo:
        the method and its detector and matcher). A pool drawn by one method is refused by the other."""
        return dict(top_k=self.top_k, vocabulary=self.vocabulary.digest(), **self.backend.conditions())

    def set_camera(self, K, T_bc: np.ndarray) -> None:
        """Intrinsics (CameraInfo.k) and the left camera's mount (4x4 body <- camera); the camera's nadir
        on the floor (body frame x, y of its centre) is the similarity's centre."""
        self.ground = GroundImage(K, T_bc, n_features=self.n_features, **self.GROUND_GRID)
        self.nadir = np.asarray(T_bc, np.float64)[:2, 3].copy()

    # ------------------------------------------------------------------ keyframes
    def add(self, key: int, gray: np.ndarray, altitude, R_lb: np.ndarray, D: gtsam.Pose2, D_cov=None,
            stereo=None) -> bool:
        """Store keyframe ``key``: word vector, footprint sector, D and its covariance (the navigation
        increment's over the image-to-keyframe interval, D's right perturbation; None = 0), and what the
        registration backend keeps (ground: the floor points). False if no floor: the entry's condition is the
        floor points, whichever backend registers.

        stereo: the backend's own input when its image is not this one (StereoRegistration: the stereo image
        pair, T_rl, R_lb and D of its instant); None for the ground method."""
        if self.ground is None:
            return False
        f = self.ground.features(gray, altitude, R_lb)
        if f is None or len(f[0]) < 20:     # 5th/95th percentiles need 20 points to differ from min/max
            return False
        D = D if D is not None else gtsam.Pose2()
        self.entries[key] = dict(vec=self.vocabulary.vector(image_descriptors(gray, self.orb)),
                                 sector=footprint_sector(f[0], D), D=D,
                                 D_cov=np.zeros((3, 3)) if D_cov is None else np.asarray(D_cov),
                                 **self.backend.entry(f, stereo))
        return True

    def sector(self, key: int):
        """Camera footprint (range_min, range_max, bearing_min, bearing_max) in the keyframe frame:
        5th-95th percentiles of its floor points carried by D — measured, like the sonar's band."""
        e = self.entries.get(key)
        return None if e is None else e['sector']

    def retrieve(self, i: int, keys) -> list:
        """The top_k keyframes of ``keys`` by word-vector score against keyframe i."""
        e = self.entries.get(i)
        keys = [j for j in keys if j in self.entries]
        if e is None or not keys:
            return []
        s = Vocabulary.score(e['vec'], np.array([self.entries[j]['vec'] for j in keys]))
        return [keys[k] for k in np.argsort(-s, kind='stable')[:self.top_k]]

    def _register(self, i: int, j: int):
        """(z_img, n, fit) of image i in image j (register). n is None when the backend did not attempt the pair (a
        keyframe without the input the registration needs: the stereo method without a stereo frame); n = 0 is an
        attempt that failed, which the null counts."""
        ei, ej = self.entries.get(i), self.entries.get(j)
        if ei is None or ej is None:
            return None, 0, None
        return self.backend.register(ei, ej)

    def _carried(self, i: int, j: int):
        """(z_k, Ad, n, fit) of keyframe i in keyframe j, or None: the backend's registration of the two images
        carried to the keyframes, z_k = D_j z D_i^-1, right perturbation by Ad(D_i) (the D's are the backend's
        images' — ``backend.carry``)."""
        z, n, fit = self._register(i, j)
        if z is None:
            return None
        Di, Dj = self.backend.carry(self.entries[i]), self.backend.carry(self.entries[j])
        zk = Dj.compose(gtsam.Pose2(*z)).compose(Di.inverse())
        return zk, Di.AdjointMap(), n, fit

    def measure_parts(self, i: int, j: int):
        """Ground method: keyframe i in keyframe j's frame: (gtsam.Pose2 z, U, F, inlier count, relative scale)
        or None — the covariance is cov_scale ground_sigma^2 U + scale_sigma^2 / 2 F (the calibration fits both).
        ValueError with another backend's fit (the stereo method has no U, F parts)."""
        c = self._carried(i, j)
        if c is None:
            return None
        zk, Ad, n, fit = c
        U, F = ground_parts(fit, Ad)
        if self.trace is not None:
            self.trace.append((int(i), int(j), int(n), float(fit['scale'])))
        return zk, U, F, n, fit['scale']

    def measure(self, i: int, j: int):
        """Keyframe i in keyframe j's frame: (gtsam.Pose2 z, 3x3 covariance, inlier count) or None. The
        covariance adds to the registration's (``backend.covariance``) the error of the two D's that carry it to
        the keyframes (``d_covariance``)."""
        c = self._carried(i, j)
        if c is None:
            return None
        zk, Ad, n, fit = c
        if self.trace is not None and 'scale' in fit:
            self.trace.append((int(i), int(j), int(n), float(fit['scale'])))
        cov = self.backend.covariance(fit, Ad) + self.d_covariance(i, j, zk)
        return zk, 0.5 * (cov + cov.T), n

    def d_covariance(self, i: int, j: int, zk: gtsam.Pose2) -> np.ndarray:
        """The two D's errors in z_k = D_j z D_i^-1, right perturbation: D_j <- D_j Exp(d) gives
        z_k Exp(Ad(z_k^-1 D_j) d), D_i <- D_i Exp(d) gives z_k Exp(-Ad(D_i) d) — so
        Ad(z_k^-1 D_j) Sigma_Dj Ad(.)^T + Ad(D_i) Sigma_Di Ad(D_i)^T (tracks/camera-loop.md §13.1)."""
        ei, ej = self.entries[i], self.entries[j]
        Aj = zk.inverse().compose(ej['D']).AdjointMap()
        Ai = ei['D'].AdjointMap()
        Q = Aj @ ej.get('D_cov', np.zeros((3, 3))) @ Aj.T + Ai @ ei.get('D_cov', np.zeros((3, 3))) @ Ai.T
        return 0.5 * (Q + Q.T)

    def precise(self, cov: np.ndarray) -> bool:
        """Whether a measurement with this covariance meets the loop tolerance at the module's confidence."""
        return meets_tolerance(np.asarray(cov)[:2, :2], self.tolerance, self.confidence)

    # ------------------------------------------------------------------ null
    def add_null(self, i: int, keys) -> int:
        """Register i against ``keys`` — keyframes it cannot be seeing, as retrieved — each pair once;
        their inlier counts join the pool, a registration that failed as 0. A pair the backend did not attempt
        (``_register``'s n is None: no stereo frame) is no draw: it joins neither the pool nor ``drawn`` — a pair
        never tried says nothing about how often a wrong pair passes (the experiment's rule: failed = 0, missing =
        skipped, scripts/camera_table_replay.py). Returns the number of draws."""
        n = 0
        for j in keys:
            if i in self.entries and j in self.entries and (i, j) not in self.drawn:
                count = self._register(i, j)[1]
                if count is None:
                    continue
                self.drawn.add((i, j))
                self.null.append(count)
                n += 1
        return n

    def _pool(self) -> np.ndarray:
        """The run's own draws once they reach null_min, before that the prior (if it reaches it)."""
        own = np.asarray(self.null, np.float64)
        return self.null_prior if len(own) < self.null_min <= len(self.null_prior) else own

    def ready(self) -> bool:
        return len(self.null) >= self.null_min or len(self.null_prior) >= self.null_min

    def p_value(self, n: int) -> float:
        null = self._pool()
        return float((1.0 + np.sum(null >= n)) / (len(null) + 1.0))

    def critical(self) -> int:
        """Smallest inlier count significant against the pool as it is (-1: pool too small)."""
        return critical_count(self._pool(), self.alpha)

    def significant(self, n: int) -> bool:
        return self.ready() and self.p_value(n) <= self.alpha
