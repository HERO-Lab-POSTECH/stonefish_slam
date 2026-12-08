"""Camera place recognition — the loop module's second source next to the sonar (core/loop_closure.py).

Over a flat floor the forward-looking sonar re-observes no points and closes almost nothing
(tracks/loop.md §12.7); the camera sees the floor's texture. Per keyframe, from the left image,
the altitude and the vehicle's roll and pitch (no ground truth, no scene model):

1. **Retrieval** — ORB bag of words: the image's descriptors quantised on a vocabulary trained on a
   different recording (``scripts/train_camera_vocabulary.py``), tf-idf weights, DBoW2's L1 score.
   The ``top_k`` best-scoring keyframes of a set are verified (``top_k`` is a compute bound).
2. **Registration** — the left image remapped onto the level floor at the altitude and turned by the
   roll and pitch (a bird's-eye image, ``GroundImage``); ORB on it gives floor points in metres, body
   frame. A 2-D rigid fit on cross-checked matches: RANSAC (similarity model), whose inlier count is
   the significance statistic (3), then a rigid (Kabsch) refit whose own inliers — residual within
   the gate — give the pose and the covariance's points (4). The gate is
   sqrt(chi2_2(confidence)) x ``ground_sigma``, the loop module's level. ``ground_sigma`` is
   the floor-point noise, fitted without ground truth: consecutive keyframes, their dead-reckoning
   relative pose, Gaussian + uniform mixture by EM (``ground_residuals`` / ``em_sigma``).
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
4. **Covariance** — ``cov_scale`` x ground_sigma^2 x (J^T J / n)^-1 of the rigid refit at its inliers:
   the inliers' layout gives the shape, the information does not grow with their count (floor-point
   errors are not independent — they grow with range, along-track, camera-core Q3), ``cov_scale``
   carries the size. Fitted without ground truth on consecutive keyframes, where the navigation's
   prediction is accurate (``fit_scale``: median NIS = median chi2_3), like loop.covariance_scale.

Images are taken at the image instant; D (the body at the image instant in the body at the keyframe
instant, from dead reckoning) carries a registration and the footprint to the keyframe.
"""

from __future__ import annotations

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


def _kabsch(A: np.ndarray, B: np.ndarray):
    ca, cb = A.mean(0), B.mean(0)
    U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[-1] *= -1
        R = Vt.T @ U.T
    return R, cb - R @ ca


def register(fi, fj, gate: float):
    """Pose of image i in image j's frame from their floor points: 2-D rigid P_j = R P_i + t.

    Cross-checked matches, RANSAC (similarity model, ``gate`` m; maxIters 2000 and confidence 0.999
    are computation settings) for the initial set, a rigid (Kabsch) refit on it, then the rigid
    model's own inliers — matches with residual <= ``gate`` — and the refit on those.
    Returns (x, y, theta) or None; the RANSAC inlier count — the significance statistic, the same
    count for null draws and candidates; and the rigid refit's inlier source points (the covariance's).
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
    if n_ransac < 3:
        return None, n_ransac, None
    R, t = _kabsch(a[inl], b[inl])
    inl = np.hypot(*(b - (a @ R.T + t)).T) <= gate
    if inl.sum() < 3:
        return None, n_ransac, None
    R, t = _kabsch(a[inl], b[inl])
    return np.array([t[0], t[1], np.arctan2(R[1, 0], R[0, 0])]), n_ransac, a[inl]


def rigid_information(A: np.ndarray) -> np.ndarray:
    """J^T J / n of the 2-D rigid fit at source points A (n, 2), right perturbation (x, y, theta)."""
    x, y = A[:, 0], A[:, 1]
    return np.array([[1.0, 0.0, -y.mean()], [0.0, 1.0, x.mean()],
                     [-y.mean(), x.mean(), float(np.mean(x * x + y * y))]])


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
    monotonically in s. Returns (s, median NIS at s, median NIS of the prediction alone).
    """
    target = float(chi2.ppf(0.5, 3))
    recs = [(np.asarray(nu, float), np.asarray(cp, float), np.asarray(cu, float)) for nu, cp, cu in records]

    def nis(s):
        return float(np.median([nu @ np.linalg.solve(cp + s * cu, nu) for nu, cp, cu in recs]))

    pred_only = float(np.median([nu @ np.linalg.solve(cp, nu) for nu, cp, _ in recs]))
    if nis(lo) <= target:
        return lo, nis(lo), pred_only
    if nis(hi) > target:
        return hi, nis(hi), pred_only
    a, b = np.log(lo), np.log(hi)
    for _ in range(50):
        m = 0.5 * (a + b)
        a, b = (m, b) if nis(np.exp(m)) > target else (a, m)
    s = float(np.exp(0.5 * (a + b)))
    return s, nis(s), pred_only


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
    """

    def __init__(self, vocabulary: Vocabulary, ground_sigma: float, cov_scale: float,
                 confidence: float = 0.99, top_k: int = 5, n_features: int = 2000):
        self.vocabulary = vocabulary
        self.top_k = max(1, int(top_k))
        self.confidence = float(confidence)
        self.alpha = (1.0 - self.confidence) / self.top_k               # 0.002 at 0.99 and 5
        self.null_min = int(np.ceil(1.0 / self.alpha)) - 1                # 499 then
        self.chi2_2 = float(chi2.ppf(self.confidence, 2))
        # ponytail: memory of the pool, x10 the minimum like the sonar's (a hand bound)
        self.null = deque(maxlen=10 * self.null_min)
        self.drawn = set()
        self.cov_scale = float(cov_scale)
        self.set_ground_sigma(ground_sigma)
        self.orb = cv2.ORB_create(nfeatures=int(n_features))
        self.n_features = int(n_features)
        self.ground = None
        self.last_add_s = 0.0      # seconds the last keyframe's entry took (set by the ROS input)
        self.last_dt_img = float('nan')   # image instant - keyframe instant of the last entry, s (ROS input)
        # ponytail: every keyframe's entry is kept (~85 kB: floor points + descriptors + word vector);
        # a mission of a few thousand keyframes holds a few hundred MB — cap or page out beyond that.
        self.entries = {}

    def set_ground_sigma(self, sigma: float) -> None:
        self.ground_sigma = float(sigma)
        self.gate = float(np.sqrt(self.chi2_2) * self.ground_sigma)

    def set_camera(self, K, T_bc: np.ndarray) -> None:
        """Intrinsics (CameraInfo.k) and the left camera's mount (4x4 body <- camera)."""
        self.ground = GroundImage(K, T_bc, n_features=self.n_features)

    # ------------------------------------------------------------------ keyframes
    def add(self, key: int, gray: np.ndarray, altitude, R_lb: np.ndarray, D: gtsam.Pose2) -> bool:
        """Store keyframe ``key``: word vector, floor points, footprint sector, D. False if no floor."""
        if self.ground is None:
            return False
        f = self.ground.features(gray, altitude, R_lb)
        if f is None or len(f[0]) < 20:     # 5th/95th percentiles need 20 points to differ from min/max
            return False
        D = D if D is not None else gtsam.Pose2()
        P = f[0].astype(np.float64)
        c, s = np.cos(D.theta()), np.sin(D.theta())
        Pk = np.c_[D.x() + c * P[:, 0] - s * P[:, 1], D.y() + s * P[:, 0] + c * P[:, 1]]   # keyframe frame
        r, b = np.hypot(Pk[:, 0], Pk[:, 1]), np.arctan2(Pk[:, 1], Pk[:, 0])
        sector = (float(np.percentile(r, 5)), float(np.percentile(r, 95)),
                  float(np.percentile(b, 5)), float(np.percentile(b, 95)))
        self.entries[key] = dict(vec=self.vocabulary.vector(image_descriptors(gray, self.orb)), floor=f,
                                 sector=sector, D=D)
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
        """(z_img, n, inlier source points) of image i in image j."""
        ei, ej = self.entries.get(i), self.entries.get(j)
        if ei is None or ej is None:
            return None, 0, None
        return register(ei['floor'], ej['floor'], self.gate)

    def measure(self, i: int, j: int):
        """Keyframe i in keyframe j's frame: (gtsam.Pose2 z, 3x3 covariance, inlier count) or None."""
        z, n, A = self._register(i, j)
        if z is None:
            return None
        try:
            cov = self.cov_scale * self.ground_sigma ** 2 * np.linalg.inv(rigid_information(A))
        except np.linalg.LinAlgError:
            return None
        Di, Dj = self.entries[i]['D'], self.entries[j]['D']
        # image instants -> keyframe instants: z_kf = Dj z Di^-1; right perturbation by Ad(Di)
        zk = Dj.compose(gtsam.Pose2(*z)).compose(Di.inverse())
        Ad = Di.AdjointMap()
        cov = Ad @ cov @ Ad.T
        return zk, 0.5 * (cov + cov.T), n

    # ------------------------------------------------------------------ null
    def add_null(self, i: int, keys) -> int:
        """Register i against ``keys`` — keyframes it cannot be seeing, as retrieved — each pair once;
        their inlier counts join the pool. Returns the number of draws."""
        n = 0
        for j in keys:
            if i in self.entries and j in self.entries and (i, j) not in self.drawn:
                self.drawn.add((i, j))
                self.null.append(self._register(i, j)[1])
                n += 1
        return n

    def ready(self) -> bool:
        return len(self.null) >= self.null_min

    def p_value(self, n: int) -> float:
        null = np.asarray(self.null)
        return float((1.0 + np.sum(null >= n)) / (len(null) + 1.0))

    def critical(self) -> int:
        """Smallest inlier count significant against the pool as it is (-1: pool too small)."""
        null = np.sort(np.asarray(self.null))
        k = int(np.floor(self.alpha * (len(null) + 1.0) - 1.0))   # null values allowed >= n
        if k < 0:
            return -1
        return int(null[len(null) - 1 - k] + 1) if k < len(null) else 0

    def significant(self, n: int) -> bool:
        return self.ready() and self.p_value(n) <= self.alpha
