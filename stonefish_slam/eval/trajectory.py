"""Planar trajectory metrics against ground truth — the localization yardstick.

Definitions are those of the project plan (02_work/2026-12-07_…/PLAN.md §2.1),
ported from the first v2.7 replay's metrics.py (krit_incoming/replays/2026-12-07_v27):

    N1   final horizontal error / ground-truth path length x 100 %   (primary, target < 10 %)
    N2   relative translation error over path segments of L m, per segment length,
         divided by L x 100 % (KITTI-style, Geiger et al. CVPR 2012)
    N3   time mean of (horizontal error / distance travelled so far) x 100 %
    R    fraction of grid times with horizontal error <= tau and heading error <= 5 deg
         (Sattler et al. CVPR 2018 "(X m, Y deg)" recall), tau in 0.25 / 0.5 / 1 / 2 m
    ATE  RMSE of horizontal error (Sturm et al. IROS 2012)
    heading RMSE in degrees

Both trajectories are resampled on a common 1 s grid by linear interpolation
(heading unwrapped first): a time grid, not keyframes, because keyframe
triggers bias the sample. Three alignments are reported, all SE(2) without
scale:

    first    the estimate's first grid pose is moved onto ground truth's — the
             primary one; a whole-trajectory fit absorbs uniform shrinkage and
             hides drift (finding/028)
    umeyama  least-squares SE(2) over all positions (Umeyama 1991), for
             comparison with other groups and the literature
    none     as recorded

Pure numpy. Rows are ``(t, x, y, z, yaw)``; extra columns are ignored.
"""
from __future__ import annotations

from typing import Dict, Iterable, Optional, Sequence

import numpy as np

TAUS = (0.25, 0.5, 1.0, 2.0)          # m, recall thresholds (operator, 12-07)
HEADING_TOL_DEG = 5.0                 # deg, recall heading threshold (operator, 12-07)
SEGMENT_LENGTHS = (5.0, 10.0, 20.0, 50.0)   # m, N2 segment lengths (PLAN §2.1)
N3_MIN_DISTANCE = 5.0                 # m, N3 skips the first metres where error/distance blows up
ALIGNMENTS = ('first', 'umeyama', 'none')


def wrap_angle(a):
    """Wrap radians to [-pi, pi)."""
    return (np.asarray(a) + np.pi) % (2.0 * np.pi) - np.pi


def unique_sorted(traj: np.ndarray) -> np.ndarray:
    """Rows sorted by time with duplicate stamps removed (first occurrence kept)."""
    traj = np.asarray(traj, dtype=float)
    traj = traj[np.argsort(traj[:, 0], kind='stable')]
    _, idx = np.unique(traj[:, 0], return_index=True)
    return traj[idx]


def resample(traj: np.ndarray, times: np.ndarray) -> np.ndarray:
    """Linear interpolation of x, y and unwrapped heading at `times`.

    Returns:
        (len(times), 3) array of x, y, heading (heading continuous, not wrapped).
    """
    t = traj[:, 0]
    return np.stack([np.interp(times, t, traj[:, 1]),
                     np.interp(times, t, traj[:, 2]),
                     np.interp(times, t, np.unwrap(traj[:, 4]))], axis=1)


def rot2(theta: float) -> np.ndarray:
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s], [s, c]])


def umeyama_se2(src: np.ndarray, dst: np.ndarray):
    """Rotation angle and translation minimising sum |R src + t - dst|^2 (no scale).

    Umeyama, "Least-squares estimation of transformation parameters between two
    point patterns", IEEE TPAMI 13(4), 1991 — the reflection guard is the det sign.
    """
    ms, md = src.mean(axis=0), dst.mean(axis=0)
    h = (src - ms).T @ (dst - md)
    u, _, vt = np.linalg.svd(h)
    d = np.sign(np.linalg.det(vt.T @ u.T))
    r = vt.T @ np.diag([1.0, d]) @ u.T
    return float(np.arctan2(r[1, 0], r[0, 0])), md - r @ ms


def path_length(xy: np.ndarray) -> float:
    return float(np.sum(np.linalg.norm(np.diff(xy, axis=0), axis=1)))


def cumulative_distance(xy: np.ndarray) -> np.ndarray:
    return np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]


def relative_translation_error(est_xy, est_yaw, gt_xy, gt_yaw, length: float):
    """Mean relative translation error (%) over ground-truth path segments of `length` m.

    For every start sample i the segment ends at the first sample j whose
    ground-truth distance is at least d_i + length. The displacement i -> j is
    expressed in each trajectory's own heading frame at i, so the value does
    not depend on the alignment. Error = |rel_est - rel_gt| / (d_j - d_i).

    Returns:
        (mean error in %, number of segments); (nan, 0) if the path is shorter.
    """
    d = cumulative_distance(gt_xy)
    errs = []
    for i in range(len(gt_xy)):
        j = int(np.searchsorted(d, d[i] + length))
        if j >= len(gt_xy):
            break
        rel_e = rot2(-est_yaw[i]) @ (est_xy[j] - est_xy[i])
        rel_g = rot2(-gt_yaw[i]) @ (gt_xy[j] - gt_xy[i])
        errs.append(np.linalg.norm(rel_e - rel_g) / (d[j] - d[i]))
    if not errs:
        return float('nan'), 0
    return 100.0 * float(np.mean(errs)), len(errs)


def align(est: np.ndarray, gt: np.ndarray, mode: str):
    """SE(2) that maps the resampled estimate onto ground truth.

    Args:
        est, gt: (N, 3) x, y, heading on the same grid.
        mode: 'first' | 'umeyama' | 'none'.

    Returns:
        (theta, translation[2]).
    """
    if mode == 'none':
        return 0.0, np.zeros(2)
    if mode == 'first':
        theta = float(gt[0, 2] - est[0, 2])
        return theta, gt[0, :2] - rot2(theta) @ est[0, :2]
    if mode == 'umeyama':
        return umeyama_se2(est[:, :2], gt[:, :2])
    raise ValueError(f"alignment {mode!r}: expected one of {ALIGNMENTS}")


def errors_on_grid(est_traj: np.ndarray, gt_traj: np.ndarray, t0: Optional[float] = None,
                   t1: Optional[float] = None, dt: float = 1.0, mode: str = 'first'):
    """Aligned estimate, ground truth and per-time errors on the common grid.

    The grid runs from ceil(max(starts, t0)) to floor(min(ends, t1)) in `dt` steps.

    Returns:
        dict with ``t`` (grid), ``est`` / ``gt`` ((N, 3) aligned x, y, heading),
        ``pos_err`` (m), ``yaw_err`` (rad, absolute, wrapped).
    """
    est_traj, gt_traj = unique_sorted(est_traj), unique_sorted(gt_traj)
    lo = max(est_traj[0, 0], gt_traj[0, 0])
    hi = min(est_traj[-1, 0], gt_traj[-1, 0])
    if t0 is not None:
        lo = max(lo, t0)
    if t1 is not None:
        hi = min(hi, t1)
    grid = np.arange(np.ceil(lo), np.floor(hi) + 1e-9, dt)
    if len(grid) < 2:
        raise ValueError(f"fewer than two grid samples in [{lo}, {hi}]")
    est, gt = resample(est_traj, grid), resample(gt_traj, grid)
    theta, trans = align(est, gt, mode)
    est_a = np.column_stack([est[:, :2] @ rot2(theta).T + trans, est[:, 2] + theta])
    return {
        't': grid,
        'est': est_a,
        'gt': gt,
        'pos_err': np.linalg.norm(est_a[:, :2] - gt[:, :2], axis=1),
        'yaw_err': np.abs(wrap_angle(est_a[:, 2] - gt[:, 2])),
    }


def metrics_from_errors(e: dict, taus: Iterable[float] = TAUS,
                        heading_tol_deg: float = HEADING_TOL_DEG,
                        lengths: Sequence[float] = SEGMENT_LENGTHS) -> Dict[str, float]:
    """All scalar metrics from `errors_on_grid` output."""
    err, yerr = e['pos_err'], e['yaw_err']
    gt_xy, est_xy = e['gt'][:, :2], e['est'][:, :2]
    dist = cumulative_distance(gt_xy)
    out = {
        'ate_rmse': float(np.sqrt(np.mean(err ** 2))),
        'ate_mean': float(np.mean(err)),
        'ate_max': float(np.max(err)),
        'final_err': float(err[-1]),
        'yaw_rmse_deg': float(np.degrees(np.sqrt(np.mean(yerr ** 2)))),
        'len_est': path_length(est_xy),
        'len_gt': float(dist[-1]),
        'N1_final_over_gtlen_pct': (float(100.0 * err[-1] / dist[-1])
                                    if dist[-1] > 0 else float('nan')),
    }
    tol = np.radians(heading_tol_deg)
    for tau in taus:
        out[f'Rloc_{tau}'] = float(np.mean((err <= tau) & (yerr <= tol)))
    per_length = []
    for length in lengths:
        value, n = relative_translation_error(est_xy, e['est'][:, 2], gt_xy, e['gt'][:, 2], length)
        key = f'rte_{length:g}'
        out[key], out[f'{key}_n'] = value, n
        if n:
            per_length.append(value)
    # N2 as one number: each segment length weighted equally.
    out['N2_mean_pct'] = float(np.mean(per_length)) if per_length else float('nan')
    m = dist >= N3_MIN_DISTANCE
    out['N3_mean_err_over_dist_pct'] = (float(100.0 * np.mean(err[m] / dist[m]))
                                        if m.any() else float('nan'))
    return out


def improvement_over_reference(est_metrics: Dict[str, float], ref_metrics: Dict[str, float],
                               key: str = 'ate_mean') -> float:
    """1 - err_est / err_ref: the gain of an estimate over the input navigation.

    The SSS-SLAM item of the project plan (rev.14) scores "mean positioning error
    improvement over dead reckoning" this way, so ``key`` defaults to the mean
    horizontal position error. Positive = better than the reference, 0.3 = 30 %
    less error. Both metrics must come from the same window and alignment.
    """
    ref = ref_metrics[key]
    return float(1.0 - est_metrics[key] / ref) if ref > 0 else float('nan')

def evaluate(est_traj: np.ndarray, gt_traj: np.ndarray, t0: Optional[float] = None,
             t1: Optional[float] = None, dt: float = 1.0,
             alignments: Sequence[str] = ALIGNMENTS) -> dict:
    """Every metric under every alignment.

    Args:
        est_traj, gt_traj: rows (t, x, y, z, yaw); t in seconds, yaw in rad.
        t0, t1: optional evaluation window (s).
        dt: grid step (s).

    Returns:
        ``{'n_grid', 'window_s', <alignment>: {metric: value}}``.
    """
    out = {}
    for mode in alignments:
        e = errors_on_grid(est_traj, gt_traj, t0, t1, dt, mode)
        out.setdefault('n_grid', len(e['t']))
        out.setdefault('window_s', [float(e['t'][0]), float(e['t'][-1])])
        out[mode] = metrics_from_errors(e)
    return out
