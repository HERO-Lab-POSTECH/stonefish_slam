"""Noise-model calibration from the SLAM node's per-keyframe log (`[INSTR] kf` lines).

The fusion profile needs three numbers that are not on any datasheet for an
aided navigation output or for an ICP registration: the navigation random-walk
density ``odom_noise_density`` and the scale ``ssm.icp_covariance_scale`` that
turns the closed-form point-to-line covariance (Censi-type, correspondences
held fixed, hence overconfident) into a consistent one. They are fitted here,
offline, on one stretch of a run and judged on another.

    with a reference trajectory  (simulation ground truth; tank: ceiling camera,
    laser tracker; sea: surface GPS, USBL) -- offline training labels only
        nav_noise_density      q_i^2 = mean(e_i^2 / dt)          random-walk ML
        icp_scale_from_nees    alpha = median(e' C^-1 e) / median(chi2_3)
    without one (the deployment path)
        icp_scale_from_innovation
            nu = nav increment (-) ICP increment needs no reference; with the
            navigation covariance fixed (a sensor spec or an earlier fit),
            median(nu' (alpha C + Q dt)^-1 nu) = median(chi2_3)

Medians rather than means, so that the heavy tail (wrong registrations, which
the Cauchy kernel handles in the graph) does not set the scale.

    python3 -m stonefish_slam.eval.noise_calibration KF_LOG [--bag BAG --ref TOPIC]
                                                     [--q QX,QY,QYAW] [--t0 T] [--t1 T]
"""
import argparse
import json
import re
from typing import Dict, List, Optional, Sequence

import numpy as np

from stonefish_slam.eval.trajectory import wrap_angle

# median of the chi-square distribution with 3 degrees of freedom (Pose2 residual),
# scipy.stats.chi2.ppf(0.5, 3); the test recomputes it.
CHI2_3_MEDIAN = 2.3659738843753377

_FIELD = re.compile(r'(\w+)=([^ ]+)')


# ---------------------------------------------------------------- Pose2 helpers (x, y, theta)

def se2_between(a: Sequence[float], b: Sequence[float]) -> np.ndarray:
    """a^-1 * b for poses (x, y, theta)."""
    c, s = np.cos(a[2]), np.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return np.array([c * dx + s * dy, -s * dx + c * dy, wrap_angle(b[2] - a[2])])


def se2_log(p: Sequence[float]) -> np.ndarray:
    """Tangent vector (v_x, v_y, w) of the pose p on SE(2) (gtsam Pose2.Logmap convention)."""
    x, y, w = float(p[0]), float(p[1]), float(wrap_angle(p[2]))
    # V(w)^-1 = [[a, w/2], [-w/2, a]] with a = (w/2) cot(w/2); its series below 1e-4 rad
    # (1 - cos w underflows to 0 for |w| < ~1e-8, so the closed form cannot be used there)
    half = 0.5 * w
    a = 1.0 - w * w / 12.0 if abs(w) < 1e-4 else half / np.tan(half)
    return np.array([a * x + half * y, -half * x + a * y, w])


def increment_error(z_ref: Sequence[float], z: Sequence[float]) -> np.ndarray:
    """Right-perturbation error of the increment z against the reference z_ref."""
    return se2_log(se2_between(z_ref, z))


# ---------------------------------------------------------------- log records

def parse_kf_line(line: str) -> Optional[dict]:
    """One `[INSTR] kf` line -> record, or None for any other line."""
    if '[INSTR] kf ' not in line:
        return None
    d = dict(_FIELD.findall(line.split('[INSTR] kf ', 1)[1]))

    def v3(key):
        return np.array([float(v) for v in d[key].split(',')])

    def c6(key):
        c = [float(v) for v in d[key].split(',')]
        if not np.all(np.isfinite(c)):
            return None
        return np.array([[c[0], c[1], c[2]], [c[1], c[3], c[4]], [c[2], c[4], c[5]]])

    return dict(src=int(d['src']), tgt=int(d['tgt']), t_src=int(d['t_src']) * 1e-9,
                t_tgt=int(d['t_tgt']) * 1e-9, nav=v3('nav'), icp=v3('icp'), seed=v3('seed'),
                seed_src=d['seed_src'], accepted=bool(int(d['accepted'])),
                cov_p2p=c6('hcov'), cov_p2l=c6('lcov'))


def read_kf_log(path: str) -> List[dict]:
    with open(path) as f:
        recs = [r for r in (parse_kf_line(line) for line in f) if r is not None]
    return sorted(recs, key=lambda r: r['src'])


def reference_increments(recs: List[dict], ref: np.ndarray) -> List[np.ndarray]:
    """Reference increment target -> source keyframe from a trajectory (t, x, y, z, yaw)."""
    ref = ref[np.argsort(ref[:, 0])]
    yaw = np.unwrap(ref[:, 4])

    def pose(t):
        return np.array([np.interp(t, ref[:, 0], ref[:, 1]), np.interp(t, ref[:, 0], ref[:, 2]),
                         np.interp(t, ref[:, 0], yaw)])

    return [se2_between(pose(r['t_tgt']), pose(r['t_src'])) for r in recs]


# ---------------------------------------------------------------- estimators

def nav_noise_density(errors: np.ndarray, dts: np.ndarray) -> np.ndarray:
    """Maximum-likelihood random-walk density per axis: increment error e ~ N(0, q^2 dt)."""
    errors, dts = np.asarray(errors, float), np.asarray(dts, float)
    return np.sqrt(np.mean(errors ** 2 / dts[:, None], axis=0))


def _median_nis(vectors, covs) -> float:
    return float(np.median([v @ np.linalg.solve(c, v) for v, c in zip(vectors, covs)]))


def icp_scale_from_nees(errors, covs) -> float:
    """alpha such that alpha * cov is median-consistent with the reference errors."""
    return _median_nis(errors, covs) / CHI2_3_MEDIAN


def icp_scale_from_innovation(innovations, icp_covs, nav_covs, lo: float = 1e-6, hi: float = 1e12) -> float:
    """alpha solving median(nu' (alpha C_icp + C_nav)^-1 nu) = median(chi2_3), no reference.

    The median NIS falls monotonically in alpha, so a log-space bisection finds
    it. Returns ``lo`` when the navigation covariance alone already explains
    the innovations (ICP adds nothing measurable) and ``hi`` when no scale in
    range does.
    """
    def nis(alpha):
        return _median_nis(innovations, [alpha * ci + cn for ci, cn in zip(icp_covs, nav_covs)])

    if nis(lo) <= CHI2_3_MEDIAN:
        return lo
    if nis(hi) > CHI2_3_MEDIAN:
        return hi
    for _ in range(200):
        mid = np.sqrt(lo * hi)
        lo, hi = (mid, hi) if nis(mid) > CHI2_3_MEDIAN else (lo, mid)
    return float(np.sqrt(lo * hi))


# ---------------------------------------------------------------- one call

def calibrate(recs: List[dict], ref_increments: Optional[List[np.ndarray]] = None,
              q: Optional[Sequence[float]] = None, t0: Optional[float] = None,
              t1: Optional[float] = None) -> Dict[str, object]:
    """Fit on the records whose source keyframe lies in [t0, t1].

    ``q`` (sensor spec) fixes the navigation covariance; without it q is fitted
    from ``ref_increments``. The ICP scale comes from the reference when there
    is one, and always from the innovations as well.
    """
    sel = [i for i, r in enumerate(recs)
           if (t0 is None or r['t_src'] >= t0) and (t1 is None or r['t_src'] <= t1)]
    dts = np.array([recs[i]['t_src'] - recs[i]['t_tgt'] for i in sel])
    out: Dict[str, object] = {'n_records': len(sel)}
    if ref_increments is not None:
        e_nav = np.array([increment_error(ref_increments[i], recs[i]['nav']) for i in sel])
        out['q_reference'] = nav_noise_density(e_nav, dts).tolist()
    if q is None:
        if 'q_reference' not in out:
            raise ValueError('need either a sensor-spec q or a reference trajectory')
        q = out['q_reference']
    q = np.asarray(q, float)
    out['q_used'] = q.tolist()
    used = [(i, dt) for i, dt in zip(sel, dts)
            if recs[i]['accepted'] and np.all(np.isfinite(recs[i]['icp'])) and recs[i]['cov_p2l'] is not None]
    out['n_icp'] = len(used)
    if not used:
        return out
    covs = [recs[i]['cov_p2l'] for i, _ in used]
    if ref_increments is not None:
        out['alpha_p2l_reference'] = icp_scale_from_nees(
            [increment_error(ref_increments[i], recs[i]['icp']) for i, _ in used], covs)
    out['alpha_p2l_innovation'] = icp_scale_from_innovation(
        [increment_error(recs[i]['nav'], recs[i]['icp']) for i, _ in used], covs,
        [np.diag(q ** 2 * dt) for _, dt in used])
    return out


def velocity_hold_density(nav: np.ndarray, lags=(1, 2, 5, 10, 20, 30, 45, 60), step: float = 0.2) -> float:
    """Acceleration density q_a (m^2/s^3) of the held-velocity model (core/nav_covariance.py), from a
    dead-reckoning trajectory alone -- no reference needed.

    The body velocity of dead reckoning (its own step displacement rotated into the step's
    heading) is resampled every `step` s; for a random walk with density q the change over a lag
    tau has variance q tau per axis. The value is the smallest q that covers the measured change
    D(tau) = mean (v(t + tau) - v(t))^2 at every lag and on both axes: max D(tau) / tau.

    Args:
        nav: rows (t, x, y, z, yaw), sorted by time.
    """
    t, psi = nav[:, 0], nav[:, 4]
    d = np.diff(nav[:, 1:3], axis=0)
    dt = np.diff(t)
    c, s = np.cos(psi[:-1]), np.sin(psi[:-1])
    vb = np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]], 1) / dt[:, None]
    tm = 0.5 * (t[1:] + t[:-1])
    grid = np.arange(tm[0], tm[-1], step)
    v = np.stack([np.interp(grid, tm, vb[:, 0]), np.interp(grid, tm, vb[:, 1])], 1)
    q = 0.0
    for tau in lags:
        k = int(round(tau / step))
        if 0 < k < len(v):
            q = max(q, float(np.max(np.mean((v[k:] - v[:-k]) ** 2, axis=0))) / (k * step))
    return q


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('kf_log', help='file holding the node log (only `[INSTR] kf` lines are read)')
    ap.add_argument('--bag', help='bag with the reference trajectory (offline training label)')
    ap.add_argument('--ref', help='reference trajectory topic in --bag')
    ap.add_argument('--q', help='sensor-spec navigation density qx,qy,qyaw (m/sqrt s, m/sqrt s, rad/sqrt s)')
    ap.add_argument('--t0', type=float, help='fit window start (source keyframe stamp, s)')
    ap.add_argument('--t1', type=float, help='fit window end')
    ap.add_argument('--out', help='write the result as JSON')
    a = ap.parse_args(argv)
    recs = read_kf_log(a.kf_log)
    ref_inc = None
    if a.bag:
        from stonefish_slam.eval.bag_io import read_trajectories
        ref_inc = reference_increments(recs, read_trajectories(a.bag, [a.ref])[a.ref])
    q = [float(v) for v in a.q.split(',')] if a.q else None
    res = calibrate(recs, ref_inc, q, a.t0, a.t1)
    print(json.dumps(res, indent=1))
    if a.out:
        with open(a.out, 'w') as f:
            json.dump(res, f, indent=1)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
