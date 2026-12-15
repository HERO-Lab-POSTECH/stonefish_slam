"""Local uniqueness of a sonar loop registration: is there a rival the registration is not clearly better than?

The overlap f(x) of a candidate has, inside the region the gate accepts, more than one peak when the floor
pattern repeats. A registration z that a rival peak fits as well (or better) is one of several; it is a loop
only if it beats every rival it must be told from. Olson (Robotics and Autonomous Systems 57(12), 2009, §2,
"local uniqueness": no similar loop closure nearby) asks the same of a place recognition; his test is an
eigenvalue ratio of a hypothesis set's consistency matrix, which a single registration does not have, so the
statement is carried over to the overlap surface (krit tracks/goal3-local-uniqueness-lit.md §2, §5.2).

The test, per rival x (a peak in the region R, more than rho from z, overlapping the target at more points than z
does, at the grid's own value or after the same local search the registration used):
  a_k = [point k of the source cloud has a target point within rho when the cloud sits at z],
  b_k = [the same at x]  (the per-point indicators whose mean is the overlap `overlap_fn`),
  n01 = #(a=0, b=1), n10 = #(a=1, b=0), p = P(X >= n01) with X ~ Bin(n01 + n10, 1/2)  (one-sided exact McNemar,
  null: the rival is not better). The candidate is not unique when some rival has p <= alpha, alpha = the loop
  module's own significance level, 1 - confidence. No new constant; several rivals are not corrected for (that errs
  toward blocking). Region R is the gate's: Log(mu^-1 x)^T (Sigma_rel + Sigma_z)^-1 Log(mu^-1 x) <= chi2_3.

Known limit: neighbouring points see the same floor and agree or disagree together, so p is optimistic.
Inputs are the graph's prediction, its covariances, the two point clouds and rho; nothing from ground truth.
"""
import gtsam
import numpy as np
from scipy import ndimage
from scipy.stats import binom

# m. Resolution of the raster of "a source point lands within rho of a target point", used only to find where the
# rivals' peaks are on the grid; every comparison below uses the exact overlap. A computing resolution, not a threshold
# (the same class as the local search's xatol = rho / 4).
CELL = 0.02


def mcnemar_p(n01: int, n10: int) -> float:
    """One-sided exact McNemar p: P(X >= n01), X ~ Bin(n01 + n10, 1/2); 1 when no point disagrees."""
    return float(binom.sf(n01 - 1, n01 + n10, 0.5)) if n01 + n10 else 1.0


def local_uniqueness(lc, ctx, z: gtsam.Pose2, cov: np.ndarray, source: np.ndarray, target: np.ndarray, tree,
                     alpha: float):
    """Test registration ``z`` (measurement covariance ``cov``) of attempt ``ctx`` against its rivals.

    ``lc`` is the LoopClosure (rho, chi2_3, local_max); ``source`` / ``target`` the two clouds of the attempt and
    ``tree`` the target's k-d tree. Returns (blocked, (p, n01, n10) of the rival with the smallest p, number of rivals).
    """
    rho = lc.rho
    zv = np.array([z.x(), z.y(), z.theta()])

    def hits(x):
        c, s_ = np.cos(x[2]), np.sin(x[2])
        q = np.c_[x[0] + c * source[:, 0] - s_ * source[:, 1], x[1] + s_ * source[:, 0] + c * source[:, 1]]
        return np.isfinite(tree.query(q, distance_upper_bound=rho)[0])
    f = lambda x: float(np.mean(hits(x)))  # noqa: E731  (= overlap_fn)
    fz = f(zv)
    mu = ctx.prior
    S = np.asarray(ctx.cov_rel, float) + np.asarray(cov, float)
    Si = np.linalg.inv(0.5 * (S + S.T))
    chi = lc.chi2_3
    r_typ = float(np.median(np.hypot(source[:, 0], source[:, 1])))
    step = np.array([rho / 2, rho / 2, rho / (2 * max(r_typ, rho))])
    half = np.sqrt(chi * np.diag(S))
    axes = [np.arange(-np.floor(h / st) * st, h + 1e-9, st) for h, st in zip(half, step)]
    E = np.stack(np.meshgrid(*axes, indexing='ij'), -1)
    inR = np.einsum('...i,ij,...j->...', E, Si, E) <= chi
    lo, hi = target.min(0) - rho - CELL, target.max(0) + rho + CELL
    nx, ny = (np.ceil((hi - lo) / CELL)).astype(int)
    CX, CY = np.meshgrid(lo[0] + (np.arange(nx) + 0.5) * CELL, lo[1] + (np.arange(ny) + 0.5) * CELL, indexing='ij')
    B = np.isfinite(tree.query(np.c_[CX.ravel(), CY.ravel()], distance_upper_bound=rho)[0]).reshape(nx, ny)
    P = np.array([[p.x(), p.y(), p.theta()] for p in (mu.compose(gtsam.Pose2.Expmap(e)) for e in E[inR])])
    vals = np.empty(len(P))
    for a in range(0, len(P), 1000):
        p = P[a:a + 1000]
        c, s_ = np.cos(p[:, 2])[:, None], np.sin(p[:, 2])[:, None]
        ix = np.floor((p[:, 0:1] + c * source[None, :, 0] - s_ * source[None, :, 1] - lo[0]) / CELL).astype(int)
        iy = np.floor((p[:, 1:2] + s_ * source[None, :, 0] + c * source[None, :, 1] - lo[1]) / CELL).astype(int)
        ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
        hit = np.zeros(ix.shape, bool)
        hit[ok] = B[ix[ok], iy[ok]]
        vals[a:a + 1000] = hit.mean(1)
    F = np.full(inR.shape, -np.inf)
    F[inR] = vals
    peak = inR & (F >= ndimage.maximum_filter(F, size=3, mode='constant', cval=-np.inf))
    lab, n = ndimage.label(peak, structure=np.ones((3, 3, 3)))
    Pg = np.full(inR.shape + (3,), np.nan)
    Pg[inR] = P
    rivals = []
    for k in range(1, n + 1):
        m = np.argwhere(lab == k)
        x0 = Pg[tuple(m[np.argmax(F[tuple(m.T)])])]
        if np.hypot(*(x0[:2] - zv[:2])) <= rho:
            continue
        x, fx = lc.local_max(f, x0, ctx.cov_rel)
        e = gtsam.Pose2.Logmap(mu.between(gtsam.Pose2(*x)))
        if e @ Si @ e <= chi and np.hypot(*(x[:2] - zv[:2])) > rho and fx > fz:
            rivals.append(np.asarray(x, float))
        if f(x0) > fz:
            rivals.append(x0)
    a_ = hits(zv)
    best = (1.0, 0, 0)
    for x in rivals:
        b_ = hits(x)
        n01, n10 = int(np.sum(~a_ & b_)), int(np.sum(a_ & ~b_))
        p = mcnemar_p(n01, n10)
        if p < best[0]:
            best = (p, n01, n10)
    return best[0] <= alpha, best, len(rivals)
