"""Heading-bias state and the loop gate's prior (krit tracks/cov-consistency-design.md, 12-14).

The one module that handles the navigation's systematic heading error. Off (``heading_bias.enable``
false, the default) it is not built and every path runs as before.

Model (design §4.2 (a)). The navigation heading of keyframe k is psi^m_k = psi_k + e_k + white noise,
with e_k = g_k^T Theta, Theta = [B, C, d] (first-harmonic compass deviation and heading drift) and
g_k = [sin psi^m_k - sin psi^m_0, cos psi^m_k - cos psi^m_0, t_k - t_0]; e is zero at the first keyframe
(the navigation subtracts its first yaw). Theta is one graph variable with the sensor datasheet's prior.
Constant offsets cancel in relative poses; the DVL scale s is not a state (it is not observed on these
paths and a loop's baseline bounds it) and enters the gate as a consider term sigma_s^2 rho rho^T.

What it gives the graph (§4.2 (b), (c)): the per-keyframe absolute-heading factor becomes a two-key
factor r_k = wrap(theta_k - psi^m_k) + g_k^T Theta on (X(k), Theta), sigma = odom_heading_sigma —
linear in both, equal to today's unary factor at Theta = 0 — and Theta's prior. The sequential
relative-motion factors (sonar ICP, camera VO) enter as translation only (translation_only): Theta learns
from its prior and the loops, not from the sequential rotations against the navigation heading (krit
cov-consistency.md §4.8, 12-15 — code review R1 reverted).

What it gives the loop module (§4.2 (e')): the navigation-alone relative covariance of keyframe i in
j's frame, rotated into the gate's frame (the prediction's, i),

    Sigma_rel = T (Sigma_odo + Sigma_chain + Sigma_s + G P_Theta G^T) T^T,   T = blkdiag(R(dpsi_pred)^T, 1)

from prefix sums over keyframes (O(1) per pair): Sigma_odo + Sigma_chain is the joint relative
covariance of the node's navigation-only graph (position-only increments in their own end frame, one
heading factor per keyframe k >= 1, the start prior on keyframe 0 — checked against gtsam.Marginals);
Sigma_s the DVL scale's consider term; G the bias Jacobian. Two forms of G: the gate's uses the
interval's middle heading and time (the navigation turned each step by it, so this is the true
prediction error before a loop), the graph's uses the interval's start (the graph turns an increment by
the previous keyframe's heading, where the heading factor and Theta act) — the joint guard and the
comparisons with gtsam use that one.

The node feeds it what it put in the graph: each keyframe's navigation pose and stamp and the position
covariance of the increment factor it added (C_l). Nothing else is read — no ground truth, no
evaluation module (test_estimator_does_not_import_eval).
"""

from __future__ import annotations

from typing import Optional

import gtsam
import numpy as np

from stonefish_slam.utils.conversions import X, Theta

_J = np.array([[0.0, -1.0], [1.0, 0.0]])


def _rot(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s], [s, c]])


def _wrap(a: float) -> float:
    return float((a + np.pi) % (2.0 * np.pi) - np.pi)


def _adjoint(pose: gtsam.Pose2) -> np.ndarray:
    c, s = np.cos(pose.theta()), np.sin(pose.theta())
    return np.array([[c, -s, pose.y()], [s, c, -pose.x()], [0.0, 0.0, 1.0]])


class HeadingBiasModel:
    """Theta's prior and graph factors, and the prefix sums of the loop gate's prior.

    Args:
        deviation_sigma: prior sigma of B and C (rad), the compass's heading accuracy.
        drift_sigma: prior sigma of d (rad/s); 0 leaves the drift out (a heading bound to the
            magnetic field has none).
        scale_sigma: DVL scale factor sigma (fraction) of the consider term; 0 = none.
        heading_sigma: the white heading sigma of the per-keyframe factor (odom_heading_sigma, > 0).
        start_heading_sigma: heading sigma of the start prior on keyframe 0 (slam_prior_noise[2]).
        state: True — Theta is a graph variable and P_theta follows its marginal (design A);
            False — no variable, the gate uses the prior (the B1 comparison).
    """

    def __init__(self, deviation_sigma: float, drift_sigma: float, scale_sigma: float,
                 heading_sigma: float, start_heading_sigma: float, state: bool = True):
        # NaN (a sigma no profile gave) fails every comparison and is refused; 0 is a value for drift and scale
        if not (deviation_sigma > 0.0 and drift_sigma >= 0.0 and scale_sigma >= 0.0):
            raise ValueError(f"heading_bias sigmas: deviation {deviation_sigma} must be > 0, drift "
                             f"{drift_sigma} and scale {scale_sigma} >= 0 (nan = not given)")
        if not heading_sigma > 0.0:
            raise ValueError(f"heading_bias needs odom_heading_sigma > 0 (the per-keyframe heading factor "
                             f"carries Theta), got {heading_sigma}")
        if not start_heading_sigma > 0.0:
            raise ValueError(f"start heading sigma {start_heading_sigma} must be > 0")
        # A zero drift sigma keeps d in the state with a vanishing prior so the variable's dimension
        # does not depend on the profile (1e-12 rad/s: 4e-9 deg/h).
        self.prior_cov = np.diag([deviation_sigma ** 2, deviation_sigma ** 2, max(drift_sigma, 1e-12) ** 2])
        self.sigma_psi = float(heading_sigma)
        self.sigma_0 = float(start_heading_sigma)
        self.sigma_s = float(scale_sigma)
        self.state = bool(state)
        self.key = Theta()
        self.P_theta = self.prior_cov.copy()   # Theta's marginal after the last update (the prior until then)
        self.theta_hat = np.zeros(3)           # Theta's estimate after the last update (state True)
        self.marginal_fallback = 0             # conditional marginals that failed (FactorGraph.update_graph)
        self._psi, self._t, self._p = [], [], []
        # prefix sums over increments l <= n (entry n = keyframe n; entry 0 = zeros)
        self._S1, self._Smid, self._Sstart, self._W, self._Q = [], [], [], [], []

    # ------------------------------------------------------------------ keyframes
    @property
    def n(self) -> int:
        return len(self._psi)

    def observe_keyframe(self, k: int, dr_pose: gtsam.Pose2, t: float, C: Optional[np.ndarray] = None) -> None:
        """Keyframe k (in order): its navigation pose and stamp, and for k >= 1 the 2x2 position
        covariance of the increment factor X(k-1) -> X(k) the graph got (in X(k)'s frame, as gtsam's
        BetweenFactorPose2 noise)."""
        if k != self.n:
            raise ValueError(f"keyframe {k} observed out of order (expected {self.n})")
        psi, p, t = float(dr_pose.theta()), np.array([dr_pose.x(), dr_pose.y()], float), float(t)
        if k == 0:
            S1, Smid, Sstart, W, Q = np.zeros(2), np.zeros((2, 3)), np.zeros((2, 3)), np.zeros((2, 2)), np.zeros((2, 2))
        else:
            if C is None:
                raise ValueError(f"keyframe {k}: the increment's position covariance is needed")
            C = np.asarray(C, float)[:2, :2]
            dp = p - self._p[-1]
            psi0, t0 = self._psi[-1], self._t[-1]
            pm, tm = psi0 + 0.5 * _wrap(psi - psi0), 0.5 * (t0 + t)
            R = _rot(psi)
            S1 = self._S1[-1] + dp
            Smid = self._Smid[-1] + np.outer(dp, [np.sin(pm), np.cos(pm), tm])
            Sstart = self._Sstart[-1] + np.outer(dp, [np.sin(psi0), np.cos(psi0), t0])
            W = self._W[-1] + R @ C @ R.T
            Q = self._Q[-1] + np.outer(dp, dp)
        self._psi.append(psi)
        self._t.append(t)
        self._p.append(p)
        for lst, v in ((self._S1, S1), (self._Smid, Smid), (self._Sstart, Sstart), (self._W, W), (self._Q, Q)):
            lst.append(v)

    @staticmethod
    def position_cov(noise_model) -> np.ndarray:
        """The 2x2 position covariance of an increment factor's noise model, as the graph reads it: a
        diagonal model with a free heading (precisions 1/x, 1/y, 0 — odom_heading_sigma > 0) gives
        diag(1/precision); any other its covariance's position block."""
        if isinstance(noise_model, gtsam.noiseModel.Diagonal):
            prec = np.asarray(noise_model.precisions(), float)
            if prec[2] == 0.0:
                return np.diag(1.0 / prec[:2])
        return np.asarray(noise_model.covariance(), float)[:2, :2]

    def _h(self, k: int) -> np.ndarray:
        return np.array([np.sin(self._psi[k]), np.cos(self._psi[k]), self._t[k]])

    def regressor(self, k: int) -> np.ndarray:
        """g_k: e_k = g_k^T Theta (zero at keyframe 0)."""
        return self._h(k) - self._h(0)

    # ------------------------------------------------------------------ graph
    def initial_value(self) -> np.ndarray:
        return np.zeros(3)

    def prior_factor(self):
        return gtsam.PriorFactorVector(self.key, np.zeros(3), gtsam.noiseModel.Gaussian.Covariance(self.prior_cov))

    def heading_factor(self, k: int):
        """r = wrap(theta_k - psi^m_k) + g_k^T Theta, sigma = heading_sigma, on (X(k), Theta).

        Linear in both (a Pose2 heading retracts additively), so a LinearContainerFactor holds it with
        no Python callback: Jacobian [0, 0, 1/sigma] on X(k), g_k^T / sigma on Theta, linearised at
        theta = psi^m_k, Theta = 0 where r = 0. Pose2's local coordinates wrap the heading."""
        g = self.regressor(k)
        jf = gtsam.JacobianFactor(X(k), np.array([[0.0, 0.0, 1.0 / self.sigma_psi]]), self.key,
                                  (g / self.sigma_psi).reshape(1, 3), np.zeros(1), gtsam.noiseModel.Unit.Create(1))
        lin = gtsam.Values()
        lin.insert(X(k), gtsam.Pose2(0.0, 0.0, self._psi[k]))
        lin.insert(self.key, np.zeros(3))
        return gtsam.LinearContainerFactor(jf, lin)

    @staticmethod
    def translation_only(cov) -> gtsam.noiseModel.Base:
        """Noise model of a sequential relative-motion factor (sonar ICP, camera VO) with the state on:
        the information of its translation's marginal, Sigma_tt^-1, on x and y; zero rows and columns on
        the heading.

        With its rotation, such a factor informs Theta before any loop: in a turn the heading factors put
        theta_k - theta_(k-1) = dpsi^m - dg^T Theta. On the lawnmower dumps the sonar match measured 88-90 %
        of the turns with a stated sigma about half its error there, and Theta-hat followed that error
        (krit cov-consistency.md §4.8, 12-15). The translation, in the first key's frame like the
        navigation increment's, carries nothing on the headings. odometry's position_only_precisions keeps
        a diagonal only; this keeps Sigma_tt's correlation.

        gtsam Gaussian.SqrtInformation with a zero last row (covariance() is NaN): LoopClosure.dump records
        it as [[Sigma_tt, 0], [0, inf]] and the offline replay rebuilds it from that."""
        c = np.asarray(cov, float)[:2, :2]
        R = np.zeros((3, 3))
        R[:2, :2] = np.linalg.cholesky(np.linalg.inv(0.5 * (c + c.T))).T
        return gtsam.noiseModel.Gaussian.SqrtInformation(R)

    def dump_record(self, factor):
        """LoopClosure.dump's record of this module's factors, None for any other:
        ('factor', 'HeadingBiasFactor', [k], (0, 0, psi^m_k), precisions [0, 0, 1/sigma^2], False) — the
        unary factor's record with its kind renamed, so a replay rebuilds it either way (two-key with the
        state, today's unary without) — and ('factor', 'HeadingBiasPrior', [0], (0, 0, 0), prior cov, False)."""
        keys = list(factor.keys())
        if self.key not in keys:
            return None
        if len(keys) == 1:
            return ('factor', 'HeadingBiasPrior', [0], (0.0, 0.0, 0.0), self.prior_cov.copy(), False)
        k = gtsam.Symbol([q for q in keys if q != self.key][0]).index()
        return ('factor', 'HeadingBiasFactor', [int(k)], (0.0, 0.0, self._psi[k]),
                np.array([0.0, 0.0, 1.0 / self.sigma_psi ** 2]), False)

    def log_line(self, key: int) -> str:
        """One line per keyframe with the state on: Theta-hat (B, C rad, d rad/s) and the sigmas of its marginal
        after that keyframe. Before the first loop only the prior acts (the sequential relative motions enter
        as translation only, translation_only), so the line shows what the loops move."""
        th, s = self.theta_hat, np.sqrt(np.diag(self.P_theta))
        return (f"[HBIAS] key={key} B={th[0]:.6e} C={th[1]:.6e} d={th[2]:.6e} "
                f"sB={s[0]:.6e} sC={s[1]:.6e} sd={s[2]:.6e} fallback={self.marginal_fallback}")

    def heading_residual(self, k: int, theta_k: float, Theta_value: np.ndarray) -> float:
        """The factor's residual (unwhitened), for checks."""
        return _wrap(theta_k - self._psi[k]) + float(self.regressor(k) @ np.asarray(Theta_value, float))

    def conditional_marginal(self, isam, key):
        """(covariance of ``key`` given Theta, Theta's marginal) from the joint marginal of (key, Theta).

        The pose marginal the loop module's search and the published covariance read keeps today's
        meaning — the graph's spread with the bias part taken out (Sigma_xx - Sigma_xT Sigma_TT^-1
        Sigma_Tx). gtsam's Python ISAM2 has no joint marginal, so the factors are linearised at
        ISAM2's own linearisation point and solved once (gtsam.Marginals)."""
        # ponytail: one batch elimination per keyframe (O(N)); PCM already pays it per attempt. Upgrade
        # path: a joint-marginal call on ISAM2's Bayes tree (not wrapped in Python gtsam 4.2).
        marg = gtsam.Marginals(isam.getFactorsUnsafe(), isam.getLinearizationPoint())
        kv = gtsam.KeyVector()
        kv.append(key)
        kv.append(self.key)
        jm = marg.jointMarginalCovariance(kv)
        Sxx, SxT, STT = np.asarray(jm.at(key, key)), np.asarray(jm.at(key, self.key)), np.asarray(jm.at(self.key, self.key))
        cond = Sxx - SxT @ np.linalg.solve(STT, SxT.T)
        return 0.5 * (cond + cond.T), 0.5 * (STT + STT.T)

    # ------------------------------------------------------------------ loop gate prior
    def jacobian(self, j: int, i: int, form: str = 'mid') -> np.ndarray:
        """G_ji (3x3): first-order change of keyframe i's navigation pose in j's frame (j's frame
        position, heading) per unit Theta. form 'mid' (the gate) or 'start' (the graph)."""
        S = self._Smid if form == 'mid' else self._Sstart
        d1 = self._S1[i] - self._S1[j]
        Gp = _rot(self._psi[j]).T @ _J @ ((S[i] - S[j]) - np.outer(d1, self._h(j)))
        return np.vstack([Gp, self._h(i) - self._h(j)])

    def nav_cov(self, j: int, i: int) -> np.ndarray:
        """Sigma_odo + Sigma_chain (j's frame): the navigation-only graph's joint relative covariance."""
        Rj = _rot(self._psi[j])
        S = np.zeros((3, 3))
        S[:2, :2] = Rj.T @ (self._W[i] - self._W[j]) @ Rj
        sj2 = (self.sigma_0 if j == 0 else self.sigma_psi) ** 2
        Qd = self._Q[i] - self._Q[j + 1]
        D = self._S1[i] - self._S1[j + 1]
        S[:2, :2] += Rj.T @ _J @ (self.sigma_psi ** 2 * Qd + sj2 * np.outer(D, D)) @ _J.T @ Rj
        S[:2, 2] = S[2, :2] = sj2 * (Rj.T @ _J @ D)
        S[2, 2] = self.sigma_psi ** 2 + sj2
        return S

    def scale_vector(self, j: int, i: int) -> np.ndarray:
        """[rho; 0] in j's frame: the DVL scale's first-order effect per unit scale error."""
        return np.r_[_rot(self._psi[j]).T @ (self._S1[i] - self._S1[j]), 0.0]

    @staticmethod
    def gate_frame(rel: gtsam.Pose2) -> np.ndarray:
        """T: j's frame -> the prediction's (i's) tangent frame."""
        T = np.eye(3)
        T[:2, :2] = _rot(rel.theta()).T
        return T

    def relative_cov(self, j: int, i: int, rel: gtsam.Pose2, P_theta: Optional[np.ndarray] = None,
                     form: str = 'mid') -> np.ndarray:
        """Sigma_rel of rel = x_j^-1 x_i in rel's tangent space (GTSAM right perturbation, as between_cov).

        P_theta None = the model's current one (the graph's marginal, or the prior with state False).
        j > i is the inverse pair's covariance carried through the adjoint."""
        if j == i:
            return np.zeros((3, 3))
        if j > i:
            inv = rel.inverse()
            A = _adjoint(inv)
            S = A @ self.relative_cov(i, j, inv, P_theta, form) @ A.T
            return 0.5 * (S + S.T)
        P = self.P_theta if P_theta is None else np.asarray(P_theta, float)
        G = self.jacobian(j, i, form)
        c = self.scale_vector(j, i)
        S = self.nav_cov(j, i) + self.sigma_s ** 2 * np.outer(c, c) + G @ P @ G.T
        T = self.gate_frame(rel)
        S = T @ S @ T.T
        return 0.5 * (S + S.T)

    # ------------------------------------------------------------------ joint guard helpers
    def scale_block(self, loops) -> np.ndarray:
        """sigma_s^2 c_k c_l^T over loops [(j, i, rel)], cross blocks included (one scale for all)."""
        c = np.concatenate([self.gate_frame(rel) @ self.scale_vector(j, i) for j, i, rel in loops])
        return self.sigma_s ** 2 * np.outer(c, c)

    def joint_block_cov(self, loops, P_theta: Optional[np.ndarray] = None) -> np.ndarray:
        """Covariance of the loops' prediction errors without gtsam.Marginals (the guard's fallback):
        each loop's start-form Sigma_rel, and between loops the odometry over their overlapping
        interval, Theta (T_k G_k P G_l^T T_l^T) and the scale. The heading chain's cross terms are left
        out (known limit: shared heading errors of two loops over one stretch are under-counted, so
        d^2 is over-stated — a consistent set is refused rather than a wrong one taken)."""
        P = self.P_theta if P_theta is None else np.asarray(P_theta, float)
        n = len(loops)
        S = np.zeros((3 * n, 3 * n))
        TG = []
        for j, i, rel in loops:
            if j > i:
                raise ValueError('joint_block_cov takes loops as (target j < source i)')
            TG.append(self.gate_frame(rel) @ self.jacobian(j, i, 'start'))
        for a, (ja, ia, ra) in enumerate(loops):
            Ta = self.gate_frame(ra)
            for b, (jb, ib, rb) in enumerate(loops):
                if b < a:
                    continue
                if a == b:
                    blk = self.relative_cov(ja, ia, ra, P, 'start') - self.sigma_s ** 2 * np.outer(
                        Ta @ self.scale_vector(ja, ia), Ta @ self.scale_vector(ja, ia))
                else:
                    Tb = self.gate_frame(rb)
                    blk = TG[a] @ P @ TG[b].T
                    lo, hi = max(ja, jb), min(ia, ib)
                    if hi > lo:
                        Wo = self._W[hi] - self._W[lo]
                        O = np.zeros((3, 3))
                        O[:2, :2] = _rot(self._psi[ja]).T @ Wo @ _rot(self._psi[jb])
                        blk = blk + Ta @ O @ Tb.T
                S[3 * a:3 * a + 3, 3 * b:3 * b + 3] = blk
                S[3 * b:3 * b + 3, 3 * a:3 * a + 3] = blk.T
        S = S + self.scale_block(loops)
        return 0.5 * (S + S.T)
