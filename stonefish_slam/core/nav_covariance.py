"""Horizontal position covariance of dead reckoning, propagated step by step.

Dead reckoning integrates p += R(psi) v dt from DVL velocity v (body frame) and IMU heading psi.
Its error state here is x = [p_x, p_y, e_x, e_y] in the navigation frame: the position error and
the error of the velocity being integrated. Standard linear covariance propagation, two cases:

  DVL sample valid      the velocity is measured afresh, its error independent of the past:
                        P_pp += R S_v R^T dt^2,  e-block := R S_v R^T,  cross terms := 0
                        (S_v = the sensor's velocity covariance, body frame)
  DVL sample invalid    the node keeps integrating the last valid velocity; the true velocity
                        drifts away from it as a random walk with acceleration density q_a
                        (continuous white-noise acceleration, "nearly constant velocity" model:
                        Bar-Shalom, Li & Kirubarajan, Estimation with Applications to Tracking
                        and Navigation, Wiley 2001, ch. 6):
                        x+ = F x + w,  F = [[I, dt I], [0, I]],
                        Q = q_a [[dt^3/3 I, dt^2/2 I], [dt^2/2 I, dt I]]

and in both the white heading error sigma_psi of an absolute-heading sensor turns each step's
displacement d sideways: P_pp += sigma_psi^2 (J d)(J d)^T, J = 90 deg rotation.

With a valid DVL this reproduces the random-walk density of the fusion profile (DVL 0.2 % +
1.5 mm/s at 0.39 m/s, 5 Hz: 1.0e-3 m/sqrt(s) on both axes); without one the position variance
grows like q_a tau^3 / 3 -- which is what lets the graph stop trusting navigation over a DVL
dropout. The covariance of the increment between two keyframes is P(t_j) - P(t_i): exact when
the errors after t_i are independent of those before, conservative (larger) when a held-velocity
error spans t_i.
"""
import numpy as np


def rot2(yaw: float) -> np.ndarray:
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s], [s, c]])


def step_displacement(yaw_start: float, yaw_end: float, displacement_body):
    """World displacement of one dead-reckoning step, rotated with the heading halfway through it.

    The body-frame displacement (mean DVL velocity x dt) is rotated with the mean of the headings at
    the step's two ends (wrap-aware): the midpoint rule, second order like the trapezoid on the
    velocity. On a circle (constant yaw rate w, constant speed) its direction is exact and its length
    exceeds the chord by (w dt)^2 / 24 of a step; rotating with the step-start heading instead turns
    the direction w dt / 2 late (first order) -- 0.1 s at the 5 Hz DVL.

    Args:
        yaw_start, yaw_end (float): heading at the step's start and end (rad)
        displacement_body: body-frame displacement; x and y are used

    Returns:
        (np.ndarray (2,), float): the world x, y displacement and the heading it was rotated with
    """
    yaw_mid = yaw_start + 0.5 * np.arctan2(np.sin(yaw_end - yaw_start), np.cos(yaw_end - yaw_start))
    return rot2(yaw_mid) @ np.asarray(displacement_body, float)[:2], float(yaw_mid)


class DeadReckoningCovariance:
    """Propagates the 4x4 covariance of [p_x, p_y, e_x, e_y]; starts at zero (the origin is exact)."""

    def __init__(self, hold_acceleration_density: float, heading_sigma: float):
        if hold_acceleration_density < 0.0 or heading_sigma < 0.0:
            raise ValueError('densities and sigmas must be >= 0')
        self.q_a = float(hold_acceleration_density)
        self.sigma_psi = float(heading_sigma)
        self.P = np.zeros((4, 4))

    def step(self, dt: float, yaw: float, displacement, velocity_cov_body, valid: bool) -> None:
        """One dead-reckoning step.

        Args:
            dt: step length, s.
            yaw: heading the step was integrated with, rad.
            displacement: (2,) the step's displacement in the navigation frame, m.
            velocity_cov_body: (2, 2) covariance of the body x, y velocity of this DVL sample
                (used when `valid`).
            valid: the DVL sample was used; False = the last valid velocity was kept.
        """
        R = rot2(yaw)
        d = np.asarray(displacement, dtype=float)
        g = np.array([-d[1], d[0]])
        heading = self.sigma_psi ** 2 * np.outer(g, g)
        if valid:
            Sw = R @ np.asarray(velocity_cov_body, dtype=float) @ R.T
            P = np.zeros((4, 4))
            P[:2, :2] = self.P[:2, :2] + Sw * dt * dt + heading
            P[2:, 2:] = Sw
            self.P = P
            return
        I = np.eye(2)
        F = np.block([[I, dt * I], [np.zeros((2, 2)), I]])
        Q = self.q_a * np.block([[dt ** 3 / 3.0 * I, dt ** 2 / 2.0 * I], [dt ** 2 / 2.0 * I, dt * I]])
        self.P = F @ self.P @ F.T + Q
        self.P[:2, :2] += heading

    def position_covariance(self) -> np.ndarray:
        return self.P[:2, :2].copy()


def velocity_cov_body(msg_cov, mount_rotation, velocity_body, spec_scale: float, spec_offset: float):
    """Body x, y velocity covariance of one DVL sample, and whether the sample is valid.

    The DVL message convention (stonefish_msgs/DVL, from UUV Simulator): a known covariance is
    filled, an unknown one is all zeros, an invalid measurement has -1. Known: rotated from the
    sensor frame into the body frame. Unknown: the datasheet model sigma_i = scale |v_i| + offset.
    """
    c = np.asarray(msg_cov, dtype=float).reshape(3, 3)
    if c[0, 0] == -1.0 or not np.all(np.isfinite(velocity_body)):
        return None, False
    if np.any(c != 0.0):
        Rm = np.asarray(mount_rotation, dtype=float)
        return (Rm @ c @ Rm.T)[:2, :2], True
    sig = spec_scale * np.abs(np.asarray(velocity_body, dtype=float)[:2]) + spec_offset
    return np.diag(sig ** 2), True


def agreement_d2(a, cov_a, b, cov_b) -> float:
    """Squared Mahalanobis distance of two independent estimates of the same quantity,
    (a - b)^T (cov_a + cov_b)^-1 (a - b); against a chi-square quantile (dof = len(a)) it tests
    whether they agree. inf when the summed covariance is not positive definite or not finite."""
    e = np.asarray(a, dtype=float) - np.asarray(b, dtype=float)
    S = np.asarray(cov_a, dtype=float) + np.asarray(cov_b, dtype=float)
    S = 0.5 * (S + S.T)
    if not (np.all(np.isfinite(S)) and np.all(np.isfinite(e))):
        return float('inf')
    try:
        L = np.linalg.cholesky(S)
    except np.linalg.LinAlgError:
        return float('inf')
    z = np.linalg.solve(L, e)
    return float(z @ z)


def increment_position_covariance(P_i, P_j, yaw_i: float):
    """Covariance of the navigation increment's position between two keyframes, in keyframe i's
    body frame: R_i^T (P_j - P_i) R_i. None when either is missing or the difference is not
    positive definite (e.g. dead reckoning restarted), so the caller falls back to its model."""
    if P_i is None or P_j is None:
        return None
    D = np.asarray(P_j, dtype=float) - np.asarray(P_i, dtype=float)
    D = 0.5 * (D + D.T)
    if not np.all(np.isfinite(D)) or np.any(np.linalg.eigvalsh(D) <= 0.0):
        return None
    R = rot2(yaw_i)
    return R.T @ D @ R
