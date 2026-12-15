"""Gyro compass swing: the compass deviation (B, C) learned before any loop from the vehicle's own gyro
(krit tracks/cov-consistency-v2.md §22, 12-15).

The navigation heading is a magnetic heading (AHRS/compass) whose first-harmonic deviation
B sin psi + C cos psi is invisible to a gyro. Between keyframes, the AHRS heading increment minus the
gyro's integrated yaw increment is therefore the deviation's change plus the gyro's own errors:

    y_k = h_k - G_k = l_k + B sin h_k + C cos h_k + n_k            n_k ~ N(0, sigma_h^2)   (heading, white)
    l_k = l_{k-1} + beta_{k-1} dt_k + w_k                          w_k ~ N(0, V_k)         (gyro integration)
    beta_k = beta_{k-1} + z_k                                      z_k ~ N(0, q_b dt_k)    (gyro bias walk)

h_k is the heading of the IMU sample nearest keyframe k, G_k the gyro yaw integrated from the first
keyframe to that same sample (one message gives both: no interpolation). l is a free level (the
constant offsets, the integrated gyro error and the integrated net drift). beta = d - b_g is the net
drift: the heading drift d (the graph keeps it with its own prior; this module does not report it) minus
the gyro bias b_g, a random walk with the gyro datasheet's bias bound as its prior and as its spread
over one hour. The gyro scale factor is not a state (no datasheet value to set its prior) — §22.

V_k, the variance of the integrated yaw between the two samples, grows with the gap and the change of the
rate across it (Brownian-bridge rate between samples, intensity estimated locally from the rate
increments): v_i = q_i dt_i^3 / 12, q_i = mean over the interval and its neighbours of (dr)^2 / dt, plus
the gyro's white rate noise sigma_w^2 dt_i^2 / 2. No hand threshold on gaps.

The linear-Gaussian filter gives the (B, C) marginal after each keyframe. What the graph gets is its
information increment Lambda_k - Lambda_{k-1}, eta_k - eta_{k-1} (Lambda_0, eta_0 = the datasheet prior
already on Theta), so the factors added up to keyframe k carry exactly the filter's marginal (the
marginal information of a constant parameter never decreases). Nothing else is read — no ground truth.

Two ways in: the offline replay reads a per-keyframe table (scripts/gyro_keyframes_offline.py), the live node
buffers the IMU stream (GyroKeyframeFeed). Both run the same keyframe_table, GyroSwing and
theta_increment_factor.
"""

from __future__ import annotations

import bisect
import threading

import numpy as np

# Every constant below carries its grade: spec = a maker's document, data = measured here, assumption = ours.
# FI200P gyro bias bound, rad/s (0.5 deg/h). spec, grade C: FI200P "gyro bias < 0.5 deg/h" in the project's
# performance-verification document (2026-07-31); "<" is read as a 1-sigma bound (assumption). The same number
# as config/slam.yaml heading_bias.drift_sigma. It is the prior sigma of the gyro bias walk and its spread over
# WALK_TIME_S.
FI200P_BIAS_SIGMA = 2.42e-6
# Seconds over which the bias walk adds FI200P_BIAS_SIGMA (q_b = sigma_b^2 / WALK_TIME_S). assumption: no
# source gives the walk's intensity; one hour is the unit the datasheet bound is quoted in.
WALK_TIME_S = 3600.0
# White gyro rate noise, rad/s. data: the simulator's vehicle profile (bluerov2.scn imu_filter
# angular_velocity, 1.745e-5). On hardware this is the FI200P's angle random walk, which no opened source
# gives (open condition, CHANGELOG).
IMU_RATE_SIGMA = 1.745e-5
# How long a keyframe waits for the IMU samples around its stamp, s. assumption: 20 intervals of the 20 Hz
# IMU. ponytail: a keyframe whose IMU has not arrived by then gets no increment (the next one's gap carries
# it); upgrade path: tie the wait to the IMU's own stream clock as the altimeter's _altitude_settled does.
IMU_WAIT_S = 1.0


def _rpy(q: np.ndarray):
    x, y, z, w = np.asarray(q, float).T
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1.0, 1.0))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def keyframe_table(t, q, w, t_kf, t_ref, rate_sigma):
    """Per keyframe: (index of the nearest IMU sample, heading h, gyro yaw G from the first keyframe,
    integration variance V since the previous keyframe). IMU rows (t, orientation x y z w, angular_velocity
    x y z in the IMU frame), t sorted. h is the unwrapped yaw minus the yaw at t_ref (the navigation's
    first sample, as dead reckoning zeroes it). Keyframes outside the IMU span get NaN."""
    t, q, w, t_kf = (np.asarray(v, float) for v in (t, q, w, t_kf))
    roll, pitch, yaw = _rpy(q)
    yaw = np.unwrap(yaw)
    h_all = yaw - np.interp(t_ref, t, yaw)
    r = (w[:, 1] * np.sin(roll) + w[:, 2] * np.cos(roll)) / np.cos(pitch)       # ZYX yaw rate
    dt = np.diff(t)
    G_all = np.concatenate([[0.0], np.cumsum(0.5 * (r[1:] + r[:-1]) * dt)])
    qi = np.diff(r) ** 2 / dt
    qi = np.convolve(np.pad(qi, 1, mode='edge'), np.ones(3) / 3.0, mode='valid')  # interval and its neighbours
    v = qi * dt ** 3 / 12.0 + rate_sigma ** 2 * dt ** 2 / 2.0
    V_all = np.concatenate([[0.0], np.cumsum(v)])
    inside = (t_kf >= t[0]) & (t_kf <= t[-1])
    i = np.searchsorted(t, t_kf).clip(1, len(t) - 1)
    i -= (t_kf - t[i - 1]) < (t[i] - t_kf)
    h = np.where(inside, h_all[i], np.nan)
    first = int(np.argmax(inside))
    G = np.where(inside, G_all[i] - G_all[i[first]], np.nan)
    Vc = np.where(inside, V_all[i], np.nan)
    V = np.full(len(t_kf), np.nan)
    V[inside] = np.diff(np.concatenate([[Vc[first]], Vc[inside]]))
    return i, h, G, V


class GyroSwing:
    """The (B, C) filter. Sigmas in rad and rad/s.

    Args:
        deviation_sigma: datasheet prior of B and C (the graph's Theta prior, the same number).
        drift_sigma: datasheet prior of the heading drift d (the graph's).
        gyro_bias_sigma: gyro bias bound (prior sigma, and the walk's spread over walk_time).
        heading_sigma: white heading sigma (odom_heading_sigma).
        walk_time: seconds over which the bias walk adds gyro_bias_sigma (WALK_TIME_S, one hour).
    """

    def __init__(self, deviation_sigma: float, drift_sigma: float, gyro_bias_sigma: float, heading_sigma: float,
                 walk_time: float = WALK_TIME_S):
        if not (deviation_sigma > 0 and heading_sigma > 0 and drift_sigma >= 0 and gyro_bias_sigma >= 0 and walk_time > 0):
            raise ValueError('gyro_swing sigmas must be > 0 (deviation, heading) and >= 0 (drift, gyro bias)')
        self.s_dev, self.s_h = float(deviation_sigma), float(heading_sigma)
        self.s_beta2 = float(drift_sigma) ** 2 + float(gyro_bias_sigma) ** 2
        self.q_b = float(gyro_bias_sigma) ** 2 / float(walk_time)
        self.Lambda0 = np.eye(2) / self.s_dev ** 2
        self.x = self.P = None
        self.t = None
        self._Lam, self._eta = self.Lambda0.copy(), np.zeros(2)
        self.n = 0

    def marginal(self):
        """(B, C) mean and covariance (the prior before the first keyframe)."""
        if self.P is None:
            return np.zeros(2), np.linalg.inv(self.Lambda0)
        return self.x[1:3].copy(), self.P[1:3, 1:3].copy()

    def update(self, t: float, h: float, G: float, V: float):
        """Keyframe at time t: heading h, gyro yaw G (same origin for every keyframe), integration variance V
        since the previous keyframe. Returns the information increment (dLambda 2x2, deta 2) on (B, C)."""
        y = float(h) - float(G)
        Hbc = np.array([np.sin(h), np.cos(h)])
        if self.P is None:      # diffuse level: conditioned exactly on the first measurement
            Pbc = np.eye(2) * self.s_dev ** 2
            self.x = np.array([y, 0.0, 0.0, 0.0])
            P = np.zeros((4, 4))
            P[1:3, 1:3] = Pbc
            P[0, 0] = self.s_h ** 2 + Hbc @ Pbc @ Hbc
            P[0, 1:3] = P[1:3, 0] = -Pbc @ Hbc
            P[3, 3] = self.s_beta2
            self.P = P
        else:
            dt = float(t) - self.t
            F = np.eye(4)
            F[0, 3] = dt
            Q = np.zeros((4, 4))
            Q[0, 0] = float(V) + self.q_b * dt ** 3 / 3.0
            Q[0, 3] = Q[3, 0] = self.q_b * dt ** 2 / 2.0
            Q[3, 3] = self.q_b * dt
            x, P = F @ self.x, F @ self.P @ F.T + Q
            H = np.array([1.0, Hbc[0], Hbc[1], 0.0])
            S = H @ P @ H + self.s_h ** 2
            K = P @ H / S
            x = x + K * (y - H @ x)
            I_KH = np.eye(4) - np.outer(K, H)
            self.x, self.P = x, I_KH @ P @ I_KH.T + np.outer(K, K) * self.s_h ** 2   # Joseph form
        self.t = float(t)
        self.n += 1
        mu, Pbc = self.marginal()
        Lam = np.linalg.inv(Pbc)
        Lam = 0.5 * (Lam + Lam.T)
        eta = Lam @ mu
        dL, de = Lam - self._Lam, eta - self._eta
        self._Lam, self._eta = Lam, eta
        return dL, de


def theta_increment_factor(key, dL: np.ndarray, de: np.ndarray):
    """The information increment (dL 2x2, de 2) on (B, C) as a graph factor on Theta = [B, C, d].
    The d row is zero (d keeps the graph's own prior). Theta is a vector space, so the linear factor is exact.

    The HessianFactor's constant term is g' G^+ g, so the factor's error is >= 0 and 0 at its minimum. With
    the constant 0 the error was negative off the minimum and GaussNewton, starting at error 0, stopped at
    once (tracks/cov-consistency-v2.md §23.1)."""
    import gtsam
    Gm, g = np.zeros((3, 3)), np.zeros(3)
    Gm[:2, :2], g[:2] = dL, de
    lin = gtsam.Values()
    lin.insert(key, np.zeros(3))
    return gtsam.LinearContainerFactor(gtsam.HessianFactor(key, Gm, g, float(g @ np.linalg.pinv(Gm) @ g)), lin)


def log_line(key: int, gs: GyroSwing) -> str:
    """One log line of the filter's (B, C) marginal after keyframe `key`."""
    mu, P = gs.marginal()
    return '[GYRO] key=%d B=%.6e C=%.6e sB=%.6e sC=%.6e rBC=%.4f' % (
        key, mu[0], mu[1], np.sqrt(P[0, 0]), np.sqrt(P[1, 1]), P[0, 1] / np.sqrt(P[0, 0] * P[1, 1]))


class GyroKeyframeFeed:
    """The live node's side: buffers the IMU stream, and at each keyframe turns it into the filter's
    increment on Theta. The offline replay reads the same numbers from a table (gyro_keyframes_offline.py).

    Built only when the node's `heading_bias.gyro` is on; with it off nothing here exists. `add_imu` is
    called from the IMU callback's thread while `add_keyframe` waits in the keyframe thread.

    ponytail: the IMU buffer keeps every sample (72 000 rows an hour at 20 Hz) and each keyframe rebuilds the
    table over it, O(samples). Fine for runs of hours; upgrade path: carry the running sums and the last
    unwrapped yaw instead of rebuilding.
    """

    def __init__(self, theta_key, deviation_sigma: float, drift_sigma: float, heading_sigma: float,
                 gyro_bias_sigma: float = FI200P_BIAS_SIGMA, rate_sigma: float = IMU_RATE_SIGMA,
                 wait_s: float = IMU_WAIT_S):
        self.key = theta_key
        self.filter = GyroSwing(deviation_sigma, drift_sigma, gyro_bias_sigma, heading_sigma)
        self.rate_sigma, self.wait_s = float(rate_sigma), float(wait_s)
        self._cond = threading.Condition()
        self._t, self._q, self._w = [], [], []
        self._kf = []                        # stamps of the keyframes already fed

    def add_imu(self, msg) -> None:
        """One sensor_msgs/Imu: stamp, orientation (x y z w) and angular velocity. A sample not newer than the
        last is dropped (the table needs sorted stamps)."""
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        o, w = msg.orientation, msg.angular_velocity
        with self._cond:
            if self._t and t <= self._t[-1]:
                return
            self._t.append(t)
            self._q.append((o.x, o.y, o.z, o.w))
            self._w.append((w.x, w.y, w.z))
            self._cond.notify_all()

    def add_keyframe(self, graph, key: int, t_kf: float, t_ref: float):
        """Keyframe `key` stamped t_kf: feed the filter and add its Theta increment to `graph` (the
        keyframe's loop try comes after, as in the offline replay). t_ref: stamp where dead reckoning zeroes
        its heading (the navigation's first sample). Returns the log line, or None when this keyframe gets no
        increment (its IMU samples did not arrive within wait_s, or it lies outside the IMU's span)."""
        with self._cond:
            # two samples at or after the stamp settle the nearest sample, its heading and the integration
            # variance up to it (the variance's rate intensity looks one interval ahead)
            self._cond.wait_for(lambda: len(self._t) - bisect.bisect_left(self._t, t_kf) >= 2, self.wait_s)
            if len(self._t) - bisect.bisect_left(self._t, t_kf) < 2:
                return None
            t, q, w = np.array(self._t), np.array(self._q), np.array(self._w)
        stamps = np.array(self._kf + [t_kf])
        _, h, G, V = keyframe_table(t, q, w, stamps, t_ref, self.rate_sigma)
        if not np.isfinite(h[-1]):
            return None
        self._kf.append(float(t_kf))
        dL, de = self.filter.update(t_kf, h[-1], G[-1], V[-1])
        graph.add(theta_increment_factor(self.key, dL, de))
        return log_line(key, self.filter)
