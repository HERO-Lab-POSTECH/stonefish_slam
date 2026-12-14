"""Spec-sized dead-reckoning errors put back into a recorded navigation trajectory, offline.

Stonefish sensor noise is white: no DVL scale factor, no heading bias. Dead
reckoning in simulation therefore drifts less than on the vehicle, and a gain of
SLAM over dead reckoning measured there can change once the vehicle's systematic
errors are present. This module adds them to a recorded dead-reckoning
trajectory as an evaluation condition; it never enters the estimator.

    p_b[k+1] = p_b[k] + (1 + s) R(e_k) (p[k+1] - p[k])        planar position
    psi_b[k] = psi[k] + e_k                                    heading
    e_k      = b0 + a1 cos(psi_k - phi) + d (t_k - t_0)        heading error

This is exact for dead reckoning's own model (displacement = R(psi) v dt, depth
from the pressure sensor, left as recorded): R(psi + e) = R(e) R(psi), so the
recorded displacement is rotated by the heading error and scaled, with no need
for the body-frame velocity.

Frame: rows as dead_reckoning.py publishes them (NED, z = pressure depth,
positive down; heading zeroed at the first IMU sample). Only x, y and yaw
change, in the recorded plane; z is copied. Because the heading starts at 0,
psi is the heading relative to the start, and the uniformly drawn phase phi
absorbs the start's unknown magnetic heading.

Magnitudes are the vehicle datasheet values listed in the project's
performance-verification plan (tracks/facts-from-docs.md section 2):

    s    DVL velocity scale factor     0.2 %       Pathfinder velocity accuracy 0.2 %
    b0   constant heading bias         0.25 deg    TRAX2 heading accuracy 0.25 deg
    a1   one-cycle compass deviation   0.25 deg    the same TRAX2 bound, heading-dependent
    d    heading drift                 0.5 deg/h   FI200P gyro bias < 0.5 deg/h

The heading-dependent term is the semicircular part B sin(psi) + C cos(psi) =
a1 cos(psi - phi) of the classical compass deviation series A + B sin + C cos +
D sin 2psi + E cos 2psi, the part due to hard iron (Journal of Navigation,
"Compass adjustment by GPS or any other GNSS receiver and a single visual
reference", Cambridge, 2023). Its shape for a calibrated TRAX2 is an
assumption: the datasheet gives an accuracy, not a residual-deviation curve.

Why the two forms matter: a constant heading bias and a scale factor only
rotate and stretch the net displacement, so on a back-and-forth route their
errors cancel leg against leg (error ~ (b0 + s) x start-to-end distance). The
heading-dependent term has opposite signs on opposite legs, which rotate the
opposite displacements to the same side, so it grows with path length
(~ a1 x path length). The two modes split the 0.25 deg heading bound between
the forms so that the heading error stays within the datasheet figure (plus
the drift term):

    constant    b0 = +-0.25 deg, a1 = 0
    deviation   b0 = 0,          a1 = 0.25 deg at a phase phi

A constant heading bias is unobservable here, and that is physical: the
dead-reckoning node zeroes its heading at the first IMU sample (a constant
compass bias cancels in that difference), and the first-pose alignment of the
evaluation rotates any constant offset away. So b0 changes no metric, and the
constant mode measures the scale factor and the drift only; the
heading-dependent deviation is the heading error that survives (as e(psi) -
e(psi_0)).

Each realisation draws the signs of s, b0 and d and the phase phi from a seeded
generator, so every lane re-solving offline applies the same errors.

    python3 -m stonefish_slam.eval.nav_bias BAG [--topic /dead_reck/odom] [--mode deviation]
                                            [--n 4] [--seed 0] [--gt /bluerov2/odometry]
                                            --out-dir DIR
writes DIR/<mode>_<k>.txt (rows t x y z yaw, one per recorded sample) and
DIR/<mode>_realisations.json.
"""
import argparse
import itertools
import json
import os
from typing import Dict, List, Sequence

import numpy as np

from stonefish_slam.eval.noise_calibration import se2_between
from stonefish_slam.eval.trajectory import unique_sorted, wrap_angle

DVL_SCALE = 0.002                          # Pathfinder velocity accuracy 0.2 % (facts-from-docs section 2)
HEADING_BOUND = np.radians(0.25)           # TRAX2 heading accuracy 0.25 deg (same source)
HEADING_DRIFT = np.radians(0.5) / 3600.0   # FI200P gyro bias < 0.5 deg/h, rad/s (same source)
MODES = ('constant', 'deviation')


def realisations(mode: str, n: int, seed: int = 0, scale: float = 1.0) -> List[Dict[str, float]]:
    """n bias realisations of a mode: signs of (s, b0, d) without repetition up to 8, phase uniform.

    ``scale`` multiplies every magnitude (s, b0, a1, d): 1 is the datasheet; k > 1 is an evaluation condition
    for a dead reckoning k times worse than the vehicle's sensors. The signs and the phase do not depend on
    it, so one seed gives the same realisation at every scale.
    """
    if mode not in MODES:
        raise ValueError(f'mode must be one of {MODES}, got {mode!r}')
    if not scale > 0:
        raise ValueError(f'scale must be positive, got {scale!r}')
    rng = np.random.default_rng(seed)
    combos = list(itertools.product((1, -1), repeat=3))
    order = rng.permutation(len(combos))
    out = []
    for k in range(n):
        ss, sb, sd = combos[order[k % len(combos)]]
        phi = float(rng.uniform(0.0, 2.0 * np.pi))
        out.append(dict(
            s=scale * ss * DVL_SCALE,
            b0=scale * sb * HEADING_BOUND if mode == 'constant' else 0.0,
            a1=scale * HEADING_BOUND if mode == 'deviation' else 0.0,
            phi=phi if mode == 'deviation' else 0.0,
            d=scale * sd * HEADING_DRIFT))
    return out


def heading_error(t: np.ndarray, psi: np.ndarray, bias: Dict[str, float]) -> np.ndarray:
    """e = b0 + a1 cos(psi - phi) + d (t - t[0]), radians."""
    t = np.asarray(t, dtype=float)
    return bias['b0'] + bias['a1'] * np.cos(np.asarray(psi) - bias['phi']) + bias['d'] * (t - t[0])


def apply_nav_bias(traj: np.ndarray, bias: Dict[str, float]) -> np.ndarray:
    """The trajectory dead reckoning would have produced with these sensor errors.

    Args:
        traj: rows (t, x, y, z, yaw), dead reckoning as recorded.
        bias: one realisation (keys s, b0, a1, phi, d).
    Returns:
        rows (t, x, y, z, yaw) sorted by time; starts at the recorded first pose's position.
    """
    tr = unique_sorted(traj)
    t, psi = tr[:, 0], tr[:, 4]
    e = heading_error(t, psi, bias)
    dp = np.diff(tr[:, 1:3], axis=0)
    c, s = np.cos(e[:-1]), np.sin(e[:-1])
    k = 1.0 + bias['s']
    step = k * np.stack([c * dp[:, 0] - s * dp[:, 1], s * dp[:, 0] + c * dp[:, 1]], axis=1)
    out = tr.copy()
    out[1:, 1:3] = tr[0, 1:3] + np.cumsum(step, axis=0)
    out[:, 4] = wrap_angle(psi + e)
    return out


def apply_dvl_outage(traj: np.ndarray, t_start: float, length: float):
    """The trajectory dead reckoning produces when the DVL is invalid over (t_start, t_start + length]
    (lost bottom lock): the node keeps the last valid body velocity (core/dead_reckoning.py) while
    the IMU heading keeps updating; afterwards the recorded steps resume from the displaced
    position. The same condition as the camera lane's offline test (resolve_with_camera.dvl_outage).

    Returns:
        rows (t, x, y, z, yaw), and the per-step flag "DVL valid" (length len(rows) - 1).
    """
    tr = unique_sorted(traj)
    t, psi = tr[:, 0], tr[:, 4]
    d = np.diff(tr[:, 1:3], axis=0)
    dt = np.diff(t)
    c, s = np.cos(psi[:-1]), np.sin(psi[:-1])
    body = np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]], 1)
    inside = (t[1:] > t_start) & (t[1:] <= t_start + length)
    if np.any(inside):
        j = max(int(np.argmax(inside)) - 1, 0)          # last step before the outage
        body[inside] = body[j] / dt[j] * dt[inside, None]
    step = np.stack([c * body[:, 0] - s * body[:, 1], s * body[:, 0] + c * body[:, 1]], 1)
    out = tr.copy()
    out[1:, 1:3] = tr[0, 1:3] + np.cumsum(step, axis=0)
    return out, ~inside


def _pose_at(traj: np.ndarray, t: float) -> np.ndarray:
    return np.array([np.interp(t, traj[:, 0], traj[:, 1]), np.interp(t, traj[:, 0], traj[:, 2]),
                     np.interp(t, traj[:, 0], np.unwrap(traj[:, 4]))])


def _compose(a: Sequence[float], b: Sequence[float]) -> np.ndarray:
    c, s = np.cos(a[2]), np.sin(a[2])
    return np.array([a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap_angle(a[2] + b[2])])


def _inverse(a: Sequence[float]) -> np.ndarray:
    c, s = np.cos(a[2]), np.sin(a[2])
    return np.array([-c * a[0] - s * a[1], s * a[0] - c * a[1], wrap_angle(-a[2])])


def biased_increment(z: Sequence[float], traj: np.ndarray, traj_b: np.ndarray, t0: float, t1: float) -> np.ndarray:
    """A logged navigation increment z (pose at t0 to pose at t1) with the injected error added.

    z_b = z (+) (u01^-1 (+) b01), u01 and b01 the increments of the unbiased and biased
    trajectories over [t0, t1]: the logged value is kept, only the bias's effect is added,
    so a zero bias returns z exactly.
    """
    u01 = se2_between(_pose_at(traj, t0), _pose_at(traj, t1))
    b01 = se2_between(_pose_at(traj_b, t0), _pose_at(traj_b, t1))
    return _compose(z, _compose(_inverse(u01), b01))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('bag')
    ap.add_argument('--topic', default='/dead_reck/odom')
    ap.add_argument('--mode', choices=MODES, default='deviation')
    ap.add_argument('--n', type=int, default=4)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--gt', default='', help='ground-truth topic: also print N1 of each realisation (evaluation only)')
    ap.add_argument('--out-dir', required=True)
    a = ap.parse_args(argv)

    from stonefish_slam.eval.bag_io import read_trajectories
    from stonefish_slam.eval.trajectory import evaluate
    topics = [a.topic] + ([a.gt] if a.gt else [])
    tr = read_trajectories(a.bag, topics)
    nav = unique_sorted(tr[a.topic])
    os.makedirs(a.out_dir, exist_ok=True)
    reals = realisations(a.mode, a.n, a.seed)
    for k, b in enumerate(reals):
        nb = apply_nav_bias(nav, b)
        path = os.path.join(a.out_dir, f'{a.mode}_{k}.txt')
        np.savetxt(path, nb, fmt='%.9f', header='t x y z yaw  ' + json.dumps(b))
        msg = f'{path}: s {b["s"]:+.4f} b0 {np.degrees(b["b0"]):+.3f} deg a1 {np.degrees(b["a1"]):.3f} deg ' \
              f'phi {np.degrees(b["phi"]):.1f} deg d {np.degrees(b["d"]) * 3600:+.2f} deg/h'
        if a.gt:
            b['N1_pct'] = evaluate(nb, tr[a.gt])['first']['N1_final_over_gtlen_pct']
            msg += f'  N1 {b["N1_pct"]:.3f} %'
        print(msg)
    with open(os.path.join(a.out_dir, f'{a.mode}_realisations.json'), 'w') as f:
        json.dump(dict(bag=a.bag, topic=a.topic, mode=a.mode, seed=a.seed, realisations=reals), f, indent=1)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
