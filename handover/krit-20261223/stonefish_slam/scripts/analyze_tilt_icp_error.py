#!/usr/bin/env python3
"""Quantify the 2D-ICP error caused by sonar tilt (slant-range projection).

Why this exists
---------------
Without slant correction (``sonar.projection: legacy``) the SLAM pipeline converts
each feature straight to a 2D cartesian point: x = r*cos(bearing),
y = r*sin(bearing). The range r is the SLANT range (3D distance), not the
horizontal distance. A seafloor point at horizontal distance d seen from altitude
H therefore lands at radius r = sqrt(d^2 + H^2) > d, i.e. the 2D point cloud is
radially stretched by 1/cos(phi) where phi is the elevation (depression) angle of
the target — and phi is centred on the sonar tilt angle.

Between two frames the stretch is not constant (phi changes as the vehicle moves),
so the sequential-scan-matching ICP fits a rigid SE(2) transform to a NON-rigidly
distorted pair of clouds. This script measures that error with the SAME ICP
backend the SLAM node uses (stonefish_slam.cpp.pcl.ICP + config/icp.yaml).

Status on main (2026-12-07). Written in 김민종's colcon_ws2 (08-26~27, received
2026-12-07) when the ICP path had no tilt compensation. main has one now and it is
the default: ``sonar.projection: altitude`` (config/slam.yaml; core/
feature_extraction.py ``_project_range`` + ``_beam_azimuth``, commits 6155510 and
9ba6958) takes the horizontal range sqrt(r^2 - h^2) from the altimeter AND puts the
bearing back into the tilted sensor frame. That is numerically the same as
``--correct floor`` here (test/test_floor_projection_equivalence.py). The
``--correct`` modes map to main as:

    none      sonar.projection: legacy
    altitude  range only, sqrt(r^2 - H^2) — main's ``altitude`` before 6155510
    floor     sonar.projection: altitude (current default)
    tilt      r*cos(tilt) — NOT main's ``inv_cos_tilt``, which is r / cos(tilt)

so the script now tells what each projection leaves of the error. Note that the
result depends on config/icp.yaml, and main's is not the one this analysis first
ran with (that one equals config/icp_real_bag.yaml).

Model
-----
- Flat seafloor (optional Gaussian relief) at altitude H below the sonar.
- Sonar tilted down by theta, vertical aperture +/-10 deg (config: vertical_fov 20),
  horizontal FOV 130 deg, range window [0.5, 40] m (config/slam.yaml, sonar section).
- Scene points are visible iff their depression angle is within the vertical
  aperture and slant range within the window.
- Measurement = (slant range, bearing in the TILTED sonar frame), quantized to the
  real sensor resolution (500 bins, 512 beams), then projected to 2D by the
  ``--correct`` mode (see the mapping to main's ``sonar.projection`` above).
- Frame B = frame A moved by a known SE(2) motion at constant altitude.
- ICP is seeded with the TRUE motion (best case — isolates projection distortion
  from initialization issues).

Usage
-----
    source /opt/ros/humble/setup.bash && source install/setup.bash
    python3 src/stonefish_slam/scripts/analyze_tilt_icp_error.py \
        [--altitudes 3 5 10] [--tilts 0 5 10 15 20 25 30 35 40] \
        [--trials 20] [--relief 0.0] [--out-dir /tmp]
"""
import argparse
import os
import sys

import numpy as np

# ---------------------------------------------------------------- sensor model

H_FOV_DEG = 130.0
V_APERTURE_DEG = 10.0        # half of vertical_fov 20 deg
RANGE_MIN, RANGE_MAX = 0.5, 40.0
NUM_BINS, NUM_BEAMS = 500, 512
RANGE_RES = (RANGE_MAX - RANGE_MIN) / (NUM_BINS - 1)
BEARING_RES = np.radians(H_FOV_DEG) / (NUM_BEAMS - 1)


def observe(points_w, points_z, sensor_xy, sensor_yaw, altitude, tilt_rad,
            correct='none'):
    """Project world seafloor points into the 2D feature cloud one frame sees.

    Args:
        points_w: (N,2) horizontal world coordinates of seafloor points
        points_z: (N,) per-point floor height offset (relief; 0 = flat floor)
        sensor_xy: (2,) sensor horizontal position
        sensor_yaw: sensor heading (rad)
        altitude: sensor height above the mean seafloor plane (m)
        tilt_rad: downward tilt of the sonar (rad)
        correct: slant-range correction applied AFTER quantization (what
            feature_extraction does, per sonar.projection):
            'none'     — no correction, x = r*cos(b) with slant r (main: legacy)
            'tilt'     — d = r*cos(tilt): assume every echo sits on the tilt axis
            'altitude' — d = sqrt(r^2 - H^2): assume every echo is a floor point
                         at known altitude H (altimeter available); range only
            'floor'    — floor-plane back-projection, range and bearing
                         (main: sonar.projection altitude, the default)

    Returns:
        (M,2) float32 array of [x=d*cos(b), y=d*sin(b)] points, the
        representation core/feature_extraction.py hands to ICP.
    """
    # vehicle-frame horizontal coordinates
    d = points_w - sensor_xy
    c, s = np.cos(-sensor_yaw), np.sin(-sensor_yaw)
    xv = c * d[:, 0] - s * d[:, 1]
    yv = s * d[:, 0] + c * d[:, 1]
    zv = altitude - points_z                       # z down to the (rough) floor

    # sonar frame = pitch down by tilt: x_s = x*cos(t) + z*sin(t) 방향으로 회전
    ct, st = np.cos(tilt_rad), np.sin(tilt_rad)
    xs = ct * xv + st * zv
    ys = yv
    zs = -st * xv + ct * zv

    r = np.sqrt(xs**2 + ys**2 + zs**2)             # slant range (what FLS measures)
    bearing = np.arctan2(ys, xs)                   # azimuth in sonar frame
    elev = np.arctan2(zs, np.hypot(xs, ys))        # elevation off the sonar axis

    vis = ((np.abs(elev) <= np.radians(V_APERTURE_DEG))
           & (r >= RANGE_MIN) & (r <= RANGE_MAX)
           & (np.abs(bearing) <= np.radians(H_FOV_DEG / 2))
           & (xs > 0))
    r, bearing = r[vis], bearing[vis]

    # quantize to sensor resolution (range bin / beam index), like the polar image
    r = RANGE_MIN + np.round((r - RANGE_MIN) / RANGE_RES) * RANGE_RES
    bearing = np.round(bearing / BEARING_RES) * BEARING_RES

    # optional slant-range correction (what the pipeline could apply)
    if correct == 'floor':
        # Floor-plane back-projection: recover the elevation e of each echo from the
        # constraint sin(t)*r*cos(e)*cos(b) + cos(t)*r*sin(e) = H (echo lies on the
        # seafloor plane at known altitude H), then take the horizontal components.
        # Solves A*cos(e) + B*sin(e) = C  ->  e = atan2(B,A) +/- arccos(C/R).
        ct2, st2 = np.cos(tilt_rad), np.sin(tilt_rad)
        A, B = st2 * r * np.cos(bearing), ct2 * r
        R = np.hypot(A, B)
        val = np.clip(altitude / np.maximum(R, 1e-9), -1.0, 1.0)
        delta, ca = np.arctan2(B, A), np.arccos(val)
        cand = np.stack([delta - ca, delta + ca])
        e = cand[np.argmin(np.abs(cand), axis=0), np.arange(len(r))]
        xs2 = r * np.cos(e) * np.cos(bearing)
        zs2 = r * np.sin(e)
        return np.stack([ct2 * xs2 - st2 * zs2,
                         r * np.cos(e) * np.sin(bearing)], axis=1).astype(np.float32)
    if correct == 'tilt':
        d_h = r * np.cos(tilt_rad)
    elif correct == 'altitude':
        d_h = np.sqrt(np.maximum(r**2 - altitude**2, 0.01))
    else:
        d_h = r

    return np.stack([d_h * np.cos(bearing), d_h * np.sin(bearing)], axis=1).astype(np.float32)


def se2_error(est_xyt, true_xyt):
    """Return (translation error [m], rotation error [deg])."""
    dx, dy = est_xyt[0] - true_xyt[0], est_xyt[1] - true_xyt[1]
    dth = np.degrees(np.arctan2(np.sin(est_xyt[2] - true_xyt[2]),
                                np.cos(est_xyt[2] - true_xyt[2])))
    return float(np.hypot(dx, dy)), float(dth)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--altitudes', type=float, nargs='+', default=[3.0, 5.0, 10.0])
    ap.add_argument('--tilts', type=float, nargs='+',
                    default=[0, 5, 10, 15, 20, 25, 30, 35, 40])
    ap.add_argument('--trials', type=int, default=20)
    ap.add_argument('--relief', type=float, default=0.0,
                    help='Gaussian seafloor relief sigma (m); 0 = flat floor')
    ap.add_argument('--motion', type=float, nargs=3, default=[1.0, 0.0, 0.0],
                    metavar=('DX', 'DY', 'DYAW_DEG'),
                    help='true SE(2) motion between frames (default: 1 m forward '
                         '= keyframe_translation)')
    ap.add_argument('--points', type=int, default=400,
                    help='candidate seafloor points per trial')
    ap.add_argument('--correct', choices=['none', 'tilt', 'altitude', 'floor'],
                    default='none',
                    help="slant-range correction to simulate: 'tilt' = r*cos(tilt), "
                         "'altitude' = sqrt(r^2 - H^2), 'floor' = full floor-plane "
                         "back-projection (range+bearing, needs altimeter)")
    ap.add_argument('--out-dir', default='/tmp')
    args = ap.parse_args()

    from stonefish_slam.cpp import pcl  # same backend the SLAM node uses
    icp = pcl.ICP()
    icp_yaml = os.path.join(os.path.dirname(__file__), '..', 'config', 'icp.yaml')
    icp.loadFromYaml(os.path.abspath(icp_yaml))

    dx, dy, dyaw = args.motion[0], args.motion[1], np.radians(args.motion[2])
    true_xyt = (dx, dy, dyaw)
    true_norm = float(np.hypot(dx, dy))
    rng = np.random.default_rng(42)

    print(f"# motion: dx={dx} m, dy={dy} m, dyaw={args.motion[2]} deg | "
          f"trials={args.trials}, relief sigma={args.relief} m")
    print(f"{'tilt[deg]':>9} {'alt[m]':>6} {'n_pts':>6} {'phi_mean[deg]':>13} "
          f"{'pred_shrink[%]':>14} {'trans_err[m]':>12} {'trans_err[%]':>12} "
          f"{'rot_err[deg]':>12}")

    rows = []
    for alt in args.altitudes:
        for tilt_deg in args.tilts:
            tilt = np.radians(tilt_deg)
            terr_list, rerr_list, npts_list, phi_list = [], [], [], []
            for _ in range(args.trials):
                # seed the floor generously around the expected footprint
                xs = rng.uniform(0.0, RANGE_MAX + 5.0, args.points)
                ys = rng.uniform(-RANGE_MAX, RANGE_MAX, args.points)
                pts_w = np.stack([xs, ys], axis=1)
                pts_z = (rng.normal(0.0, args.relief, args.points)
                         if args.relief > 0 else np.zeros(args.points))

                a = observe(pts_w, pts_z, np.zeros(2), 0.0, alt, tilt,
                            correct=args.correct)                                # target
                b = observe(pts_w, pts_z, np.array([dx, dy]), dyaw, alt, tilt,
                            correct=args.correct)                                # source
                if len(a) < 50 or len(b) < 50:   # ssm.min_points
                    continue

                guess = np.array([[np.cos(dyaw), -np.sin(dyaw), dx],
                                  [np.sin(dyaw), np.cos(dyaw), dy],
                                  [0, 0, 1]], dtype=np.float64)
                message, T = icp.compute(b, a, guess)
                if message != 'success':
                    continue
                est = (float(T[0, 2]), float(T[1, 2]),
                       float(np.arctan2(T[1, 0], T[0, 0])))
                te, re = se2_error(est, true_xyt)
                terr_list.append(te)
                rerr_list.append(abs(re))
                npts_list.append(len(a))
                # mean depression angle of the visible ensemble (from slant radii)
                radii = np.hypot(a[:, 0], a[:, 1])
                phi_list.append(np.degrees(np.mean(np.arcsin(
                    np.clip(alt / np.maximum(radii, 1e-6), -1, 1)))))

            if not terr_list:
                print(f"{tilt_deg:>9.0f} {alt:>6.1f} {'—':>6} {'—':>13} {'—':>14} "
                      f"{'no visible floor / icp fail':>38}")
                rows.append((tilt_deg, alt, 0, np.nan, np.nan, np.nan, np.nan, np.nan))
                continue

            phi_mean = float(np.mean(phi_list))
            pred = (1.0 - np.cos(np.radians(phi_mean))) * 100.0
            te_m = float(np.mean(terr_list))
            te_pct = 100.0 * te_m / true_norm if true_norm > 0 else np.nan
            re_d = float(np.mean(rerr_list))
            print(f"{tilt_deg:>9.0f} {alt:>6.1f} {int(np.mean(npts_list)):>6} "
                  f"{phi_mean:>13.1f} {pred:>14.1f} {te_m:>12.3f} "
                  f"{te_pct:>12.1f} {re_d:>12.2f}")
            rows.append((tilt_deg, alt, int(np.mean(npts_list)), phi_mean, pred,
                         te_m, te_pct, re_d))

    # CSV + plot
    os.makedirs(args.out_dir, exist_ok=True)
    csv_path = os.path.join(args.out_dir, 'tilt_icp_error.csv')
    with open(csv_path, 'w') as f:
        f.write('tilt_deg,altitude_m,n_pts,phi_mean_deg,pred_shrink_pct,'
                'trans_err_m,trans_err_pct,rot_err_deg\n')
        for r in rows:
            f.write(','.join('' if isinstance(v, float) and np.isnan(v) else str(v)
                             for v in r) + '\n')
    print(f"\nCSV -> {csv_path}")

    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(1, 2, figsize=(11, 4.2))
        for alt in args.altitudes:
            sel = [r for r in rows if r[1] == alt and not np.isnan(r[5])]
            if not sel:
                continue
            t = [r[0] for r in sel]
            axes[0].plot(t, [r[6] for r in sel], 'o-', label=f'alt {alt:g} m')
            axes[1].plot(t, [r[7] for r in sel], 'o-', label=f'alt {alt:g} m')
        axes[0].plot(args.tilts, [(1 - np.cos(np.radians(t))) * 100 for t in args.tilts],
                     'k--', alpha=0.6, label='1-cos(tilt) prediction')
        axes[0].set_xlabel('sonar tilt [deg]')
        axes[0].set_ylabel('translation error [% of true motion]')
        axes[0].set_title('2D ICP translation error vs tilt')
        axes[1].set_xlabel('sonar tilt [deg]')
        axes[1].set_ylabel('|yaw error| [deg]')
        axes[1].set_title('2D ICP rotation error vs tilt')
        for ax in axes:
            ax.grid(alpha=0.3)
            ax.legend()
        fig.tight_layout()
        png_path = os.path.join(args.out_dir, 'tilt_icp_error.png')
        fig.savefig(png_path, dpi=130)
        print(f"plot -> {png_path}")
    except Exception as e:  # matplotlib optional
        print(f"(plot skipped: {e})")

    return 0


if __name__ == '__main__':
    sys.exit(main())
