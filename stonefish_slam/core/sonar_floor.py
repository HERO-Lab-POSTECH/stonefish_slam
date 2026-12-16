# SPDX-FileCopyrightText: 2025 Seungmin Kim
#
# SPDX-License-Identifier: GPL-3.0-or-later

"""The floor drop measured by the forward-looking sonar itself, from its first bottom return.

A down-tilted FLS sees nothing along a beam until the lowest ray of its vertical aperture meets the
floor: the echo rises from the dark water column to the seabed level there (the "seabed edge"). That
ray's direction is known from the mount (tilt, vertical aperture) and the vehicle's roll and pitch, so
the edge range r_e of a beam gives the drop to the floor where the footprint starts,
h(beta) = r_e(beta) u_z(beta), u_z the downward component of the edge ray, and the beams are combined
by their median (Cafaro, Mariani, Galeazzi, "BRINA", arXiv:2611.27817, Sec. III-C eq. 19-20; the
paper takes the median over the central beams |beta| < 10 deg and then a temporal median — here the
median over all beams of the frame, no temporal window).

This is the drop the floor model of the FFT seed and of the ICP points needs: the altimeter (the
simulator's DVL reports the shortest of its four beams) gives the drop under the vehicle, which over a
structure is shorter than the drop to the footprint the sonar images (krit tracks/sonar-tilt-geometry.md
10.5).

Detection of the first return has no intensity threshold of its own. The range cells are walked from
near to far, all beams at once. A beam that has not yet seen the floor is still in the water column, so
the last `train_cells` cells of every such beam (the leading windows of a CFAR) are samples of the
frame's water-column noise. A cell is a return when it exceeds every one of those N samples. For
independent, identically distributed noise this order-statistic test is distribution-free: a noise
cell exceeds the largest of N noise samples with probability at most 1 / (N + 1) (ties only lower it)
— no noise model and no intensity level is assumed (an order-statistic CFAR at its top rank). With the
node's CFAR training length (CFAR.Ntc = 20) and 512 beams, N is about 10 000 and a water-column cell is
taken for the edge with probability about 1e-4 per cell. A detected beam leaves the pool, so the pool
stays water column. Testing starts when the first window is full: a floor nearer than range_min plus
`train_cells` cells is not measured, and if it lies inside that first window the pool holds returns and
the frame reports no edge.

A beam with no detection counts as "no return within range" (+inf) in the median, so the frame has an
edge only when more than half of its beams see one (the median's breakdown point); otherwise the caller
keeps the altimeter value.
"""

import numpy as np

__all__ = ['FirstReturnDrop', 'roll_pitch_ned']


def roll_pitch_ned(q) -> tuple:
    """Roll and pitch (rad) of an orientation quaternion world_ned <- body_frd (x, y, z, w), Z-Y-X order.

    Positive roll lowers the starboard side, positive pitch raises the nose (NED / FRD).

    Args:
        q: object with x, y, z, w (geometry_msgs/Quaternion) or a sequence (x, y, z, w).

    Returns:
        tuple: (roll, pitch) in radians.
    """
    x, y, z, w = (q.x, q.y, q.z, q.w) if hasattr(q, 'w') else q
    roll = float(np.arctan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)))
    pitch = float(np.arcsin(np.clip(2.0 * (w * y - z * x), -1.0, 1.0)))
    return roll, pitch


class FirstReturnDrop:
    """Floor drop (m) of one polar FLS image from its first bottom return (see the module docstring)."""

    def __init__(self, num_bins: int, num_beams: int, range_min: float, range_max: float,
                 horizontal_fov_rad: float, vertical_fov_rad: float, tilt_rad: float, train_cells: int):
        """
        Args:
            num_bins (int): range cells (image rows, row 0 = far).
            num_beams (int): beams (image columns, column 0 = port edge of the fan).
            range_min, range_max (float): slant range of the nearest and farthest row (m) — the row
                convention of `feature_extraction`, which places the ICP points.
            horizontal_fov_rad (float): fan width.
            vertical_fov_rad (float): vertical aperture; the edge ray is its lower edge.
            tilt_rad (float): depression of the boresight below the vehicle's horizontal plane.
            train_cells (int): leading-window length per beam (the node's CFAR.Ntc).
        """
        if train_cells < 1 or train_cells >= num_bins:
            raise ValueError(f"1 <= train_cells < num_bins needed, got {train_cells}")
        self.n = int(train_cells)
        # slant range of each cell, near -> far
        self.ranges = range_min + np.arange(num_bins) / (num_bins - 1) * (range_max - range_min)
        beta = np.linspace(-horizontal_fov_rad / 2.0, horizontal_fov_rad / 2.0, num_beams)
        e = -vertical_fov_rad / 2.0
        # Edge ray in the body frame (FRD: x forward, y starboard, z down): bearing beta about the
        # sonar's up axis, elevation e from the boresight. Boresight (cos t, 0, sin t), up axis
        # (sin t, 0, -cos t) — the ray model of `localization_fft.beam_bearing`.
        t = tilt_rad
        self.ray = np.stack([np.cos(e) * np.cos(beta) * np.cos(t) + np.sin(e) * np.sin(t),
                             np.cos(e) * np.sin(beta),
                             np.cos(e) * np.cos(beta) * np.sin(t) - np.sin(e) * np.cos(t)], axis=1)

    def edge_rows(self, polar_img: np.ndarray) -> np.ndarray:
        """Index (near -> far) of each beam's first return, -1 where the beam has none.

        Args:
            polar_img (np.ndarray): (num_bins, num_beams) intensity, row 0 = far.

        Returns:
            np.ndarray: (num_beams,) int.
        """
        x = np.asarray(polar_img, dtype=np.float64)[::-1]              # near -> far
        n = self.n
        # wmax[k - n, b] = max of beam b's cells k-n .. k-1 (its leading window for cell k)
        wmax = np.lib.stride_tricks.sliding_window_view(x[:-1], n, axis=0).max(axis=2)
        first = np.full(x.shape[1], -1)
        water = np.ones(x.shape[1], dtype=bool)                        # beams not yet on the floor
        for k in range(n, x.shape[0]):
            if not water.any():
                break
            hit = water & (x[k] > wmax[k - n, water].max())
            first[hit] = k
            water &= ~hit
        return first

    def edge_ray_down(self, roll: float = 0.0, pitch: float = 0.0) -> np.ndarray:
        """Downward (NED z) component of each beam's edge ray at the given roll and pitch (rad)."""
        sr, cr, sp, cp = np.sin(roll), np.cos(roll), np.sin(pitch), np.cos(pitch)
        # third row of R_y(pitch) R_x(roll), the Z-Y-X attitude without its yaw
        return self.ray @ np.array([-sp, cp * sr, cp * cr])

    def estimate(self, polar_img: np.ndarray, roll: float = 0.0, pitch: float = 0.0):
        """Floor drop of the frame.

        Args:
            polar_img (np.ndarray): (num_bins, num_beams) polar image, row 0 = far.
            roll, pitch (float): vehicle attitude (rad, NED / FRD) — the IMU's, through navigation.

        Returns:
            tuple: (drop in m, or None when at most half of the beams see a return; number of beams
            with a return).
        """
        rows = self.edge_rows(polar_img)
        uz = self.edge_ray_down(roll, pitch)
        ok = (rows >= 0) & (uz > 0.0)
        h = np.full(rows.shape, np.inf)
        h[ok] = self.ranges[rows[ok]] * uz[ok]
        med = float(np.median(h))
        return (med if np.isfinite(med) else None), int(ok.sum())
