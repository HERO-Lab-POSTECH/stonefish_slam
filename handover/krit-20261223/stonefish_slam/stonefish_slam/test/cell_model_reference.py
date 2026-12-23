# SPDX-FileCopyrightText: 2025 Seungmin Kim
#
# SPDX-License-Identifier: GPL-3.0-or-later
"""The cell-centred sonar model written a second time, in numpy, for the tests.

Not a test module itself (no `test_` prefix). It follows the description in
`docs/site/docs/methodology/mapping.md` and the formulas of `cpp/cell_model.h`,
one voxel at a time, with a plain dict as the map and a plain dict as the
free-space cover - nothing is shared with `cpp/ray_processor.cpp` except the
model. A test feeds the same images to both and compares every voxel.
"""
import math

import numpy as np

SUBDIVISION = 3   # sub-cells per voxel side (cell_model.h kSubdivision)


def lround(x):
    """C `lround`: nearest integer, halves away from zero (numpy rounds halves to even)."""
    x = np.asarray(x, dtype=float)
    return (np.sign(x) * np.floor(np.abs(x) + 0.5)).astype(int)


class Reference:
    """One sonar, one map. `process(image, T)` applies one image and returns the increments."""

    def __init__(self, *, voxel, range_min, range_max, range_resolution, fov, aperture, bearing_step,
                 threshold, log_odds_free, log_odds_occupied, lambda_decay=None, first_touch_ratio=1.0):
        self.voxel, self.range_min, self.range_max = voxel, range_min, range_max
        self.range_resolution, self.fov, self.half_aperture = range_resolution, fov, aperture / 2.0
        self.step, self.threshold = bearing_step, threshold
        self.miss = log_odds_free
        self.p_detect = 1.0 - math.exp(log_odds_free)
        self.p_false_alarm = self.p_detect / (math.exp(log_odds_occupied) - 1.0 + self.p_detect)
        self.prior = voxel / range_max
        self.lambda_decay = lambda_decay           # None = no range weighting
        # What the octree does to a positive increment on a voxel it has not stored yet
        # (adaptive_update: adaptive_max_ratio). 1.0 = adaptive_update switched off.
        self.first_touch_ratio = first_touch_ratio
        self.log_odds = {}                         # voxel key -> stored evidence
        self.cover = {}                            # voxel key -> 27 booleans
        self.discarded_returns = 0                 # misses given to a voxel whose centre was on a return pixel
        offsets = (np.arange(SUBDIVISION) + 0.5) / SUBDIVISION * voxel - voxel / 2.0
        self.sub = np.stack(np.meshgrid(offsets, offsets, offsets, indexing='ij'), -1).reshape(-1, 3)

    # ---- image geometry -------------------------------------------------
    def _row(self, rng):
        row = lround((self.range_max - rng) / self.range_resolution)
        return np.where((row >= 0) & (row < self.rows), row, -1)

    def _beam(self, bearing):
        spacing = self.fov / (self.beams - 1)
        n = lround((bearing + self.fov / 2.0) / (spacing * self.step))
        return np.where((n >= 0) & (n * self.step <= self.beams - 1), n * self.step, -1)

    def _occupancy(self, key):
        odds = math.exp(self.log_odds.get(key, 0.0)) * self.prior / (1.0 - self.prior)
        return odds / (1.0 + odds)

    def _return_log_odds(self, q_others):
        a = (1.0 - self.p_false_alarm) * q_others
        return math.log((1.0 - a * (1.0 - self.p_detect)) / (1.0 - a))

    # ---- one image ------------------------------------------------------
    def process(self, image, transform, keys):
        """Apply one image seen from `transform` (sonar -> world) to the voxels `keys` (N x 3 ints).

        `keys` must contain every voxel the image can touch. Returns {key: (kind, increment)}.
        """
        self.rows, self.beams = image.shape
        rotation, origin = transform[:3, :3], transform[:3, 3]
        used = np.arange(0, self.beams, self.step)
        first_return = np.zeros(self.beams, int)         # row of the nearest return; 0 when the beam has none
        reach = 0.0
        for b in used:
            rows = np.nonzero(image[:, b] > self.threshold)[0]
            if len(rows) == 0:
                reach = self.range_max
            else:
                first_return[b] = rows.max()             # largest row = nearest range
                reach = max(reach, self.range_max - rows.min() * self.range_resolution)

        centres = ((keys + 0.5) * self.voxel - origin) @ rotation            # sonar frame
        points = centres[:, None, :] + (self.sub @ rotation)[None, :, :]     # sub-cell centres, sonar frame
        rng = np.linalg.norm(points, axis=-1)
        beam = self._beam(np.arctan2(points[..., 1], points[..., 0]))
        row = self._row(rng)
        empty = ((rng > self.range_min) & (np.abs(points[..., 2]) <= rng * math.sin(self.half_aperture))
                 & (beam >= 0) & (row >= 0) & (row > first_return[np.maximum(beam, 0)]))

        before_map = dict(self.log_odds)                 # every voxel of one image reads the map as it was
        result = {}
        for i, key in enumerate(map(tuple, keys)):
            seen_before = self.cover.get(key, np.zeros(len(self.sub), bool))
            seen_now = empty[i]
            if seen_now.any():
                self.cover[key] = seen_before | seen_now
            x, y, z = centres[i]
            centre_range = math.sqrt(x * x + y * y + z * z)
            bearing, elevation = math.atan2(y, x), math.asin(z / centre_range)
            on_return = (self.range_min < centre_range <= reach and abs(elevation) <= self.half_aperture)
            if on_return:
                b, r = int(self._beam(bearing)), int(self._row(centre_range))
                on_return = b >= 0 and 0 <= r <= first_return[b] and image[r, b] > self.threshold
            if seen_now.any() and (seen_before | seen_now).all():
                # The whole voxel is known empty and this image looked at it: a miss, and a
                # return at its centre in the same image is not counted.
                kind, increment = 'miss', self.miss
                self.discarded_returns += int(on_return)
            else:
                if not on_return:
                    continue
                steps = math.ceil(2.0 * self.half_aperture * centre_range / (0.5 * self.voxel))
                q_others, others = 1.0, []
                for e in range(steps + 1):
                    angle = -self.half_aperture + 2.0 * self.half_aperture * e / steps
                    p = centre_range * np.array([math.cos(angle) * math.cos(bearing),
                                                 math.cos(angle) * math.sin(bearing), math.sin(angle)])
                    other = tuple(np.floor((rotation @ p + origin) / self.voxel).astype(int))
                    if other == key or other in others:
                        continue
                    others.append(other)
                    odds = math.exp(before_map.get(other, 0.0)) * self.prior / (1.0 - self.prior)
                    q_others *= 1.0 - self.p_detect * odds / (1.0 + odds)
                kind, increment = 'return', self._return_log_odds(q_others)
            if self.lambda_decay is not None:
                increment *= math.exp(-self.lambda_decay * centre_range / self.range_max)
            if increment > 0.0 and key not in before_map:
                increment *= self.first_touch_ratio
            result[key] = (kind, increment)
        for key, (_kind, increment) in result.items():
            self.log_odds[key] = self.log_odds.get(key, 0.0) + increment
        return result
