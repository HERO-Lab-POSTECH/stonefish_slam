# SPDX-FileCopyrightText: 2026 Seungmin Kim
#
# SPDX-License-Identifier: GPL-3.0-or-later
"""Voxel grids shared by the camera and sonar map channels.

`EvidenceGrid`: each sensor writes log-odds *evidence* (how much one
observation moves a voxel away from the prior) into its own grid. The
integrated map is the sum of the channels: independent evidence adds in
log-odds form (Elfes, IEEE Computer 1989, doi:10.1109/2.30720; Hornung et al.,
OctoMap, Autonomous Robots 2013, doi:10.1007/s10514-012-9321-0). Nothing here
switches between sensors.

`SignedDistanceGrid`: each sensor frame casts at most one signed vote per
voxel, F in [-1, 1] (positive in front of the first surface, negative behind
it) with a weight w in [0, 1], and the grid keeps the weighted mean of the
votes — the cumulative signed distance of Curless & Levoy (SIGGRAPH 1996,
eqs. 3-4) and KinectFusion (Newcombe et al., ISMAR 2011). The surface is the
zero crossing of the mean, so it sits where the observations put it however
wide their noise is, and correlated observations of one surface are averaged
instead of multiplied (tracks/map-m1.md 10). The integrated map pools the
channels' votes.

Voxel (i, j, k) covers [i, i + 1) * resolution along each axis, the alignment
of an OctoMap key, so a cell of these grids and a cell of the deployed sonar
octree at the same resolution are the same box.

The prior p0 is not a tuning knob. A ray that ends on a surface crosses about
range / resolution voxels and only the last one is occupied, so the share of
occupied voxels along rays is resolution / range (`prior_from_ranges`).

The grids are dense over fixed bounds. ponytail: memory grows with the bounding
volume (a 90 m x 90 m x 14 m box at 0.3 m is 4.2 M voxels: 17 MB per float32
field, 34 MB per float64 field); a mission much larger than that needs a hashed
or octree store behind the same methods.
"""
import numpy as np
from scipy.special import logit


def prior_from_ranges(resolution, ranges):
    """Prior occupancy p0 = resolution / median first-surface range.

    Args:
        resolution: voxel edge (m).
        ranges: first-surface ranges (m) measured along sensor rays.

    Returns:
        float: p0 in (0, 1).
    """
    r = np.asarray(ranges, dtype=float)
    r = r[np.isfinite(r) & (r > resolution)]
    if len(r) == 0:
        raise ValueError("no range longer than one voxel to derive the prior from")
    return float(resolution / np.median(r))


class VoxelGrid:
    """Geometry shared by the map grids: an axis-aligned box of voxels on OctoMap keys.

    Attributes:
        resolution: voxel edge (m).
        key_min: integer key of voxel (0, 0, 0).
        shape: voxels along x, y, z.
    """

    def __init__(self, lower, upper, resolution):
        self.resolution = float(resolution)
        self.key_min = np.floor(np.asarray(lower, dtype=float) / self.resolution).astype(np.int64)
        key_max = np.ceil(np.asarray(upper, dtype=float) / self.resolution).astype(np.int64)
        self.shape = tuple(int(n) for n in key_max - self.key_min)
        if min(self.shape) < 1:
            raise ValueError(f"empty grid: lower {lower}, upper {upper}")

    def index(self, points):
        """Flat voxel index of every (N, 3) point and the mask of points inside the grid."""
        keys = np.floor(np.asarray(points, dtype=float).reshape(-1, 3) / self.resolution).astype(np.int64)
        keys -= self.key_min
        inside = np.all((keys >= 0) & (keys < np.array(self.shape)), axis=1)
        flat = np.ravel_multi_index(keys[inside].T, self.shape) if inside.any() else np.empty(0, np.int64)
        return flat, inside

    def flat_centers(self, flat):
        """World coordinates (N, 3) of the voxel centres at the given flat indices."""
        keys = np.stack(np.unravel_index(np.asarray(flat, dtype=np.int64), self.shape), axis=1)
        return (keys + self.key_min + 0.5) * self.resolution

    def centers(self, mask):
        """World coordinates (N, 3) of the voxel centres selected by a boolean mask."""
        return (np.argwhere(mask) + self.key_min + 0.5) * self.resolution

    def occupied_points(self):
        return self.centers(self.occupied())

    def top_surface(self, mask=None):
        """2D map: z of the highest occupied voxel centre per (x, y) column.

        The world frame is NED (z down), so the highest voxel has the smallest z.

        Returns:
            (nx, ny) float array, NaN where the column has no occupied voxel.
        """
        occ = self.occupied() if mask is None else mask
        any_occ = occ.any(axis=2)
        first = np.argmax(occ, axis=2)          # smallest k = smallest z
        z = (first + self.key_min[2] + 0.5) * self.resolution
        return np.where(any_occ, z, np.nan)

    def column_centers(self):
        """(x, y) centres of the columns, as two 1D arrays."""
        x = (np.arange(self.shape[0]) + self.key_min[0] + 0.5) * self.resolution
        y = (np.arange(self.shape[1]) + self.key_min[1] + 0.5) * self.resolution
        return x, y

    def _same_box(self, other) -> bool:
        return (self.shape == other.shape and np.array_equal(self.key_min, other.key_min)
                and self.resolution == other.resolution)


class EvidenceGrid(VoxelGrid):
    """Dense log-odds evidence over an axis-aligned box.

    Attributes:
        resolution: voxel edge (m).
        prior: prior occupancy p0 shared by every channel that will be fused.
        key_min: integer key of voxel (0, 0, 0).
        evidence: float32 array, summed evidence per voxel (log-odds minus
            logit(prior)).
        updates: uint16 array, number of frames that touched each voxel.
    """

    def __init__(self, lower, upper, resolution, prior):
        if not 0.0 < prior < 1.0:
            raise ValueError(f"prior must lie in (0, 1), got {prior}")
        super().__init__(lower, upper, resolution)
        self.prior = float(prior)
        self.evidence = np.zeros(self.shape, np.float32)
        self.updates = np.zeros(self.shape, np.uint16)

    @classmethod
    def like(cls, other):
        """An empty grid with the geometry and prior of `other`."""
        grid = cls.__new__(cls)
        grid.resolution, grid.prior = other.resolution, other.prior
        grid.key_min, grid.shape = other.key_min.copy(), other.shape
        grid.evidence = np.zeros(other.shape, np.float32)
        grid.updates = np.zeros(other.shape, np.uint16)
        return grid

    def same_geometry(self, other) -> bool:
        return self._same_box(other) and self.prior == other.prior

    def add_frame(self, points, evidence) -> int:
        """Add one frame of evidence.

        Samples of the same frame that fall into one voxel are averaged and the
        voxel is updated once: neighbouring samples of one frame share their
        errors, so counting each of them as a separate observation would
        overstate the evidence (the per-voxel averaging of the deployed
        mapping_3d Python path follows the same rule).

        Args:
            points: (N, 3) sample positions (m).
            evidence: (N,) log-odds evidence of each sample.

        Returns:
            int: number of voxels updated.
        """
        flat, inside = self.index(points)
        if len(flat) == 0:
            return 0
        values = np.asarray(evidence, dtype=float).ravel()[inside]
        # Per-voxel sums over the whole grid: a linear pass instead of sorting the samples
        # (np.unique), the same sums in the same order.
        count = np.bincount(flat, minlength=self.evidence.size)
        cells = np.flatnonzero(count)
        mean = np.bincount(flat, weights=values, minlength=self.evidence.size)[cells] / count[cells]
        ev = self.evidence.reshape(-1)
        ev[cells] += mean.astype(np.float32)
        up = self.updates.reshape(-1)
        up[cells] = np.minimum(up[cells].astype(np.int64) + 1, np.iinfo(np.uint16).max)
        return len(cells)

    def log_odds(self):
        """Posterior log-odds of every voxel."""
        return logit(self.prior) + self.evidence

    def observed(self):
        return self.updates > 0

    def occupied(self):
        """Voxels whose posterior occupancy exceeds 0.5 (Bayes decision, equal costs)."""
        return self.observed() & (self.log_odds() > 0.0)

    def save(self, path):
        np.savez_compressed(path, evidence=self.evidence, updates=self.updates, key_min=self.key_min,
                            resolution=self.resolution, prior=self.prior)

    @classmethod
    def load(cls, path):
        data = np.load(path)
        grid = cls.__new__(cls)
        grid.resolution, grid.prior = float(data['resolution']), float(data['prior'])
        grid.key_min = data['key_min'].astype(np.int64)
        grid.evidence, grid.updates = data['evidence'], data['updates']
        grid.shape = tuple(grid.evidence.shape)
        return grid


def fuse(*grids):
    """Integrated map: the sum of the channels' evidence (conditionally independent sensors).

    Args:
        grids: EvidenceGrid channels with identical geometry and prior.

    Returns:
        EvidenceGrid: a new grid; the inputs are not modified.
    """
    if not grids:
        raise ValueError("nothing to fuse")
    out = EvidenceGrid.like(grids[0])
    total_updates = np.zeros(out.shape, np.int64)
    for grid in grids:
        if not grid.same_geometry(out):
            raise ValueError("channels must share bounds, resolution and prior")
        out.evidence += grid.evidence
        total_updates += grid.updates
    out.updates = np.minimum(total_updates, np.iinfo(np.uint16).max).astype(np.uint16)
    return out


class SignedDistanceGrid(VoxelGrid):
    """Weighted mean of signed votes per voxel; the surface is its zero crossing.

    A vote of one sensor frame on one voxel is F = 1 - 2 P(the voxel centre lies
    behind the first surface along that sensor's ray | the observation is valid),
    with weight w = P(the observation is valid). The grid keeps W = sum w and
    WF = sum w F (Curless & Levoy 1996, eqs. 3-4), so WF / W is the weighted mean
    and WF < 0 means the pooled P(behind) exceeds 0.5 — a Bayes decision on the
    sign, with no threshold of its own. A voxel nobody voted on (W = 0) is
    unknown: neither inside nor outside, and never a surface.

    Attributes:
        weight: float64 array, W.
        weighted: float64 array, WF.
    """

    def __init__(self, lower, upper, resolution):
        super().__init__(lower, upper, resolution)
        self.weight = np.zeros(self.shape)
        self.weighted = np.zeros(self.shape)

    @classmethod
    def like(cls, other):
        """An empty grid with the geometry of `other` (any VoxelGrid)."""
        grid = cls.__new__(cls)
        grid.resolution, grid.key_min, grid.shape = other.resolution, other.key_min.copy(), other.shape
        grid.weight = np.zeros(other.shape)
        grid.weighted = np.zeros(other.shape)
        return grid

    def same_geometry(self, other) -> bool:
        return self._same_box(other)

    def add_votes(self, flat, value, weight) -> int:
        """Add one frame's votes: flat voxel indices, F in [-1, 1], w in [0, 1].

        One frame is one observation of a voxel: votes of the same frame on the
        same voxel are averaged and counted once (the counting rule every
        channel follows, so no sensor outvotes another by its sample density).

        Returns:
            int: number of voxels updated.
        """
        flat = np.asarray(flat, dtype=np.int64).ravel()
        if len(flat) == 0:
            return 0
        value = np.asarray(value, dtype=float).ravel()
        weight = np.asarray(weight, dtype=float).ravel()
        cells, slot, count = np.unique(flat, return_inverse=True, return_counts=True)
        self.weight.reshape(-1)[cells] += np.bincount(slot, weights=weight) / count
        self.weighted.reshape(-1)[cells] += np.bincount(slot, weights=weight * value) / count
        return len(cells)

    def observed(self):
        return self.weight > 0

    def inside(self):
        """Voxels behind the zero crossing: the pooled P(behind the first surface) exceeds 0.5."""
        return self.observed() & (self.weighted < 0)

    def outside(self):
        return self.observed() & (self.weighted >= 0)

    def occupied(self):
        """The surface: inside voxels whose voxel directly above (k - 1, NED) is observed outside.

        A visible surface is a zero crossing from + to - along the viewing
        direction (KinectFusion stops its ray march there and treats - to + as
        a back face). Both sensors look down onto the scene, so in a 2.5D
        column the crossing is outside above, inside below, and both voxels
        must be observed: an inside voxel under an unknown one (W = 0) has no
        observed crossing (Curless & Levoy skip zero-weight samples), and one
        that is only outside below is a back face. Side walls, outside only
        sideways, are not part of this surface (tracks/map-m1.md 12).
        """
        above = np.zeros(self.shape, bool)
        above[:, :, 1:] = self.outside()[:, :, :-1]
        return self.inside() & above

    def save(self, path):
        np.savez_compressed(path, weight=self.weight, weighted=self.weighted, key_min=self.key_min,
                            resolution=self.resolution)

    @classmethod
    def load(cls, path):
        data = np.load(path)
        grid = cls.__new__(cls)
        grid.resolution = float(data['resolution'])
        grid.key_min = data['key_min'].astype(np.int64)
        grid.weight, grid.weighted = data['weight'].astype(float), data['weighted'].astype(float)
        grid.shape = tuple(grid.weight.shape)
        return grid


def fuse_signed_distance(*grids):
    """Integrated signed-distance map: every channel's votes pooled into one weighted mean.

    Args:
        grids: SignedDistanceGrid channels with identical geometry.

    Returns:
        SignedDistanceGrid: a new grid; the inputs are not modified.
    """
    if not grids:
        raise ValueError("nothing to fuse")
    out = SignedDistanceGrid.like(grids[0])
    for grid in grids:
        if not grid.same_geometry(out):
            raise ValueError("channels must share bounds and resolution")
        out.weight += grid.weight
        out.weighted += grid.weighted
    return out
