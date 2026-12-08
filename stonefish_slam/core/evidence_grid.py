# SPDX-FileCopyrightText: 2026 Seungmin Kim
#
# SPDX-License-Identifier: GPL-3.0-or-later
"""Voxel evidence grid shared by the camera and sonar map channels.

Each sensor writes log-odds *evidence* (how much one observation moves a voxel
away from the prior) into its own grid. The integrated map is the sum of the
channels: independent evidence adds in log-odds form (Elfes, IEEE Computer
1989, doi:10.1109/2.30720; Hornung et al., OctoMap, Autonomous Robots 2013,
doi:10.1007/s10514-012-9321-0). Nothing here switches between sensors.

Voxel (i, j, k) covers [i, i + 1) * resolution along each axis, the alignment
of an OctoMap key, so a cell of this grid and a cell of the deployed sonar
octree at the same resolution are the same box.

The prior p0 is not a tuning knob. A ray that ends on a surface crosses about
range / resolution voxels and only the last one is occupied, so the share of
occupied voxels along rays is resolution / range (`prior_from_ranges`).

Depth rays are not summed voxel by voxel near their surfaces. A ray's
marginal "the surface is in this voxel" is larger than p0 for every voxel
within about 1.7 sigma of its measured range, so with sigma much larger than
a voxel, summing those marginals over many rays turns a slab of voxels around
the surface occupied and lifts the top of the map. Near the measured range a
sample is instead an observation of where the surface lies relative to the
voxel; observations are averaged with inverse-variance weights (the Gaussian
posterior of the surface position, as a truncated signed-distance field
averages; Curless & Levoy, SIGGRAPH 1996) and the voxel's evidence is taken
once from that average (`add_surface`, `surface_evidence`).

The grid is dense over fixed bounds. ponytail: memory grows with the bounding
volume (a 90 m x 90 m x 14 m box at 0.3 m is 4.2 M voxels, 25 MB); a mission
much larger than that needs a hashed or octree store behind the same methods.
"""
import numpy as np
from scipy.special import logit, ndtr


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


class EvidenceGrid:
    """Dense log-odds evidence over an axis-aligned box.

    Attributes:
        resolution: voxel edge (m).
        prior: prior occupancy p0 shared by every channel that will be fused.
        key_min: integer key of voxel (0, 0, 0).
        evidence: float32 array, summed evidence per voxel (log-odds minus
            logit(prior)).
        updates: uint16 array, number of frames that touched each voxel.
        surface_w, surface_wd, surface_we: float32 arrays, summed weights,
            weighted signed distances and weighted mismatch probabilities of the
            surface observations (`add_surface`).
    """

    def __init__(self, lower, upper, resolution, prior):
        if not 0.0 < prior < 1.0:
            raise ValueError(f"prior must lie in (0, 1), got {prior}")
        self.resolution = float(resolution)
        self.prior = float(prior)
        self.key_min = np.floor(np.asarray(lower, dtype=float) / self.resolution).astype(np.int64)
        key_max = np.ceil(np.asarray(upper, dtype=float) / self.resolution).astype(np.int64)
        self.shape = tuple(int(n) for n in key_max - self.key_min)
        if min(self.shape) < 1:
            raise ValueError(f"empty grid: lower {lower}, upper {upper}")
        self.evidence = np.zeros(self.shape, np.float32)
        self.updates = np.zeros(self.shape, np.uint16)
        self.surface_w = np.zeros(self.shape, np.float32)
        self.surface_wd = np.zeros(self.shape, np.float32)
        self.surface_we = np.zeros(self.shape, np.float32)

    @classmethod
    def like(cls, other):
        """An empty grid with the geometry and prior of `other`."""
        grid = cls.__new__(cls)
        grid.resolution, grid.prior = other.resolution, other.prior
        grid.key_min, grid.shape = other.key_min.copy(), other.shape
        grid.evidence = np.zeros(other.shape, np.float32)
        grid.updates = np.zeros(other.shape, np.uint16)
        grid.surface_w = np.zeros(other.shape, np.float32)
        grid.surface_wd = np.zeros(other.shape, np.float32)
        grid.surface_we = np.zeros(other.shape, np.float32)
        return grid

    def same_geometry(self, other) -> bool:
        return (self.shape == other.shape and np.array_equal(self.key_min, other.key_min)
                and self.resolution == other.resolution and self.prior == other.prior)

    def index(self, points):
        """Flat voxel index of every (N, 3) point and the mask of points inside the grid."""
        keys = np.floor(np.asarray(points, dtype=float).reshape(-1, 3) / self.resolution).astype(np.int64)
        keys -= self.key_min
        inside = np.all((keys >= 0) & (keys < np.array(self.shape)), axis=1)
        flat = np.ravel_multi_index(keys[inside].T, self.shape) if inside.any() else np.empty(0, np.int64)
        return flat, inside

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

    def add_surface(self, points, distance, weight, eps) -> int:
        """Add surface observations: samples near the range their ray measured.

        A sample at signed distance d = r - s from the measured range r (positive
        in front of it) with weight w = (1 - eps) / sigma^2 says where the surface
        lies relative to the sample's voxel. Weights and weighted distances add
        up, so a voxel holds the inverse-variance mean of every observation of
        it (`camera_ism.ray_evidence` makes one ray count about once per voxel it
        crosses). Its evidence is read once from that mean (`surface_evidence`).
        `eps` is each observation's mismatch probability; the voxel keeps their
        weighted mean, the chance that its average rests on wrong matches.

        Returns:
            int: number of voxels updated.
        """
        flat, inside = self.index(points)
        if len(flat) == 0:
            return 0
        d = np.asarray(distance, dtype=float).ravel()[inside]
        w = np.asarray(weight, dtype=float).ravel()[inside]
        e = np.asarray(eps, dtype=float).ravel()[inside]
        cells = np.flatnonzero(np.bincount(flat, minlength=self.evidence.size))
        self.surface_we.reshape(-1)[cells] += np.bincount(flat, weights=w * e, minlength=self.evidence.size)[cells].astype(np.float32)
        self.surface_w.reshape(-1)[cells] += np.bincount(flat, weights=w, minlength=self.evidence.size)[cells].astype(np.float32)
        self.surface_wd.reshape(-1)[cells] += np.bincount(flat, weights=w * d,
                                                          minlength=self.evidence.size)[cells].astype(np.float32)
        up = self.updates.reshape(-1)
        up[cells] = np.minimum(up[cells].astype(np.int64) + 1, np.iinfo(np.uint16).max)
        return len(cells)

    def surface_evidence(self, flat=None):
        """Evidence of the averaged surface observations, once per voxel.

        With mean distance m, its deviation 1 / sqrt(W) and the weighted mismatch
        probability e, the same mixture as one depth ray (`camera_ism`): with
        probability 1 - e the average locates the surface,
        P(occ) = P(|Z* - s| <= res / 2) + p0 P(Z* - s < -res / 2), and with
        probability e it rests on wrong matches and says nothing (p0). The
        evidence is thereby bounded by e, not by numerics:
        logit(e p0) - logit(p0) <= evidence <= logit(1 - e + e p0) - logit(p0).
        Zero where nothing was observed. `flat` limits it to those flat indices.
        """
        pick = (lambda a: a.reshape(-1)) if flat is None else (lambda a: a.reshape(-1)[flat])
        # float64: in float32 a saturated mixture rounds to 1 and its logit is inf
        w, wd, we = (pick(a).astype(np.float64) for a in (self.surface_w, self.surface_wd, self.surface_we))
        out = np.zeros(w.shape)
        seen = w > 0
        mean = wd[seen] / w[seen]
        sd = 1.0 / np.sqrt(w[seen])
        e = np.clip(we[seen] / w[seen], 0.0, 1.0)
        half = 0.5 * self.resolution
        behind = ndtr((-half - mean) / sd)
        located = ndtr((half - mean) / sd) - behind + self.prior * behind
        p = np.clip((1.0 - e) * located + e * self.prior, 1e-12, 1.0 - 1e-12)
        out[seen] = logit(p) - logit(self.prior)
        return out.reshape(self.shape) if flat is None else out

    def log_odds(self):
        """Posterior log-odds of every voxel."""
        return logit(self.prior) + self.evidence + self.surface_evidence()

    def log_odds_at(self, flat):
        """Posterior log-odds of the voxels at the given flat indices."""
        return logit(self.prior) + self.evidence.reshape(-1)[flat] + self.surface_evidence(flat)

    def observed(self):
        return self.updates > 0

    def occupied(self):
        """Voxels whose posterior occupancy exceeds 0.5 (Bayes decision, equal costs)."""
        return self.observed() & (self.log_odds() > 0.0)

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

    def save(self, path):
        np.savez_compressed(path, evidence=self.evidence, updates=self.updates, key_min=self.key_min,
                            resolution=self.resolution, prior=self.prior, surface_w=self.surface_w,
                            surface_wd=self.surface_wd, surface_we=self.surface_we)

    @classmethod
    def load(cls, path):
        data = np.load(path)
        grid = cls.__new__(cls)
        grid.resolution, grid.prior = float(data['resolution']), float(data['prior'])
        grid.key_min = data['key_min'].astype(np.int64)
        grid.evidence, grid.updates = data['evidence'], data['updates']
        grid.shape = tuple(grid.evidence.shape)
        # channels without depth rays (sonar) carry no surface observations
        empty = lambda: np.zeros(grid.shape, np.float32)
        grid.surface_w = data['surface_w'] if 'surface_w' in data.files else empty()
        grid.surface_wd = data['surface_wd'] if 'surface_wd' in data.files else empty()
        grid.surface_we = data['surface_we'] if 'surface_we' in data.files else empty()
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
        out.surface_w += grid.surface_w
        out.surface_wd += grid.surface_wd
        out.surface_we += grid.surface_we
        total_updates += grid.updates
    out.updates = np.minimum(total_updates, np.iinfo(np.uint16).max).astype(np.uint16)
    return out
