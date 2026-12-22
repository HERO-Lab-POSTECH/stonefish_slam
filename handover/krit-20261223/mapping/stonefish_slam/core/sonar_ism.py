# SPDX-FileCopyrightText: 2026 Seungmin Kim
#
# SPDX-License-Identifier: GPL-3.0-or-later
"""Inverse sensor model of a forward-looking sonar (FLS) image.

A pixel (range bin k, beam j) sums the echoes over the vertical aperture, so
the elevation of a reflector is unknown: the pixel speaks about an arc. Two
parts, neither with an intensity threshold:

1. Echo model (`EchoModel`). The intensity histogram is a mixture of receiver
   noise and echoes. Noise: a zero-mean Gaussian clipped at 0 (the simulator's
   additive FLS noise; Stonefish `<noise additive=...>`). Echoes: a gamma plus
   a uniform floor, so that weak echoes keep some probability at low
   intensity. EM fits it on a sample of images.

2. Arc evidence (`image_evidence`). The arc of bin k holds
   N_k = range * vertical_fov / resolution voxels (the beam width sets the
   arc length, the bin width the radial extent). With voxel prior p0 the
   probability that at least one of them reflects is
   alpha_k = 1 - (1 - p0)^N_k, and a pixel of intensity I gives

       P(A_k | I) = alpha_k E(I) / (alpha_k E(I) + (1 - alpha_k) N(I)).

   For a voxel v on that arc

       P(v occ | I) = S_k * P(A_k | I) * p0 / alpha_k + (1 - S_k) * p0,

   S_k = prod_{j nearer than k} (1 - P(A_j | I_j)) being the probability that
   nothing nearer on the beam reflects: unshadowed and echoing, v is one of
   the N_k candidates; unshadowed and silent, v is free; behind a nearer
   reflector the pixel cannot say which elevations it still sees, so v keeps
   its prior (first-return beam model). The evidence is
   logit(P(v occ | I)) - logit(p0).

   Several views carve the arcs down to the surface: the idea of the
   free-space stage of FLS_stereocam_fusion (js21kim, fls_space_carving.py),
   here with the evidence taken from the echo model instead of fixed
   probabilities. Echoes behind the first return are left out on purpose:
   their arcs reach below the surface, where no later view can carve them, and
   would accumulate as occupied ground under the seabed.

Image layout follows `mapping_3d.SonarMapping3D`: rows are range bins with row 0
the far end (range = range_max - row * (range_max - range_min) / num_bins),
columns are beams from -hfov / 2 (port) to +hfov / 2. The sonar frame is the
body FRD frame pitched down by the tilt.
"""
import numpy as np
from scipy.special import gammainc, logit, ndtr

LEVELS = 256        # uint8 sonar image


def _clipped_gaussian_pmf(sigma):
    """P(I = k), k = 0..255, of round(max(0, n)) with n ~ N(0, sigma^2)."""
    edges = np.arange(LEVELS + 1) - 0.5
    cdf = ndtr(edges / sigma)
    cdf[0], cdf[-1] = 0.0, 1.0           # everything below 0.5 is 0, the top level takes the tail
    return np.diff(cdf)


def _gamma_pmf(shape, scale):
    edges = np.clip(np.arange(LEVELS + 1) - 0.5, 0.0, None)
    cdf = gammainc(shape, edges / scale)
    cdf[-1] = 1.0
    return np.diff(cdf)


class EchoModel:
    """Two-class intensity model of FLS pixels: noise N(I) and echo E(I).

    Attributes:
        sigma: noise deviation (intensity levels).
        weights: mixing weights (noise, gamma echo, uniform echo).
        gamma_shape, gamma_scale: echo gamma parameters.
        log_noise, log_echo: log N(I) and log E(I) for I = 0..255.
    """

    def __init__(self, sigma, weights, gamma_shape, gamma_scale):
        self.sigma = float(sigma)
        self.weights = np.asarray(weights, dtype=float)
        self.gamma_shape, self.gamma_scale = float(gamma_shape), float(gamma_scale)
        noise = _clipped_gaussian_pmf(self.sigma)
        w_g, w_u = self.weights[1], self.weights[2]
        echo = (w_g * _gamma_pmf(self.gamma_shape, self.gamma_scale) + w_u / LEVELS) / (w_g + w_u)
        tiny = np.finfo(float).tiny
        self.log_noise = np.log(np.maximum(noise, tiny))
        self.log_echo = np.log(np.maximum(echo, tiny))

    @classmethod
    def fit(cls, histogram, iterations=200, tol=1e-9):
        """EM on an intensity histogram (counts of levels 0..255).

        The noise deviation is updated by a 1-D search over a log grid (its
        M-step has no closed form for the clipped Gaussian); the gamma by
        weighted moments.
        """
        counts = np.asarray(histogram, dtype=float)
        if counts.shape != (LEVELS,) or counts.sum() <= 0:
            raise ValueError("histogram must be 256 non-negative counts")
        levels = np.arange(LEVELS, dtype=float)
        sigmas = np.geomspace(0.2, 40.0, 400)
        noise_table = np.array([_clipped_gaussian_pmf(s) for s in sigmas])
        # Start: noise = the lowest levels, echoes = moments of the rest.
        sigma, w = 1.0, np.array([0.8, 0.15, 0.05])
        bright = counts * (levels > 0)
        m = (bright * levels).sum() / bright.sum()
        v = (bright * (levels - m) ** 2).sum() / bright.sum()
        shape, scale = m * m / v, v / m
        previous = -np.inf
        for _ in range(iterations):
            comp = np.stack([_clipped_gaussian_pmf(sigma), _gamma_pmf(shape, scale),
                             np.full(LEVELS, 1.0 / LEVELS)])
            joint = w[:, None] * comp
            total = np.maximum(joint.sum(axis=0), np.finfo(float).tiny)
            loglik = float((counts * np.log(total)).sum())
            resp = joint / total * counts            # expected counts per component and level
            w = resp.sum(axis=1) / counts.sum()
            with np.errstate(divide='ignore'):
                ll_sigma = (resp[0] * np.log(np.maximum(noise_table, np.finfo(float).tiny))).sum(axis=1)
            sigma = float(sigmas[np.argmax(ll_sigma)])
            rg = resp[1]
            m = (rg * levels).sum() / rg.sum()
            v = max((rg * (levels - m) ** 2).sum() / rg.sum(), 1e-6)
            shape, scale = m * m / v, v / m
            if loglik - previous < tol * abs(loglik):
                break
            previous = loglik
        return cls(sigma, w, shape, scale)

    def to_dict(self):
        return {'sigma': self.sigma, 'weights': self.weights.tolist(),
                'gamma_shape': self.gamma_shape, 'gamma_scale': self.gamma_scale}

    def echo_class(self):
        """Levels 0..255 the fitted mixture calls echo: the Bayes decision with the EM weights,
        log(w_gamma + w_uniform) + log E(I) > log w_noise + log N(I) (the decision of `first_return_ranges`)."""
        w_noise, w_echo = self.weights[0], self.weights[1] + self.weights[2]
        return (np.log(w_echo) + self.log_echo) > (np.log(w_noise) + self.log_noise)

    def scaled_echo_pmf(self, a):
        """Level probabilities of a X, X the echo intensity, for an intensity scale a > 0.

        X is the continuous law behind E: with weight w_gamma the gamma (gamma_shape, gamma_scale), with weight
        w_uniform the uniform on [-0.5, 255.5]; the level edges I +- 0.5 (open at both ends, as `_gamma_pmf`) give E's
        level probabilities from it. a X is the gamma of scale a gamma_scale and the uniform on [-0.5 a, 255.5 a]:
        an intensity scale only, as the Stonefish FLS multiplies the echo intensity by its elevation lobe
        (Library/shaders/sonarOutput.comp:80). Registered: docs/height_posterior_lobe_L2.md.
        """
        a = float(a)
        w_g, w_u = self.weights[1], self.weights[2]
        lo = np.arange(LEVELS, dtype=float) - 0.5
        hi = lo + 1.0
        lo[0], hi[-1] = -np.inf, np.inf
        uniform = np.clip(np.minimum(hi, (LEVELS - 0.5) * a) - np.maximum(lo, -0.5 * a), 0.0, None) / (LEVELS * a)
        return (w_g * _gamma_pmf(self.gamma_shape, self.gamma_scale * a) + w_u * uniform) / (w_g + w_u)


class FlsGeometry:
    """Beam geometry of the FLS and its mounting on the body (FRD).

    Args:
        horizontal_fov, vertical_fov: degrees.
        num_beams, num_bins: image width and height.
        range_min, range_max: metres.
        tilt_deg: depression of the boresight below the body x-y plane.
        position: sonar origin in the body frame (m).
    """

    def __init__(self, horizontal_fov, vertical_fov, num_beams, num_bins, range_min, range_max,
                 tilt_deg, position=(0.0, 0.0, 0.0)):
        self.num_beams, self.num_bins = int(num_beams), int(num_bins)
        self.range_min, self.range_max = float(range_min), float(range_max)
        self.vertical_fov = np.radians(vertical_fov)
        self.bearings = np.linspace(-np.radians(horizontal_fov) / 2, np.radians(horizontal_fov) / 2,
                                    self.num_beams)
        self.ranges = self.range_max - np.arange(self.num_bins) * (self.range_max - self.range_min) / self.num_bins
        t = np.radians(tilt_deg)
        # Pitch about body y by -tilt in FRD (nose down): x_sonar -> (cos t, 0, sin t).
        rot = np.array([[np.cos(t), 0.0, -np.sin(t)], [0.0, 1.0, 0.0], [np.sin(t), 0.0, np.cos(t)]])
        self.T_base_sonar = np.eye(4)
        self.T_base_sonar[:3, :3] = rot
        self.T_base_sonar[:3, 3] = position

    @classmethod
    def from_mounting(cls, horizontal_fov, vertical_fov, num_beams, num_bins, range_min, range_max, T_base_sensor):
        """Geometry from a Stonefish FLS mounting (the scene file's <origin>).

        A Stonefish FLS looks along its +Z, fans its beams towards +X and spans
        its vertical aperture along +Y. The sonar frame used here has x =
        boresight, y = beam direction, z = elevation: (x, y, z) = (Z, X, Y).
        Measured on the sim bag (tracks/cam-b.md 9.5), the rendered echoes fill
        exactly this fan, so the mounting is read, never typed.
        """
        geometry = cls(horizontal_fov, vertical_fov, num_beams, num_bins, range_min, range_max, 0.0)
        T = np.asarray(T_base_sensor, dtype=float)
        geometry.T_base_sonar = np.eye(4)
        geometry.T_base_sonar[:3, :3] = np.stack([T[:3, 2], T[:3, 0], T[:3, 1]], axis=1)
        geometry.T_base_sonar[:3, 3] = T[:3, 3]
        return geometry

    @property
    def depression_deg(self):
        """Boresight angle below the body x-y plane (FRD, z down)."""
        return float(np.degrees(np.arcsin(np.clip(self.T_base_sonar[2, 0], -1.0, 1.0))))

    def beam_stride(self, resolution, typical_range):
        """Beam subsampling that keeps neighbouring beams about one voxel apart at `typical_range`."""
        spacing = abs(self.bearings[1] - self.bearings[0]) * typical_range
        return max(1, int(np.floor(resolution / spacing)))


def pixel_evidence(image, echo, geometry, prior, resolution):
    """Evidence of every pixel (the value shared by all voxels on its arc).

    Returns:
        (num_bins, num_beams) array, rows as in the image.
    """
    p_reflect, unshadowed, _, alpha = _reflect_and_shadow(image, echo, geometry, prior, resolution)
    p = unshadowed * p_reflect * (prior / alpha)[:, None] + (1.0 - unshadowed) * prior
    p = np.clip(p, 1e-12, 1.0 - 1e-12)
    return logit(p) - logit(prior)


def _reflect_and_shadow(image, echo, geometry, prior, resolution):
    """Per pixel: P(A_k | I) under the uniform prior p0, S_k, the echo log-likelihood ratio; alpha_k per row."""
    arc_voxels = np.maximum(1.0, geometry.ranges * geometry.vertical_fov / resolution)
    alpha = -np.expm1(arc_voxels * np.log1p(-prior))               # 1 - (1 - p0)^N
    llr = echo.log_echo[image] - echo.log_noise[image]
    p_reflect = 1.0 / (1.0 + np.exp(-(logit(alpha)[:, None] + llr)))
    # Shadowing: the near end is the last row; S = product over strictly nearer rows.
    silent = (1.0 - p_reflect)[::-1]
    unshadowed = np.vstack([np.ones((1, silent.shape[1])), np.cumprod(silent, axis=0)[:-1]])[::-1]
    return p_reflect, unshadowed, llr, alpha


def image_evidence(image, T_world_base, echo, geometry, prior, resolution, beam_stride=1,
                   negligible=1e-3, prior_map=None):
    """Evidence samples of one FLS image.

    Args:
        image: (num_bins, num_beams) uint8.
        T_world_base: 4x4 body pose in the world frame.
        echo: fitted EchoModel.
        geometry: FlsGeometry.
        prior: voxel prior p0.
        resolution: voxel edge (m).
        beam_stride: use every n-th beam (`FlsGeometry.beam_stride`).
        negligible: pixels whose |evidence| is below this are not sampled —
            numerical pruning only; 1e-3 in log-odds moves no voxel across 0.5.
        prior_map: optional EvidenceGrid. When given, the arc voxels' current
            posteriors replace the uniform p0 in the arc model: an echo is
            shared among the arc voxels in proportion to how likely each is
            already occupied, and the evidence is measured against that
            posterior (sequential Bayes, "explaining away"). Fed with the
            integrated map, this is where the camera resolves the sonar's
            elevation ambiguity — the fusion step, with no weight to tune. The
            caller adds the result to the same grid.

    Returns:
        (points (M, 3), evidence (M,)) for `EvidenceGrid.add_frame`.
    """
    image = np.asarray(image)
    if image.shape != (geometry.num_bins, geometry.num_beams):
        raise ValueError(f"image shape {image.shape} != ({geometry.num_bins}, {geometry.num_beams})")
    ev = pixel_evidence(image, echo, geometry, prior, resolution)[:, ::beam_stride]
    bearings = geometry.bearings[::beam_stride]
    rows, cols = np.nonzero(np.abs(ev) >= negligible)
    if len(rows) == 0:
        return np.empty((0, 3)), np.empty(0)
    points, pix = _arc_samples(rows, cols, geometry, bearings, resolution, T_world_base)
    if prior_map is None:
        return points, ev[rows, cols][pix]
    # Arc model with the map's posteriors as the voxels' priors.
    _, unshadowed, llr, _ = _reflect_and_shadow(image, echo, geometry, prior, resolution)
    unshadowed, llr = unshadowed[:, ::beam_stride][rows, cols], llr[:, ::beam_stride][rows, cols]
    flat, inside = prior_map.index(points)
    q = np.full(len(points), prior)
    q[inside] = 1.0 / (1.0 + np.exp(-(logit(prior_map.prior) + prior_map.evidence.reshape(-1)[flat])))
    q = np.clip(q, 1e-9, 1.0 - 1e-9)
    # alpha per pixel over its distinct arc voxels (samples outside the grid count as their own voxel)
    key = np.where(inside, 0, -1 - np.arange(len(points)))
    key[inside] = flat
    # first sample of each distinct (pixel, voxel) pair; one int64 per pair sorts in the same
    # (pixel, voxel) order as a row-wise unique, and much faster
    span = prior_map.evidence.size + len(points)
    _, first = np.unique(pix.astype(np.int64) * span + (key + len(points)), return_index=True)
    log_none = np.bincount(pix[first], weights=np.log1p(-q[first]), minlength=len(rows))
    alpha = np.clip(-np.expm1(log_none), 1e-12, 1.0)
    p_reflect = 1.0 / (1.0 + np.exp(-(logit(np.clip(alpha, 1e-12, 1 - 1e-12)) + llr)))
    s, a = unshadowed[pix], (p_reflect / alpha)[pix]
    p = np.clip(s * a * q + (1.0 - s) * q, 1e-12, 1.0 - 1e-12)
    return points, logit(p) - logit(q)


def free_space_votes(image, T_world_base, echo, geometry, prior, resolution, grid, beam_stride=1,
                     negligible=1e-3):
    """One free-space vote per voxel from one FLS image, for a signed-distance map.

    The first return gives the range of the nearest reflector in a beam, not its
    elevation, so the image says one thing for sure about a voxel: its centre is
    water when nothing in that beam reflects at or nearer than the centre's
    range. That probability is S'_k = S_k (1 - P(A_k | I)) for the centre's
    pixel (range bin k, nearest beam), from the same echo mixture and shadow
    model as `image_evidence`. Behind the first return the beam is in shadow:
    unknown, not inside matter, so the sonar casts no inside votes (space
    carving: only the free space before the first return is used; Arnold &
    Wehbe, arXiv:2206.02840, sec. I).

    The vote is read at the voxel centre, projected into the image (as in
    KinectFusion). A voxel whose centre lies inside an object is never in front
    of the first return of any beam that sees it, so free votes cannot trim a
    partly filled top voxel the way arc samples falling into its water part did.

    Voxels visited: the arcs (`_arc_samples`) of pixels with S' >= `negligible`,
    every `beam_stride`-th beam; each visited centre is read back from the
    unstrided image. Votes lighter than `negligible` are not cast.

    Returns:
        (flat voxel indices, F = +1, w = S') for `SignedDistanceGrid.add_votes`.
    """
    image = np.asarray(image)
    if image.shape != (geometry.num_bins, geometry.num_beams):
        raise ValueError(f"image shape {image.shape} != ({geometry.num_bins}, {geometry.num_beams})")
    p_reflect, unshadowed, _, _ = _reflect_and_shadow(image, echo, geometry, prior, resolution)
    free = unshadowed * (1.0 - p_reflect)
    rows, cols = np.nonzero(free[:, ::beam_stride] >= negligible)
    if len(rows) == 0:
        return np.empty(0, np.int64), np.empty(0), np.empty(0)
    samples, _ = _arc_samples(rows, cols, geometry, geometry.bearings[::beam_stride], resolution, T_world_base)
    flat = np.unique(grid.index(samples)[0])
    T = np.asarray(T_world_base, dtype=float) @ geometry.T_base_sonar
    local = (grid.flat_centers(flat) - T[:3, 3]) @ T[:3, :3]
    rho = np.linalg.norm(local, axis=1)
    elevation = np.arcsin(np.clip(local[:, 2] / np.maximum(rho, 1e-12), -1.0, 1.0))
    bearing = np.arctan2(local[:, 1], local[:, 0])
    col = np.rint((bearing - geometry.bearings[0]) / (geometry.bearings[1] - geometry.bearings[0])).astype(np.int64)
    bin_width = (geometry.range_max - geometry.range_min) / geometry.num_bins
    row = np.rint((geometry.range_max - rho) / bin_width).astype(np.int64)
    ok = ((np.abs(elevation) <= geometry.vertical_fov / 2) & (col >= 0) & (col < geometry.num_beams)
          & (row >= 0) & (row < geometry.num_bins))
    weight = free[row[ok], col[ok]]
    cast = weight >= negligible
    return flat[ok][cast], np.ones(int(cast.sum())), weight[cast]


def _arc_samples(rows, cols, geometry, bearings, resolution, T_world_base):
    """World points across the vertical aperture of each pixel, half a voxel apart, and their pixel index."""
    r = geometry.ranges[rows]
    # Half-voxel elevation steps across the aperture.
    counts = np.maximum(2, np.ceil(2.0 * r * geometry.vertical_fov / resolution).astype(np.int64)) + 1
    pix = np.repeat(np.arange(len(rows)), counts)
    start = np.repeat(np.cumsum(counts) - counts, counts)
    frac = (np.arange(len(pix)) - start) / (counts[pix] - 1)            # 0..1 across the aperture
    elev = (frac - 0.5) * geometry.vertical_fov
    rr, br = r[pix], bearings[cols[pix]]
    local = np.stack([rr * np.cos(elev) * np.cos(br), rr * np.cos(elev) * np.sin(br), rr * np.sin(elev)], axis=1)
    T = np.asarray(T_world_base, dtype=float) @ geometry.T_base_sonar
    return local @ T[:3, :3].T + T[:3, 3], pix


def first_return_ranges(image, echo, geometry):
    """Range of the first return per beam, NaN if the beam is silent.

    A pixel counts as an echo when the fitted mixture says echo is the more
    probable class (Bayes decision with the EM weights) — used only to derive
    the prior p0, which must not depend on p0 itself.
    """
    reflect = echo.echo_class()[image]
    near_first = reflect[::-1]
    has = near_first.any(axis=0)
    idx = geometry.num_bins - 1 - np.argmax(near_first, axis=0)
    return np.where(has, geometry.ranges[idx], np.nan)
