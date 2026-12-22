# SPDX-FileCopyrightText: 2026 Seungmin Kim
#
# SPDX-License-Identifier: GPL-3.0-or-later
"""Column-height posterior map: sonar images as the main sensor, stereo rays as the aid.

Design: krit sdd/sonar_prob_map_design.md section 5 (fixed before any value of this model).

State. Every column c of the map grid (the 0.3 m (x, y) cells of `evidence_grid.VoxelGrid`) has one top depth h_c
(NED, down = +): below the top is solid, above it water (a height field, no overhang). h_c takes one of n_h values
h_m = z_lo + (m + 1/2) dh, dh = the sonar range-bin width, over the grid's z range, with a uniform prior. When the
deepest end z_hi is `depth_bound` (the sonar's reach), the deepest values mean "no top within reach": rays pass and
light no pixel, an empty column.

Sonar likelihood (generative, section 5.2). For a height field H each elevation ray (beam j, elevation phi) of an
FLS frame has a deterministic first hit R_jphi(H): walking the columns from the sensor, the first point where the
ray's depth reaches the column's top (the column's side wall if the ray enters below the top, its top face
otherwise). Pixel (row k, beam j) is predicted to echo, e_kj(H) = 1, when some phi has its first hit in bin k, and

    p(I_kj | H) = E(I_kj)                              if e_kj(H) = 1
                = (1 - rho) N(I_kj) + rho E(I_kj)      otherwise

with E, N the two classes of `sonar_ism.EchoModel` (no threshold) and rho the share of echoes the map does not
explain (fitted by EM on a converged map). With the elevation lobe on (`SonarData(lobe=True)`, registered in
docs/height_posterior_lobe_L1.md) a lit pixel whose c rays have lobe weights a_1 .. a_c (`elevation_lobe`, the
Stonefish FLS's sonarOutput.comp:80) has p(I | H) = a_bar E(I) + (1 - a_bar) [(1 - rho) N(I) + rho E(I)], a_bar their
mean: the chance that the attenuated echo shows at all; a_bar = 1 is the first line above, and the rays still stop
where they hit (shadowing unchanged). With `SonarData(lobe='L2')` (docs/height_posterior_lobe_L2.md) each ray's a_i is
replaced by q(a_i) = `seen_probability`: the chance that the echo, its intensity multiplied by a_i as Stonefish does,
still falls in the echo class, relative to the same echo at full weight. Row k holds the ranges (r_k - w, r_k], r_k = `FlsGeometry.ranges[k]`
(row 0 the far end), w the bin width: the first bin edge at or beyond the hit, the way an image of range bins
[range_min + i w, range_min + (i + 1) w) is laid out with row = num_bins - 1 - i.

Camera likelihood (section 5.3). A stereo ray with range r, deviation sigma and mismatch share eps has
p(r | H) = (1 - eps) N(r; R(H), sigma^2) + eps / R_max, R(H) its first hit cast from the camera's own origin.

Pixels and rays are used only where they cannot reach outside the modelled grid: every ray of a beam is followed
up to the far edge of the last range bin that all of the beam's elevation rays reach inside the grid, and only
the pixels up to that bin enter the likelihood; a camera ray is used when the point where it reaches the deepest
possible top lies inside the grid (it then always hits a column there). This depends on the geometry only, never
on H.

Column conditional. With the other columns fixed, a ray crossing column c over [t_a, t_b] (depths z_a, z_b) hits
c at t_a when h_c <= z_a, at the depth h_c inside c when z_a < h_c <= z_b (downward ray), and otherwise goes on to
its first hit without c. So the log likelihood of every value of h_c comes from the rays crossing c alone
(`HeightPosterior.column_terms`), exactly: the sonar part as the change of the lit pixels (a pixel echoes when at
least one ray hits its bin; with the lobe, the change of each pixel's ray count and lobe-weight sum), the camera part
as a sum over its rays.
"""
import math

import numpy as np

try:                            # compiled when numba is installed; the same functions run as plain Python otherwise
    from numba import njit
except ImportError:             # pragma: no cover
    def njit(*args, **kwargs):
        if args and callable(args[0]):
            return args[0]
        return lambda f: f

TWO_PI = 2.0 * np.pi
_KEY_SPAN = 8.0                 # > 2 pi: per-frame block of the (frame, azimuth) sort key
_EPS_T = 1e-9                   # metres: step past a column boundary when a march resumes there (numerical)
TIE_ATOL = 1e-8                 # nats: conditional values this close count as equal (summation order only)


def _wrap(a):
    return (a + np.pi) % TWO_PI - np.pi


# ----------------------------------------------------------------------------------------------- kernels
@njit(nogil=True)
def _march1(ox, oy, oz, dx, dy, dz, t0, t1, top, x0, y0, res, nx, ny):
    """First hit of one ray on the height field (see `march`): (t, column) or (inf, -1)."""
    px = ox + (t0 + _EPS_T) * dx
    py = oy + (t0 + _EPS_T) * dy
    ix = int(math.floor((px - x0) / res))
    iy = int(math.floor((py - y0) / res))
    sx = 1 if dx > 0 else -1
    sy = 1 if dy > 0 else -1
    if dx != 0.0:
        dtx = res / abs(dx)
        tmx = (x0 + (ix + (1 if sx > 0 else 0)) * res - ox) / dx
    else:
        dtx = np.inf
        tmx = np.inf
    if dy != 0.0:
        dty = res / abs(dy)
        tmy = (y0 + (iy + (1 if sy > 0 else 0)) * res - oy) / dy
    else:
        dty = np.inf
        tmy = np.inf
    ta = t0
    while True:
        if ix < 0 or ix >= nx or iy < 0 or iy >= ny:
            return np.inf, -1
        tb = min(tmx, tmy, t1)
        col = ix * ny + iy
        h = top[col]
        if ta < t1:
            if oz + ta * dz >= h:
                return ta, col
            if dz > 0 and oz + tb * dz >= h:
                return (h - oz) / dz, col
        if tb >= t1:
            return np.inf, -1
        if tmx < tmy:
            ix += sx
            ta = tmx
            tmx += dtx
        else:
            iy += sy
            ta = tmy
            tmy += dty


@njit(nogil=True)
def _march_many(frame, origins, dirs, t_end, top, x0, y0, res, nx, ny):
    n = len(frame)
    t = np.empty(n)
    col = np.empty(n, np.int64)
    for i in range(n):
        o = origins[frame[i]]
        t[i], col[i] = _march1(o[0], o[1], o[2], dirs[i, 0], dirs[i, 1], dirs[i, 2], 0.0, t_end[i], top,
                               x0, y0, res, nx, ny)
    return t, col


@njit(nogil=True)
def _visit_many(frame, origins, dirs, t_end, seen, x0, y0, res, nx, ny):
    """Mark every column a ray passes with positive length before t_end."""
    for i in range(len(frame)):
        o = origins[frame[i]]
        ox, oy = o[0], o[1]
        dx, dy = dirs[i, 0], dirs[i, 1]
        t1 = t_end[i]
        ix = int(math.floor((ox + _EPS_T * dx - x0) / res))
        iy = int(math.floor((oy + _EPS_T * dy - y0) / res))
        sx = 1 if dx > 0 else -1
        sy = 1 if dy > 0 else -1
        dtx = res / abs(dx) if dx != 0.0 else np.inf
        dty = res / abs(dy) if dy != 0.0 else np.inf
        tmx = (x0 + (ix + (1 if sx > 0 else 0)) * res - ox) / dx if dx != 0.0 else np.inf
        tmy = (y0 + (iy + (1 if sy > 0 else 0)) * res - oy) / dy if dy != 0.0 else np.inf
        ta = 0.0
        while ta < t1 and 0 <= ix < nx and 0 <= iy < ny:
            tb = min(tmx, tmy, t1)
            if tb > ta:
                seen[ix * ny + iy] = True
            if tmx < tmy:
                ix += sx
                ta = tmx
                tmx += dtx
            else:
                iy += sy
                ta = tmy
                tmy += dty


@njit(nogil=True)
def _visit_frames(frame, origins, dirs, t_end, seen, x0, y0, res, nx, ny):
    """seen[f, column] = True for every column a ray of frame f passes with positive length before t_end."""
    for i in range(len(frame)):
        f = frame[i]
        o = origins[f]
        ox, oy = o[0], o[1]
        dx, dy = dirs[i, 0], dirs[i, 1]
        t1 = t_end[i]
        ix = int(math.floor((ox + _EPS_T * dx - x0) / res))
        iy = int(math.floor((oy + _EPS_T * dy - y0) / res))
        sx = 1 if dx > 0 else -1
        sy = 1 if dy > 0 else -1
        dtx = res / abs(dx) if dx != 0.0 else np.inf
        dty = res / abs(dy) if dy != 0.0 else np.inf
        tmx = (x0 + (ix + (1 if sx > 0 else 0)) * res - ox) / dx if dx != 0.0 else np.inf
        tmy = (y0 + (iy + (1 if sy > 0 else 0)) * res - oy) / dy if dy != 0.0 else np.inf
        ta = 0.0
        while ta < t1 and 0 <= ix < nx and 0 <= iy < ny:
            if min(tmx, tmy, t1) > ta:
                seen[f, ix * ny + iy] = True
            if tmx < tmy:
                ix += sx
                ta = tmx
                tmx += dtx
            else:
                iy += sy
                ta = tmy
                tmy += dty


@njit(nogil=True)
def _wrap1(a):
    return a - TWO_PI * math.floor((a + math.pi) / TWO_PI)


@njit(nogil=True)
def _crossings_kernel(c, x0, y0, res, ny, origins, ref, reach, key_sorted, order, frame, dirs, t_end):
    """Rays crossing column c, grouped by frame in frame order: (rays, t_a, t_b)."""
    ix, iy = c // ny, c % ny
    cx0, cy0 = x0 + ix * res, y0 + iy * res
    cx1, cy1 = cx0 + res, cy0 + res
    ccx, ccy = cx0 + 0.5 * res, cy0 + 0.5 * res
    nf = origins.shape[0]
    starts = np.empty(2 * nf)
    ends = np.empty(2 * nf)
    nint = 0
    xs = (cx0, cx1, cx0, cx1)
    ys = (cy0, cy0, cy1, cy1)
    for f in range(nf):
        ox, oy = origins[f, 0], origins[f, 1]
        if math.hypot(ccx - ox, ccy - oy) > reach[f] + res:
            continue
        if cx0 <= ox < cx1 and cy0 <= oy < cy1:
            starts[nint] = f * _KEY_SPAN
            ends[nint] = (f + 1) * _KEY_SPAN
            nint += 1
            continue
        th0 = math.atan2(ccy - oy, ccx - ox)
        dmin, dmax = np.inf, -np.inf
        for k in range(4):
            dl = _wrap1(math.atan2(ys[k] - oy, xs[k] - ox) - th0)
            dmin = min(dmin, dl)
            dmax = max(dmax, dl)
        lo = _wrap1(th0 + dmin - ref[f])
        hi = _wrap1(th0 + dmax - ref[f])
        base = f * _KEY_SPAN + math.pi
        if lo <= hi:
            starts[nint] = base + lo
            ends[nint] = base + hi
            nint += 1
        else:
            starts[nint] = base + lo
            ends[nint] = base + math.pi
            nint += 1
            starts[nint] = f * _KEY_SPAN
            ends[nint] = base + hi
            nint += 1
    s_idx = np.searchsorted(key_sorted, starts[:nint], side='left')
    e_idx = np.searchsorted(key_sorted, ends[:nint], side='right')
    total = 0
    for i in range(nint):
        if e_idx[i] > s_idx[i]:
            total += e_idx[i] - s_idx[i]
    rays = np.empty(total, np.int64)
    ta = np.empty(total)
    tb = np.empty(total)
    n = 0
    for i in range(nint):
        for j in range(s_idx[i], e_idx[i]):
            r = order[j]
            o = origins[frame[r]]
            dx, dy = dirs[r, 0], dirs[r, 1]
            if dx != 0.0:
                a1, a2 = (cx0 - o[0]) / dx, (cx1 - o[0]) / dx
                txl, txh = min(a1, a2), max(a1, a2)
            elif cx0 <= o[0] < cx1:
                txl, txh = -np.inf, np.inf
            else:
                continue
            if dy != 0.0:
                a1, a2 = (cy0 - o[1]) / dy, (cy1 - o[1]) / dy
                tyl, tyh = min(a1, a2), max(a1, a2)
            elif cy0 <= o[1] < cy1:
                tyl, tyh = -np.inf, np.inf
            else:
                continue
            a = max(txl, tyl, 0.0)
            b = min(txh, tyh, t_end[r])
            if a < b:
                rays[n] = r
                ta[n] = a
                tb[n] = b
                n += 1
    return rays[:n], ta[:n], tb[:n]


@njit(nogil=True)
def _pieces_kernel(c, rays, ta, tb, hit_t, hit_col, frame, origins, dirs, t_end, top, x0, y0, res, nx, ny,
                   z_lo, dh, n_h):
    """Rays that reach c; their m_a, m_b and first hit without c (t, column)."""
    n = len(rays)
    keep = np.zeros(n, np.bool_)
    for i in range(n):
        r = rays[i]
        keep[i] = hit_col[r] == c or hit_t[r] > ta[i] + _EPS_T
    idx = np.nonzero(keep)[0]
    blocked = np.empty(n - len(idx), np.int64)          # the columns that stop the rays short of c
    j = 0
    for i in range(n):
        if not keep[i]:
            blocked[j] = hit_col[rays[i]]
            j += 1
    m = len(idx)
    r2 = rays[idx]
    ta2 = ta[idx]
    ma = np.empty(m, np.int64)
    mb = np.empty(m, np.int64)
    rt = np.empty(m)
    rc = np.empty(m, np.int64)
    for k in range(m):
        i = idx[k]
        r = rays[i]
        o = origins[frame[r]]
        dz = dirs[r, 2]
        za = o[2] + ta[i] * dz
        zb = o[2] + tb[i] * dz
        a = int(math.floor((za - z_lo) / dh - 0.5)) + 1
        a = min(max(a, 0), n_h)
        b = int(math.floor((zb - z_lo) / dh - 0.5)) + 1
        b = min(max(b, 0), n_h)
        ma[k] = a
        mb[k] = max(b, a) if dz > 0 else a
        if hit_col[r] == c:
            rt[k], rc[k] = _march1(o[0], o[1], o[2], dirs[r, 0], dirs[r, 1], dz, tb[i], t_end[r], top,
                                   x0, y0, res, nx, ny)
        else:
            rt[k], rc[k] = hit_t[r], hit_col[r]
    return r2, ta2, ma, mb, rt, rc, blocked


@njit(nogil=True)
def _pixel1(f, s, t, kmin, K, B, rmax, w):
    if not np.isfinite(t):
        return -1
    row = math.floor((rmax - t) / w)
    if row < kmin[f, s] or row > K - 1:
        return -1
    return (f * K + int(row)) * B + s


@njit(nogil=True)
def _pixel_gain(c, wsum, dl):
    """log p(I | lit by c rays of lobe-weight sum wsum) - log p(I | unlit), dl = L1 - L0 of the pixel.

    0 when unlit; dl when the mean weight is 1 (the model without the lobe, bit for bit); else
    log(a_bar e^dl + 1 - a_bar) (module docstring)."""
    if c <= 0 or dl == 0.0:
        return 0.0
    a = wsum / c
    if a >= 1.0:
        return dl
    if a <= 0.0:
        return 0.0
    x = math.log(a) + dl
    y = math.log1p(-a)
    if x > y:
        return x + math.log1p(math.exp(y - x))
    return y + math.log1p(math.exp(x - y))


def pixel_gain(count, wsum, dl):
    """`_pixel_gain` over arrays."""
    count, wsum, dl = np.asarray(count), np.asarray(wsum, dtype=float), np.asarray(dl, dtype=float)
    lit = count > 0
    a = np.where(lit, wsum / np.maximum(count, 1), 0.0)
    out = np.zeros(np.shape(dl))
    full = lit & (a >= 1.0) & (dl != 0.0)
    out[full] = dl[full]
    part = lit & (a > 0.0) & (a < 1.0) & (dl != 0.0)
    if part.any():
        ap = a[part]
        out[part] = np.logaddexp(np.log(ap) + dl[part], np.log1p(-ap))
    return out


@njit(nogil=True)
def _local(p, scratch, P, cnt, wl, count, wsum, npp):
    """Local index of pixel p in the group (registered on first sight with its present count and weight sum)."""
    l = scratch[p]
    if l < 0:
        l = npp
        scratch[p] = l
        P[l] = p
        cnt[l] = count[p]
        wl[l] = wsum[p]
        npp += 1
    return l, npp


@njit(nogil=True)
def _sonar_cond_kernel(r2, ta2, ma, mb, rt, hit_pix, count, wsum, weight, dL, frame, beam, origins, dirs, kmin, K, B,
                       rmax, w, z_lo, dh, n_h, scratch):
    """Sonar log likelihood of every height value of the column, total and per frame (rays grouped by frame).

    count, wsum: per pixel the number of rays whose first hit is there and their lobe-weight sum; weight: per ray.
    scratch: int64 (number of pixels) array, -1 everywhere on entry; restored to -1 on return.
    """
    n = len(r2)
    ll = np.zeros(n_h)
    ng = 0
    maxpx = 0
    acc = 0
    for i in range(n):
        if i == 0 or frame[r2[i]] != frame[r2[i - 1]]:
            ng += 1
            acc = 0
        acc += 3 + (mb[i] - ma[i])
        maxpx = max(maxpx, acc)
    rows = np.zeros((ng, n_h))
    gframe = np.empty(ng, np.int64)
    P = np.empty(maxpx, np.int64)
    cnt = np.empty(maxpx, np.int64)
    wl = np.empty(maxpx)
    em = np.empty(2 * maxpx, np.int64)
    ed = np.empty(2 * maxpx, np.int64)
    ew = np.empty(2 * maxpx)
    el = np.empty(2 * maxpx, np.int64)
    sl = np.empty(2 * maxpx, np.int64)
    nev = np.empty(n_h + 2, np.int64)
    fill = np.empty(n_h + 2, np.int64)
    g = -1
    i0 = 0
    while i0 < n:
        f = frame[r2[i0]]
        i1 = i0
        while i1 < n and frame[r2[i1]] == f:
            i1 += 1
        g += 1
        gframe[g] = f
        npp = 0
        ne = 0
        oz = origins[f, 2]
        for i in range(i0, i1):
            r = r2[i]
            s = beam[r]
            wr = weight[r]
            op = hit_pix[r]
            if op >= 0:                                        # the ray's present contribution leaves the base
                l, npp = _local(op, scratch, P, cnt, wl, count, wsum, npp)
                cnt[l] -= 1
                wl[l] -= wr
            pa = _pixel1(f, s, ta2[i], kmin, K, B, rmax, w)
            if pa >= 0 and ma[i] > 0:
                l, npp = _local(pa, scratch, P, cnt, wl, count, wsum, npp)
                em[ne], ed[ne], ew[ne], el[ne] = 0, 1, wr, l
                em[ne + 1], ed[ne + 1], ew[ne + 1], el[ne + 1] = ma[i], -1, -wr, l
                ne += 2
            dz = dirs[r, 2]
            for mm in range(ma[i], mb[i]):
                pm = _pixel1(f, s, (z_lo + (mm + 0.5) * dh - oz) / dz, kmin, K, B, rmax, w)
                if pm >= 0:
                    l, npp = _local(pm, scratch, P, cnt, wl, count, wsum, npp)
                    em[ne], ed[ne], ew[ne], el[ne] = mm, 1, wr, l
                    em[ne + 1], ed[ne + 1], ew[ne + 1], el[ne + 1] = mm + 1, -1, -wr, l
                    ne += 2
            pr = _pixel1(f, s, rt[i], kmin, K, B, rmax, w)
            if pr >= 0 and mb[i] < n_h:
                l, npp = _local(pr, scratch, P, cnt, wl, count, wsum, npp)
                em[ne], ed[ne], ew[ne], el[ne] = mb[i], 1, wr, l
                em[ne + 1], ed[ne + 1], ew[ne + 1], el[ne + 1] = n_h, -1, -wr, l
                ne += 2
        nev[:] = 0
        for e in range(ne):
            nev[em[e] + 1] += 1
        for mm in range(n_h + 1):
            nev[mm + 1] += nev[mm]
        fill[:] = nev
        for e in range(ne):
            sl[fill[em[e]]] = e
            fill[em[e]] += 1
        S = 0.0
        for l in range(npp):
            if cnt[l] > 0:
                S += _pixel_gain(cnt[l], wl[l], dL[P[l]])
        for mm in range(n_h):
            for q in range(nev[mm], nev[mm + 1]):
                e = sl[q]
                l = el[e]
                g0 = _pixel_gain(cnt[l], wl[l], dL[P[l]])
                cnt[l] += ed[e]
                wl[l] += ew[e]
                g1 = _pixel_gain(cnt[l], wl[l], dL[P[l]])
                if g1 != g0:
                    S += g1 - g0
            rows[g, mm] = S
            ll[mm] += S
        for l in range(npp):
            scratch[P[l]] = -1
        i0 = i1
    return ll, rows, gframe


@njit(nogil=True)
def _sonar_apply_kernel(c, m_new, r2, ta2, ma, mb, rt, rc, hit_t, hit_col, hit_pix, count, wsum, weight, frame, beam,
                        origins, dirs, kmin, K, B, rmax, w, z_lo, dh):
    """Move the rays crossing c to their hits under h_c = m_new (pixel counts and lobe-weight sums with them);
    returns the rays whose hit moved and their old / new range and pixel."""
    n = len(r2)
    ch = np.empty(n, np.int64)
    t_old = np.empty(n)
    t_new = np.empty(n)
    p_old = np.empty(n, np.int64)
    p_new = np.empty(n, np.int64)
    k = 0
    for i in range(n):
        r = r2[i]
        f = frame[r]
        if m_new < ma[i]:
            t, col = ta2[i], c
        elif m_new < mb[i]:
            t, col = (z_lo + (m_new + 0.5) * dh - origins[f, 2]) / dirs[r, 2], c
        else:
            t, col = rt[i], rc[i]
        p = _pixel1(f, beam[r], t, kmin, K, B, rmax, w)
        op = hit_pix[r]
        if t != hit_t[r] or col != hit_col[r]:
            ch[k], t_old[k], t_new[k], p_old[k], p_new[k] = r, hit_t[r], t, op, p
            k += 1
        if op >= 0:
            count[op] -= 1
            wsum[op] -= weight[r]
            if count[op] == 0:
                wsum[op] = 0.0                     # no rounding residue on an empty pixel
        if p >= 0:
            count[p] += 1
            wsum[p] += weight[r]
        hit_t[r], hit_col[r], hit_pix[r] = t, col, p
    return ch[:k], t_old[:k], t_new[:k], p_old[:k], p_new[:k]


@njit(nogil=True)
def _mark_rays(rays, t_old, t_new, frame, origins, dirs, t_end, margin, dirty, x0, y0, res, nx, ny):
    """Mark the columns a ray passes up to the farther of its old and new hits (+ margin)."""
    for k in range(len(rays)):
        r = rays[k]
        a, b = t_old[k], t_new[k]
        if np.isfinite(a) and np.isfinite(b):
            t1 = max(a, b) + margin
        else:
            t1 = t_end[r]
        t1 = min(t1, t_end[r])
        o = origins[frame[r]]
        ox, oy = o[0], o[1]
        dx, dy = dirs[r, 0], dirs[r, 1]
        ix = int(math.floor((ox + _EPS_T * dx - x0) / res))
        iy = int(math.floor((oy + _EPS_T * dy - y0) / res))
        sx = 1 if dx > 0 else -1
        sy = 1 if dy > 0 else -1
        dtx = res / abs(dx) if dx != 0.0 else np.inf
        dty = res / abs(dy) if dy != 0.0 else np.inf
        tmx = (x0 + (ix + (1 if sx > 0 else 0)) * res - ox) / dx if dx != 0.0 else np.inf
        tmy = (y0 + (iy + (1 if sy > 0 else 0)) * res - oy) / dy if dy != 0.0 else np.inf
        ta = 0.0
        while ta < t1 and 0 <= ix < nx and 0 <= iy < ny:
            dirty[ix * ny + iy] = True
            if tmx < tmy:
                ix += sx
                ta = tmx
                tmx += dtx
            else:
                iy += sy
                ta = tmy
                tmy += dty


@njit(nogil=True)
def _mark_pixels(pixels, n_phi, K, B, rmax, w, frame, origins, dirs, t_end, hit_t, hit_col, hit_pix, dirty,
                 x0, y0, res, nx, ny):
    """Mark every column whose conditional uses the count of one of these pixels. For each elevation ray of the
    pixel's beam: (i) the columns (and 8 neighbours) where the ray is at the pixel's range (a wall or top there lights
    it), (ii) if the ray now lights the pixel, the columns it passes up to its hit (blocking it darkens it), (iii) if
    the ray now stops nearer, its hit column (lowering that lets the ray go on towards the pixel)."""
    one = np.empty(1, np.int64)
    a1 = np.empty(1)
    for k in range(len(pixels)):
        p = pixels[k]
        if p < 0:
            continue
        f = p // (K * B)
        row = (p // B) % K
        s = p % B
        t = rmax - row * w - 0.5 * w
        o = origins[f]
        base = (f * B + s) * n_phi
        for i in range(n_phi):
            r = base + i
            ix = int(math.floor((o[0] + t * dirs[r, 0] - x0) / res))
            iy = int(math.floor((o[1] + t * dirs[r, 1] - y0) / res))
            for ddx in range(-1, 2):
                for ddy in range(-1, 2):
                    jx, jy = ix + ddx, iy + ddy
                    if 0 <= jx < nx and 0 <= jy < ny:
                        dirty[jx * ny + jy] = True
            if hit_pix[r] == p:
                one[0] = r
                a1[0] = hit_t[r]
                _mark_rays(one, a1, a1, frame, origins, dirs, t_end, w, dirty, x0, y0, res, nx, ny)
            elif hit_t[r] < t and hit_col[r] >= 0:
                dirty[hit_col[r]] = True


@njit(nogil=True)
def _cam_apply_kernel(c, m_new, r2, ta2, ma, mb, rt, rc, hit_t, hit_col, frame, origins, dirs, z_lo, dh):
    n = len(r2)
    ch = np.empty(n, np.int64)
    t_old = np.empty(n)
    t_new = np.empty(n)
    k = 0
    for i in range(n):
        r = r2[i]
        if m_new < ma[i]:
            t, col = ta2[i], c
        elif m_new < mb[i]:
            t, col = (z_lo + (m_new + 0.5) * dh - origins[frame[r], 2]) / dirs[r, 2], c
        else:
            t, col = rt[i], rc[i]
        if t != hit_t[r] or col != hit_col[r]:
            ch[k], t_old[k], t_new[k] = r, hit_t[r], t
            k += 1
        hit_t[r], hit_col[r] = t, col
    return ch[:k], t_old[:k], t_new[:k]



@njit(nogil=True)
def _cam_ll1(r, s, e, R, rmax, off):
    if off:
        return 0.0
    lu = math.log(e / rmax)
    if not np.isfinite(R):
        return lu
    z = (r - R) / s
    lg = math.log1p(-e) - 0.5 * z * z - math.log(s * math.sqrt(TWO_PI))
    m = max(lg, lu)
    return m + math.log(math.exp(lg - m) + math.exp(lu - m))


@njit(nogil=True)
def _cam_cond_kernel(r2, ta2, ma, mb, rt, frame, origins, dirs, rng, sig, eps, rmax, off, z_lo, dh, n_h):
    n = len(r2)
    ng = 0
    for i in range(n):
        if i == 0 or frame[r2[i]] != frame[r2[i - 1]]:
            ng += 1
    D = np.zeros((ng, n_h + 1))
    gframe = np.empty(ng, np.int64)
    g = -1
    for i in range(n):
        r = r2[i]
        f = frame[r]
        if i == 0 or f != frame[r2[i - 1]]:
            g += 1
            gframe[g] = f
        la = _cam_ll1(rng[r], sig[r], eps[r], ta2[i], rmax, off)
        lr = _cam_ll1(rng[r], sig[r], eps[r], rt[i], rmax, off)
        D[g, 0] += la
        D[g, ma[i]] -= la
        D[g, mb[i]] += lr
        D[g, n_h] -= lr
        oz, dz = origins[f, 2], dirs[r, 2]
        for mm in range(ma[i], mb[i]):
            lm = _cam_ll1(rng[r], sig[r], eps[r], (z_lo + (mm + 0.5) * dh - oz) / dz, rmax, off)
            D[g, mm] += lm
            D[g, mm + 1] -= lm
    rows = np.zeros((ng, n_h))
    for gg in range(ng):
        acc = 0.0
        for mm in range(n_h):
            acc += D[gg, mm]
            rows[gg, mm] = acc
    ll = np.zeros(n_h)
    for gg in range(ng):
        for mm in range(n_h):
            ll[mm] += rows[gg, mm]
    return ll, rows, gframe


def height_step(geometry):
    """Height step dh = w sin(psi_min) (report sdd/sonar_prob_map_report.md 1.2, re-registered 12-19 15:2x).

    A top face at depth h is hit at range t = (h - z_sonar) / sin(psi) along a ray of depression psi, so one step
    dh moves the hit by dh / sin(psi); with psi_min = the boresight depression minus half the vertical aperture
    (the shallowest depression in the fan's central plane) one step moves no hit there by more than one range bin w.
    """
    w = (geometry.range_max - geometry.range_min) / geometry.num_bins
    psi_min = np.radians(geometry.depression_deg) - geometry.vertical_fov / 2
    return float(w * np.sin(psi_min))


def depth_bound(geometry, sonar_depths):
    """Deepest top depth z_hi of the height grid, from the sonar's reach (no hand-set world depth).

        z_hi = max(sonar depth) + range_max * sin(depression + vertical_fov / 2)

    Registered before results: krit sdd/sonar_prob_map_lobe_report.md 7.1 (ga), lead PLAN 12-20 10:4x (operator: a beam
    that receives no reflection is empty space). The steepest elevation ray of the fan (boresight depression plus half
    the vertical aperture, body level) from the deepest sonar position reaches depth z_hi at range_max; a top deeper
    than z_hi is hit by no such ray within range_max. So the deepest height values of the uniform prior stand for "no
    top within the sonar's reach in this column": rays pass and light no pixel, an empty column. No new state and no
    new prior constant; it replaces the box top 13 m (`--upper 45 45 13`, camera_sonar_map.py:708-709) that knew the
    evaluation world's depth (audit_fixes_7_11_12_report.md section 2 row 2).
    Two known edges of "no pixel" (as registered, not changed here): (1) the deepest value's centre h_{n_h - 1} lies
    within dh / 2 of z_hi (`HeightGrid` rounds n_h up); when it is above z_hi, only the exact aperture-edge ray of the
    deepest frame reaches it, in the last range bin, and that ray's lobe weight is 0 (`elevation_lobe`), the next ray
    (20 / 199 deg in) staying 5 cm shallower; (2) the formula takes the body level: a body pitched or rolled towards
    the fan reaches deeper than z_hi at the far end of the range.

    Inputs are the sonar specification and the depth only: range_max 40 m, depression 30 deg (the mounting,
    T_base_sonar), vertical aperture 20 deg (scene file <specs>), and the sonar origins' depth of the poses the map is
    built on (pressure depth for slam / dr poses, `camera_sonar_map.PoseSource`).

    Args:
        geometry: sonar_ism.FlsGeometry (range_max, vertical_fov, depression_deg from T_base_sonar).
        sonar_depths: depths (NED z, down +) of the sonar origins of the frames used.
    """
    psi_max = np.radians(geometry.depression_deg) + geometry.vertical_fov / 2
    return float(np.max(np.asarray(sonar_depths, dtype=float)) + geometry.range_max * np.sin(psi_max))


def _smoothstep(e0, e1, x):
    """GLSL smoothstep: t = clamp((x - e0) / (e1 - e0), 0, 1); t^2 (3 - 2 t)."""
    t = np.clip((np.asarray(x, dtype=float) - e0) / (e1 - e0), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def elevation_lobe(phi, vertical_fov, num_bins):
    """Elevation lobe weight of an FLS ray at elevation phi (rad), as the Stonefish FLS renders it.

    Source (the simulator that drew the recordings): Library/shaders/sonarOutput.comp:78-80,
        factor = i / (N_BEAM_SAMPLES - 1),  weight = smoothstep(0, 0.2, factor) * (1 - smoothstep(0.8, 1, factor)),
    N_BEAM_SAMPLES = min(ceil(vertical_fov_deg * num_bins * 0.1), 2048) (src/graphics/OpenGLFLS.cpp:52), the vertical
    samples being the rows of a perspective view of field vertical_fov (OpenGLFLS.cpp:101, 243-244): sample i looks
    at tan(phi) = ((i + 0.5) / N * 2 - 1) tan(vertical_fov / 2) (view centre column). So i(phi) = (N (u + 1) - 1) / 2,
    u = tan(phi) / tan(vertical_fov / 2). Symmetric in phi: the sign convention of the elevation axis does not matter.
    Registered: docs/height_posterior_lobe_L1.md.

    Args:
        phi: elevation(s) in rad, |phi| <= vertical_fov / 2.
        vertical_fov: rad.
        num_bins: range bins of the image (sets N_BEAM_SAMPLES).
    """
    # OpenGLFLS.cpp:52 in its own float32 arithmetic: ceilf(fov_deg * (GLfloat)bins * 0.1f) (20 deg, 500 bins -> 1000)
    n = min(int(np.ceil(np.float32(np.degrees(vertical_fov)) * np.float32(num_bins) * np.float32(0.1))), 2048)
    u = np.tan(np.asarray(phi, dtype=float)) / np.tan(vertical_fov / 2)
    f = np.clip((n * (u + 1.0) - 1.0) / 2.0 / (n - 1), 0.0, 1.0)
    return _smoothstep(0.0, 0.2, f) * (1.0 - _smoothstep(0.8, 1.0, f))


def seen_probability(a, echo):
    """L2 ray weight: the chance that an echo whose intensity is multiplied by the lobe weight a still falls in the
    echo class, relative to the same echo at full weight,

        q(a) = P(level(a X) in C) / P(level(X) in C),    q(1) = 1 exactly, q(0) = 0,

    X the fitted echo intensity (`EchoModel.scaled_echo_pmf`), C the fitted mixture's echo-class levels
    (`EchoModel.echo_class`, the Bayes decision of `first_return_ranges`). No new constant.
    Registered: docs/height_posterior_lobe_L2.md.

    Args:
        a: lobe weight(s) in [0, 1].
        echo: sonar_ism.EchoModel.
    """
    a = np.asarray(a, dtype=float)
    cls = echo.echo_class()
    full = echo.scaled_echo_pmf(1.0)[cls].sum()
    q = np.zeros(a.shape)
    for idx, v in np.ndenumerate(a):
        if v > 0.0:
            q[idx] = echo.scaled_echo_pmf(v)[cls].sum() / full
    return q


class HeightGrid:
    """Columns of a VoxelGrid and the top-depth values.

    Columns are numbered C-order over (nx, ny), as `np.ravel_multi_index` on the voxel grid's first two axes.
    """

    def __init__(self, key_min, shape, resolution, z_lo, z_hi, dh):
        self.key_min = np.asarray(key_min, dtype=np.int64)[:2]
        self.shape = (int(shape[0]), int(shape[1]))
        self.resolution = float(resolution)
        self.z_lo, self.dh = float(z_lo), float(dh)
        self.n_h = int(np.ceil((float(z_hi) - self.z_lo) / self.dh - 1e-9))
        self.x0 = self.key_min[0] * self.resolution
        self.y0 = self.key_min[1] * self.resolution
        self.n_cols = self.shape[0] * self.shape[1]

    @classmethod
    def from_voxel_grid(cls, grid, dh, z_hi=None):
        """Same columns as `grid`; tops from z_lo = key_min_z * res down to z_hi: the grid's box top
        (key_min_z + nz) * res, or the given z_hi (`depth_bound`)."""
        z_lo = grid.key_min[2] * grid.resolution
        if z_hi is None:
            z_hi = (grid.key_min[2] + grid.shape[2]) * grid.resolution
        return cls(grid.key_min, grid.shape, grid.resolution, z_lo, z_hi, dh)

    @property
    def h(self):
        """Top depth of every height value (bin centres)."""
        return self.z_lo + (np.arange(self.n_h) + 0.5) * self.dh

    @property
    def z_hi(self):
        return self.z_lo + self.n_h * self.dh

    def m_of(self, depth):
        """Height value whose bin holds `depth` (clipped to the range)."""
        return np.clip(np.floor((np.asarray(depth, dtype=float) - self.z_lo) / self.dh), 0, self.n_h - 1).astype(np.int64)

    def column_of(self, x, y):
        ix = np.floor((np.asarray(x, dtype=float) - self.x0) / self.resolution).astype(np.int64)
        iy = np.floor((np.asarray(y, dtype=float) - self.y0) / self.resolution).astype(np.int64)
        inside = (ix >= 0) & (ix < self.shape[0]) & (iy >= 0) & (iy < self.shape[1])
        return np.where(inside, ix * self.shape[1] + iy, -1), inside

    def column_centers(self):
        """(x, y) of every column centre, flat (n_cols,) each."""
        ix, iy = np.divmod(np.arange(self.n_cols), self.shape[1])
        return self.x0 + (ix + 0.5) * self.resolution, self.y0 + (iy + 0.5) * self.resolution

    def box_exit(self, o, d):
        """Distance at which rays o + t d leave the grid's (x, y) box (o inside)."""
        d = np.asarray(d, dtype=float)
        o = np.broadcast_to(np.asarray(o, dtype=float), d.shape)
        lo = np.array([self.x0, self.y0])
        hi = lo + np.array(self.shape) * self.resolution
        with np.errstate(divide='ignore', invalid='ignore'):
            t1 = (lo - o[:, :2]) / d[:, :2]
            t2 = (hi - o[:, :2]) / d[:, :2]
        far = np.where(d[:, :2] == 0.0, np.inf, np.maximum(t1, t2))
        return far.min(axis=1)


def march(grid, top, o, d, t0, t1):
    """First hit of rays o + t d, t in [t0, t1), on the height field `top` (top depth per column).

    Amanatides & Woo traversal over the (x, y) columns. Inside a column entered at t_a and left at t_b the ray hits
    at t_a when its depth there is at or below the top, else at the depth of the top when that lies before t_b.

    Returns:
        (t_hit (N,), column (N,)): inf / -1 where nothing is hit before t1.
    """
    d = np.ascontiguousarray(d, dtype=float).reshape(-1, 3)
    n = len(d)
    o = np.ascontiguousarray(np.broadcast_to(np.asarray(o, dtype=float), (n, 3)))
    t0 = np.broadcast_to(np.asarray(t0, dtype=float), (n,))
    t1 = np.broadcast_to(np.asarray(t1, dtype=float), (n,))
    return _march_rays(o, d, np.ascontiguousarray(t0), np.ascontiguousarray(t1), np.asarray(top, dtype=float),
                       grid.x0, grid.y0, grid.resolution, grid.shape[0], grid.shape[1])


@njit(nogil=True)
def _march_rays(o, d, t0, t1, top, x0, y0, res, nx, ny):
    n = len(d)
    t = np.empty(n)
    col = np.empty(n, np.int64)
    for i in range(n):
        t[i], col[i] = _march1(o[i, 0], o[i, 1], o[i, 2], d[i, 0], d[i, 1], d[i, 2], t0[i], t1[i], top,
                               x0, y0, res, nx, ny)
    return t, col




class RaySet:
    """Rays of one sensor over many frames, sorted by (frame, azimuth) for the column-crossing search."""

    def __init__(self, frame, origins, dirs, t_end):
        self.frame = np.asarray(frame, dtype=np.int64)
        self.origins = np.asarray(origins, dtype=float)              # (F, 3)
        self.dirs = np.ascontiguousarray(dirs, dtype=float)          # (N, 3), unit
        self.t_end = np.asarray(t_end, dtype=float)
        n_f = len(self.origins)
        az = np.arctan2(self.dirs[:, 1], self.dirs[:, 0])
        # reference azimuth of each frame: the circular mean of its rays (a sensor sees well under pi either side)
        ref = np.zeros(n_f)
        if len(az):
            s = np.bincount(self.frame, weights=np.sin(az), minlength=n_f)
            c = np.bincount(self.frame, weights=np.cos(az), minlength=n_f)
            ref = np.arctan2(s, c)
        self.ref = ref
        key = self.frame * _KEY_SPAN + (_wrap(az - ref[self.frame]) + np.pi)
        self.order = np.argsort(key, kind='stable')
        self.key_sorted = key[self.order]
        # horizontal reach of each frame (to skip frames that cannot reach a column)
        hor = self.t_end * np.hypot(self.dirs[:, 0], self.dirs[:, 1])
        self.reach = np.zeros(n_f)
        if len(hor):
            np.maximum.at(self.reach, self.frame, hor)

    def __len__(self):
        return len(self.dirs)

class SonarData:
    """FLS frames as elevation rays and pixel log likelihoods.

    Args:
        grid: HeightGrid.
        geometry: sonar_ism.FlsGeometry.
        poses: (F, 4, 4) body poses (world NED).
        images: (F, num_bins, num_beams) uint8.
        echo: sonar_ism.EchoModel.
        beam_stride: every n-th beam (`FlsGeometry.beam_stride`).
        n_phi: elevation rays per beam, spread evenly over the vertical aperture, both ends included.
        times: (F,) seconds.
        rho: share of echoes the map does not explain.
        lobe: True or 'L1': weight each elevation ray by `elevation_lobe` (docs/height_posterior_lobe_L1.md);
            'L2': by `seen_probability` of its `elevation_lobe` (docs/height_posterior_lobe_L2.md); False or None:
            every ray weight 1, the model without the lobe bit for bit.
    """

    def __init__(self, grid, geometry, poses, images, echo, beam_stride, n_phi, times, rho, lobe=False):
        self.grid, self.geometry, self.echo = grid, geometry, echo
        if isinstance(lobe, str):
            if lobe not in ('L1', 'L2'):
                raise ValueError(f'lobe must be False, True, "L1" or "L2", not {lobe!r}')
            self.lobe_mode = lobe
        else:
            self.lobe_mode = 'L1' if (lobe is not None and bool(lobe)) else None
        self.lobe = self.lobe_mode is not None
        self.times = np.asarray(times, dtype=float)
        self.beams = np.arange(0, geometry.num_beams, beam_stride)
        self.B, self.K = len(self.beams), geometry.num_bins
        self.w = (geometry.range_max - geometry.range_min) / geometry.num_bins
        self.range_max = geometry.range_max
        n_f = len(poses)
        phi = np.linspace(-geometry.vertical_fov / 2, geometry.vertical_fov / 2, n_phi)
        br = geometry.bearings[self.beams]
        local = np.stack([np.cos(phi)[None, :] * np.cos(br)[:, None], np.cos(phi)[None, :] * np.sin(br)[:, None],
                          np.broadcast_to(np.sin(phi)[None, :], (self.B, n_phi))], -1).reshape(-1, 3)
        self.n_phi = n_phi
        origins, dirs, frame, beam, t_end, kmin = [], [], [], [], [], []
        for f, T_wb in enumerate(poses):
            T = np.asarray(T_wb, dtype=float) @ geometry.T_base_sonar
            dw = local @ T[:3, :3].T
            exit_t = grid.box_exit(T[:3, 3], dw).reshape(self.B, n_phi).min(axis=1)
            exit_t = np.minimum(exit_t, geometry.range_max)
            # far edge r_k of the last bin all rays of the beam reach inside the grid: r_k <= exit
            km = np.ceil((geometry.range_max - exit_t) / self.w - 1e-9).astype(np.int64)
            km = np.clip(km, 0, self.K)
            origins.append(T[:3, 3])
            dirs.append(dw)
            frame.append(np.full(len(dw), f))
            beam.append(np.repeat(np.arange(self.B), n_phi))
            t_end.append(np.repeat(geometry.range_max - km * self.w, n_phi))
            kmin.append(km)
        self.kmin = np.array(kmin).reshape(n_f, self.B)
        self.rays = RaySet(np.concatenate(frame) if n_f else np.empty(0, np.int64), np.array(origins).reshape(n_f, 3),
                           np.concatenate(dirs) if n_f else np.empty((0, 3)),
                           np.concatenate(t_end) if n_f else np.empty(0))
        self.beam = np.concatenate(beam) if n_f else np.empty(0, np.int64)
        # per ray weight (rays of a frame: beam-major, elevation fastest, as `local`): L1 the lobe weight a(phi),
        # L2 the chance q(a(phi)) that the attenuated echo is still in the echo class
        if self.lobe_mode is None:
            w_phi = np.ones(n_phi)
        else:
            w_phi = elevation_lobe(phi, geometry.vertical_fov, geometry.num_bins)
            if self.lobe_mode == 'L2':
                w_phi = seen_probability(w_phi, echo)
        self.phi_weight = w_phi
        self.weight = np.tile(w_phi, self.B * n_f).astype(float)
        self.images = np.asarray(images)[:, :, self.beams] if n_f else np.empty((0, self.K, self.B), np.uint8)
        valid = np.arange(self.K)[None, :, None] >= self.kmin[:, None, :]
        self.valid = valid.reshape(-1) if n_f else np.empty(0, bool)
        self.set_rho(rho)

    def set_rho(self, rho):
        self.rho = float(rho)
        I = self.images.reshape(-1)
        le, ln = self.echo.log_echo[I], self.echo.log_noise[I]
        l0 = np.logaddexp(np.log1p(-self.rho) + ln, np.log(self.rho) + le) if self.rho > 0 else ln
        self.L1 = np.where(self.valid, le, 0.0)
        self.L0 = np.where(self.valid, l0, 0.0)
        self.dL = self.L1 - self.L0

    def pixel(self, rays, t):
        """Pixel index of a hit at range t on each ray (-1: no hit, or outside the pixels used)."""
        f = self.rays.frame[rays]
        s = self.beam[rays]
        with np.errstate(invalid='ignore'):
            row = np.floor((self.range_max - t) / self.w)
        ok = np.isfinite(row) & (row >= self.kmin[f, s]) & (row <= self.K - 1)
        row = np.where(ok, row, 0).astype(np.int64)
        return np.where(ok, (f * self.K + row) * self.B + s, -1)

    def frame_of_pixel(self, pix):
        return pix // (self.K * self.B)


class CameraData:
    """Stereo rays as world rays with their range model.

    Args:
        grid: HeightGrid.
        frames: list of dicts with 'origin' (3,), 'dirs' (N, 3) world unit, 'ranges', 'sigmas', 'eps'.
        max_range: R of the mismatch law.
        times: (F,) seconds.
    """

    def __init__(self, grid, frames, max_range, times, off=False):
        self.grid, self.max_range, self.off = grid, float(max_range), bool(off)
        self.times = np.asarray(times, dtype=float)
        origins, dirs, frame, t_end, r, sg, ep = [], [], [], [], [], [], []
        for f, m in enumerate(frames):
            o = np.asarray(m['origin'], dtype=float)
            d = np.asarray(m['dirs'], dtype=float)
            # used when the ray reaches the deepest possible top inside the grid and within the mismatch range
            with np.errstate(divide='ignore', invalid='ignore'):
                t_deep = np.where(d[:, 2] > 0, (grid.z_hi - o[2]) / d[:, 2], np.inf)
            use = np.isfinite(t_deep) & (t_deep <= grid.box_exit(o, d)) & (t_deep <= self.max_range)
            origins.append(o)
            dirs.append(d[use])
            frame.append(np.full(int(use.sum()), f))
            t_end.append(t_deep[use])
            r.append(np.asarray(m['ranges'], dtype=float)[use])
            sg.append(np.asarray(m['sigmas'], dtype=float)[use])
            ep.append(np.asarray(m['eps'], dtype=float)[use])
        n_f = len(frames)
        cat = (lambda v, e: np.concatenate(v) if n_f else e)
        self.rays = RaySet(cat(frame, np.empty(0, np.int64)), np.array(origins).reshape(n_f, 3),
                           cat(dirs, np.empty((0, 3))), cat(t_end, np.empty(0)))
        self.r, self.sigma, self.eps = cat(r, np.empty(0)), cat(sg, np.empty(0)), cat(ep, np.empty(0))

    def loglik(self, rays, R):
        """log p(r | first hit R) of each ray (R = inf: the mismatch term alone); 0 when the camera is off."""
        if self.off:
            return np.zeros(len(rays))
        s, e = self.sigma[rays], self.eps[rays]
        with np.errstate(invalid='ignore', over='ignore'):
            z = (self.r[rays] - R) / s
            lg = np.where(np.isfinite(R), np.log1p(-e) - 0.5 * z * z - np.log(s * np.sqrt(TWO_PI)), -np.inf)
        return np.logaddexp(lg, np.log(e / self.max_range))


class HeightPosterior:
    """Height field state, exact column conditionals, ICM and Gibbs sweeps."""

    def __init__(self, grid, sonar=None, camera=None):
        self.grid, self.sonar, self.camera = grid, sonar, camera
        self.m = np.full(grid.n_cols, grid.n_h // 2, np.int64)
        self.top = grid.h[self.m]
        self.scratch = np.full(len(sonar.L1), -1, np.int64) if sonar is not None else None
        self.dirty = None           # bool (n_cols,) while ICM tracks which conditionals an update may have changed

    # ------------------------------------------------------------------------------------------- state
    def set_state(self, m):
        """Set every column's height value and cast every ray."""
        self.m = np.asarray(m, dtype=np.int64).copy()
        self.top = self.grid.h[self.m]
        if self.sonar is not None:
            rs = self.sonar.rays
            self.s_t, self.s_col = self._cast(rs)
            self.s_pix = self.sonar.pixel(np.arange(len(rs)), self.s_t)
            on = self.s_pix >= 0
            self.count = np.bincount(self.s_pix[on], minlength=len(self.sonar.L1)).astype(np.int64)
            self.wsum = np.bincount(self.s_pix[on], weights=self.sonar.weight[on], minlength=len(self.sonar.L1))
        if self.camera is not None:
            self.c_t, self.c_col = self._cast(self.camera.rays)

    def _gargs(self):
        g = self.grid
        return g.x0, g.y0, g.resolution, g.shape[0], g.shape[1]

    def _cast(self, rs):
        return _march_many(rs.frame, rs.origins, rs.dirs, rs.t_end, self.top, *self._gargs())

    def sonar_loglik(self):
        """Total sonar log likelihood of the current state (all used pixels)."""
        s = self.sonar
        if not s.lobe:
            return float(np.where(self.count > 0, s.L1, s.L0).sum())
        return float(s.L0.sum() + pixel_gain(self.count, self.wsum, s.dL).sum())

    def predicted_echo(self):
        """Per pixel: the most probable image of the explained echoes (rho left out) has an echo here — lit and mean
        lobe weight >= 0.5 (without the lobe: lit). Registered for the predictive check (e)."""
        lit = self.count > 0
        if not self.sonar.lobe:
            return lit
        return lit & (self.wsum >= 0.5 * self.count)

    def camera_loglik(self):
        return float(self.camera.loglik(np.arange(len(self.camera.rays)), self.c_t).sum())

    # ------------------------------------------------------------------------------------------- conditionals
    def _pieces(self, rs, c, hit_t, hit_col):
        g = self.grid
        rays, ta, tb = _crossings_kernel(int(c), g.x0, g.y0, g.resolution, g.shape[1], rs.origins, rs.ref, rs.reach,
                                         rs.key_sorted, rs.order, rs.frame, rs.dirs, rs.t_end)
        frames = np.unique(rs.frame[rays])
        r2, ta2, ma, mb, rt, rc, blocked = _pieces_kernel(int(c), rays, ta, tb, hit_t, hit_col, rs.frame, rs.origins,
                                                 rs.dirs, rs.t_end, self.top, *self._gargs(), g.z_lo, g.dh, g.n_h)
        return frames, (r2, ta2, ma, mb, rt, rc), blocked

    def column_terms(self, c, with_passes=False, scratch=None):
        """Log likelihood of every height value of column c given the other columns.

        scratch: a private pixel-index array when several threads compute conditionals at once (default: own).

        Returns:
            dict: 'son' (n_h,), 'cam' (n_h,) (zeros for a missing sensor), the update closure 'apply(m_new)', and
            with_passes: 'son_frames' / 'cam_frames' (frames whose rays cross c) and per-frame rows
            'son_by_frame' / 'cam_by_frame' ((frames, n_h)).
        """
        g = self.grid
        c = int(c)
        out = {'son': np.zeros(g.n_h), 'cam': np.zeros(g.n_h)}
        updates = []
        if self.sonar is not None:
            s, rs = self.sonar, self.sonar.rays
            frames, pc, blocked = self._pieces(rs, c, self.s_t, self.s_col)
            out['_blk_son'] = blocked
            r2, ta2, ma, mb, rt, rc = pc
            ll, rows, gframe = _sonar_cond_kernel(r2, ta2, ma, mb, rt, self.s_pix, self.count, self.wsum, s.weight,
                                                  s.dL, rs.frame, s.beam, rs.origins, rs.dirs, s.kmin, s.K, s.B,
                                                  s.range_max, s.w, g.z_lo, g.dh, g.n_h,
                                                  self.scratch if scratch is None else scratch)
            out['son'] = ll
            if with_passes:
                out['son_frames'] = frames
                M = np.zeros((len(frames), g.n_h))
                M[np.searchsorted(frames, gframe)] = rows
                out['son_by_frame'] = M
            if len(r2):
                def apply_son(m_new, pc=pc, s=s, rs=rs):
                    r2, ta2, ma, mb, rt, rc = pc
                    ch, t_old, t_new, p_old, p_new = _sonar_apply_kernel(
                        c, int(m_new), r2, ta2, ma, mb, rt, rc, self.s_t, self.s_col, self.s_pix, self.count,
                        self.wsum, s.weight, rs.frame, s.beam, rs.origins, rs.dirs, s.kmin, s.K, s.B, s.range_max,
                        s.w, g.z_lo, g.dh)
                    if self.dirty is not None and len(ch):
                        _mark_rays(ch, t_old, t_new, rs.frame, rs.origins, rs.dirs, rs.t_end, s.w, self.dirty,
                                   *self._gargs())
                        _mark_pixels(np.concatenate((p_old, p_new)), s.n_phi, s.K, s.B, s.range_max, s.w,
                                     rs.frame, rs.origins, rs.dirs, rs.t_end, self.s_t, self.s_col, self.s_pix,
                                     self.dirty, *self._gargs())
                updates.append(apply_son)
        if self.camera is not None:
            cm, rs = self.camera, self.camera.rays
            frames, pc, blocked = self._pieces(rs, c, self.c_t, self.c_col)
            out['_blk_cam'] = blocked
            r2, ta2, ma, mb, rt, rc = pc
            ll, rows, gframe = _cam_cond_kernel(r2, ta2, ma, mb, rt, rs.frame, rs.origins, rs.dirs, cm.r, cm.sigma,
                                                cm.eps, cm.max_range, cm.off, g.z_lo, g.dh, g.n_h)
            out['cam'] = ll
            if with_passes:
                out['cam_frames'] = frames
                M = np.zeros((len(frames), g.n_h))
                M[np.searchsorted(frames, gframe)] = rows
                out['cam_by_frame'] = M
            if len(r2):
                def apply_cam(m_new, pc=pc, rs=rs):
                    r2, ta2, ma, mb, rt, rc = pc
                    ch, t_old, t_new = _cam_apply_kernel(c, int(m_new), r2, ta2, ma, mb, rt, rc, self.c_t,
                                                         self.c_col, rs.frame, rs.origins, rs.dirs, g.z_lo, g.dh)
                    if self.dirty is not None and len(ch):
                        _mark_rays(ch, t_old, t_new, rs.frame, rs.origins, rs.dirs, rs.t_end, g.resolution,
                                   self.dirty, *self._gargs())
                updates.append(apply_cam)
        hh = g.h
        stoppers = [b for b in (out.get('_blk_son'), out.pop('_blk_cam', None)) if b is not None]
        out.pop('_blk_son', None)

        def apply(m_new):
            for u in updates:
                u(m_new)
            self.m[c] = m_new
            self.top[c] = hh[m_new]
            if self.dirty is not None:
                # columns stopping rays short of c: their continuation past themselves crosses c
                for b in stoppers:
                    self.dirty[b[b >= 0]] = True
        out['apply'] = apply
        return out

    # ------------------------------------------------------------------------------------------- sweeps
    def columns_seen(self):
        """Columns crossed by at least one used ray (every other column keeps the prior)."""
        seen = np.zeros(self.grid.n_cols, np.bool_)
        for data in (self.sonar, self.camera):
            if data is None:
                continue
            rs = data.rays
            _visit_many(rs.frame, rs.origins, rs.dirs, rs.t_end, seen, *self._gargs())
        return seen

    # threads that compute conditionals of a batch of columns at once (state frozen); 1 = plain sequential loop
    threads = 1
    batch = 256

    def _pool(self):
        if getattr(self, '_executor', None) is None:
            from concurrent.futures import ThreadPoolExecutor
            self._executor = ThreadPoolExecutor(self.threads)
            n = len(self.scratch) if self.scratch is not None else 0
            self._scratches = [np.full(n, -1, np.int64) for _ in range(self.threads)]
        return self._executor

    def terms_many(self, cols, with_passes=False):
        """column_terms of many columns on the present state, in parallel when threads > 1 (no update applied)."""
        cols = np.asarray(cols)
        if self.threads <= 1 or len(cols) < 2:
            return [self.column_terms(int(c), with_passes) for c in cols]
        pool = self._pool()
        parts = np.array_split(cols, self.threads)
        futs = [pool.submit(lambda part, sc: [self.column_terms(int(c), with_passes, sc) for c in part], p, sc)
                for p, sc in zip(parts, self._scratches)]
        out = []
        for fu in futs:
            out.extend(fu.result())
        return out

    def icm_sweep(self, cols, k_s=1.0, k_c=1.0):
        """One ICM sweep in column order: each column to the value of highest conditional (ties: the one nearest the
        current). With threads > 1 the conditionals of a batch are computed at once on the frozen state, then the
        batch is walked in order and a column an earlier update of the batch may have changed (dirty marks) is
        recomputed on the present state first: the same updates as the sequential loop."""
        changed = 0
        cols = np.asarray(cols)
        if self.threads <= 1:
            for c in cols:
                changed += self._icm_step(int(c), self.column_terms(int(c)), k_s, k_c)
            return changed
        sweep_dirty = self.dirty
        for b0 in range(0, len(cols), self.batch):
            bc = cols[b0:b0 + self.batch]
            terms = self.terms_many(bc)
            self.dirty = np.zeros(self.grid.n_cols, bool)
            for c, t in zip(bc, terms):
                if self.dirty[c]:
                    t = self.column_terms(int(c))
                changed += self._icm_step(int(c), t, k_s, k_c)
            if sweep_dirty is not None:
                sweep_dirty |= self.dirty
        self.dirty = sweep_dirty
        return changed

    def log_prior(self, c):
        """Log prior x 'sensor in water' likelihood of column c (report 3.2): 0 on allowed heights, -inf below."""
        lp = np.zeros(self.grid.n_h)
        if self.m_min is not None:
            lp[:self.m_min[c]] = -np.inf
        return lp

    m_min = None                # per column: the shallowest allowed height value (a sensor origin lies above it)

    def _icm_step(self, c, t, k_s, k_c):
        ll = combine(t['son'], t['cam'], k_s, k_c) + self.log_prior(c)
        best = np.flatnonzero(ll >= ll.max() - TIE_ATOL)
        m_new = int(best[np.argmin(np.abs(best - self.m[c]))])
        if m_new != self.m[c]:
            t['apply'](m_new)
            return 1
        return 0

    def gibbs_sweep(self, cols, rng, k_s=1.0, k_c=1.0):
        """One systematic-scan Gibbs sweep; returns the conditional distributions used (Rao-Blackwell terms)."""
        Q = np.zeros((len(cols), self.grid.n_h))
        for i, c in enumerate(cols):
            t = self.column_terms(c)
            q = posterior(combine(t['son'], t['cam'], k_s, k_c))
            Q[i] = q
            m_new = int(rng.choice(self.grid.n_h, p=q))
            if m_new != self.m[c]:
                t['apply'](m_new)
        return Q


def combine(son, cam, k_s=1.0, k_c=1.0):
    """k_s l_s + k_c l_c; a term that is identically 0 (likelihood 1) contributes 0 whatever its power."""
    out = np.zeros(len(son))
    for k, l in ((k_s, son), (k_c, cam)):
        if np.any(l != 0.0):
            out = out + k * l
    return out


def posterior(ll):
    """Normalised exp(ll) under the uniform prior; ll = +-inf scaled terms handled as limits."""
    ll = np.asarray(ll, dtype=float)
    mx = np.max(ll)
    if not np.isfinite(mx):
        q = (ll == mx).astype(float)
    else:
        q = np.exp(ll - mx)
    return q / q.sum()


def scaled_posterior(ll, k):
    """exp(k ll) normalised; k = inf gives the uniform distribution over the maximisers."""
    ll = np.asarray(ll, dtype=float)
    if np.isinf(k):
        q = (ll >= ll.max() - TIE_ATOL).astype(float)
        return q / q.sum()
    return posterior(k * ll)


# ----------------------------------------------------------------------------------------------- summaries
def cdf_edges(q):
    """CDF at the bin edges of a piecewise-uniform distribution over the height bins."""
    return np.concatenate([[0.0], np.cumsum(q)])


def median_depth(q, grid):
    """Median of q with uniform density inside each height bin."""
    cdf = cdf_edges(q)
    m = int(np.searchsorted(cdf, 0.5, 'left')) - 1
    m = min(max(m, 0), grid.n_h - 1)
    frac = (0.5 - cdf[m]) / q[m] if q[m] > 0 else 0.5
    return grid.z_lo + (m + frac) * grid.dh


def mass_within(q, grid, centre, half):
    """P(|h - centre| <= half) with uniform density inside each bin (design 5.6)."""
    lo = grid.z_lo + np.arange(grid.n_h) * grid.dh
    hi = lo + grid.dh
    ov = np.clip(np.minimum(hi, centre + half) - np.maximum(lo, centre - half), 0.0, None)
    return float(np.dot(q, ov / grid.dh))


def expected_abs_dev(q, grid, centre):
    """E|h - centre| with uniform density inside each bin."""
    lo = grid.z_lo + np.arange(grid.n_h) * grid.dh
    hi = lo + grid.dh
    # integral of |h - c| over [lo, hi] / dh
    a, b = lo - centre, hi - centre
    inside = (a < 0) & (b > 0)
    val = np.where(inside, (a * a + b * b) / (2 * grid.dh), np.abs(a + b) / 2)
    return float(np.dot(q, val))


def variance(q, grid):
    """Variance with uniform density inside each bin."""
    h = grid.h
    mu = float(np.dot(q, h))
    return float(np.dot(q, (h - mu) ** 2)) + grid.dh ** 2 / 12.0


def passes_of(frames, times, gap):
    """Pass label of each frame (sorted by time): a new pass after a break longer than `gap` seconds."""
    t = np.asarray(times, dtype=float)[np.asarray(frames, dtype=np.int64)]
    order = np.argsort(t, kind='stable')
    lab = np.zeros(len(t), np.int64)
    if len(t) > 1:
        brk = np.diff(t[order]) > gap
        lab[order] = np.concatenate([[0], np.cumsum(brk)])
    return lab


# ----------------------------------------------------------------------------------------------- fitting
def first_return_start(grid, sonar, first_ranges):
    """Starting heights from the first return of each used beam (design 5.4).

    The first return of a beam comes from its lowest (steepest) elevation ray: that ray's point at the first-return
    range gives the top depth of the column it falls in; per column the median over frames. Columns without one get
    the prior median.

    Args:
        first_ranges: (F, B) first-return range of each frame and used beam (NaN: silent beam).
    """
    rs = sonar.rays
    n_f, n_b = first_ranges.shape
    d = rs.dirs.reshape(n_f, n_b, sonar.n_phi, 3)
    low = np.argmax(d[..., 2], axis=2)
    dl = np.take_along_axis(d, low[..., None, None], axis=2)[:, :, 0, :]
    p = rs.origins[:, None, :] + first_ranges[..., None] * dl
    ok = np.isfinite(first_ranges)
    col, inside = grid.column_of(p[..., 0][ok], p[..., 1][ok])
    z = p[..., 2][ok][inside]
    col = col[inside]
    m = np.full(grid.n_cols, grid.n_h // 2, np.int64)
    has = np.zeros(grid.n_cols, bool)
    if len(col):
        order = np.lexsort((z, col))
        col, z = col[order], z[order]
        u, start, cnt = np.unique(col, return_index=True, return_counts=True)
        med = np.array([np.median(z[s:s + n]) for s, n in zip(start, cnt)])
        m[u] = grid.m_of(med)
        has[u] = True
    # report 3.1: a column without a first-return point starts at the median frame floor D_f of the frames whose
    # used rays cross it (D_f = median over the frame's beams of the lowest ray's first-return depth)
    zf = np.where(ok, rs.origins[:, None, 2] + first_ranges * dl[..., 2], np.nan)
    floor = np.array([np.median(r[np.isfinite(r)]) if np.isfinite(r).any() else np.nan for r in zf])
    need = ~has
    if need.any():
        seen = np.zeros((n_f, grid.n_cols), np.bool_)
        _visit_frames(rs.frame, rs.origins, rs.dirs, rs.t_end, seen, grid.x0, grid.y0, grid.resolution,
                      grid.shape[0], grid.shape[1])
        fl = np.where(seen[:, need] & np.isfinite(floor)[:, None], floor[:, None], np.nan)
        with np.errstate(all='ignore'):
            import warnings
            with warnings.catch_warnings():
                warnings.simplefilter('ignore', RuntimeWarning)
                med_f = np.nanmedian(fl, axis=0)
        idx = np.nonzero(need)[0]
        ok_f = np.isfinite(med_f)
        m[idx[ok_f]] = grid.m_of(med_f[ok_f])
    return m


def frame_floor(sonar, first_ranges):
    """Per frame D_f: median over the used beams of the lowest elevation ray's first-return depth (NaN if none)."""
    rs = sonar.rays
    n_f, n_b = first_ranges.shape
    d = rs.dirs.reshape(n_f, n_b, sonar.n_phi, 3)
    low = np.argmax(d[..., 2], axis=2)
    dz = np.take_along_axis(d[..., 2], low[..., None], axis=2)[..., 0]
    zf = rs.origins[:, None, 2] + first_ranges * dz
    return np.array([np.median(r[np.isfinite(r)]) if np.isfinite(r).any() else np.nan for r in zf])


def sensor_min_height(grid, origins):
    """Report 3.2: per column the shallowest allowed height value, h > the deepest sensor origin in the column."""
    o = np.asarray(origins, dtype=float).reshape(-1, 3)
    col, inside = grid.column_of(o[:, 0], o[:, 1])
    zmax = np.full(grid.n_cols, -np.inf)
    np.maximum.at(zmax, col[inside], o[inside, 2])
    m_min = np.zeros(grid.n_cols, np.int64)
    has = np.isfinite(zmax)
    # smallest m with h_m = z_lo + (m + 1/2) dh > z
    m_min[has] = np.clip(np.floor((zmax[has] - grid.z_lo) / grid.dh - 0.5).astype(np.int64) + 1, 0, grid.n_h - 1)
    return m_min


def k_llr(pass_rows, m_hat, m_min, step):
    """Report 3.3: k = 2 sum d / sum P s^2 over the columns' passes, d = L_p(m_hat) - L_p(m_hat +- step).

    Args:
        pass_rows: list of (P, n_h) per-pass log likelihoods; m_hat, m_min: per row (mode, shallowest allowed).
    Returns:
        dict(k, numerator, denominator, pairs, pairs_informative).
    """
    num = den = 0.0
    pairs = info = 0
    for L, mh, mm in zip(pass_rows, m_hat, m_min):
        P = len(L)
        if P < 2:
            continue
        for s in (-step, step):
            ma = mh + s
            if ma < mm or ma >= L.shape[1]:
                continue
            d = L[:, mh] - L[:, ma]
            pairs += 1
            if np.all(d == 0.0):
                continue
            info += 1
            num += 2.0 * d.sum()
            den += P * d.var(ddof=1)
    k = num / den if den > 0 else np.nan
    return dict(k=k, numerator=num, denominator=den, pairs=pairs, pairs_informative=info)


def icm(post, cols, k_s=1.0, k_c=1.0, log=None):
    """ICM to a fixed point.

    After a full sweep, the next sweeps visit only the columns an update may have changed (`HeightPosterior.dirty`:
    the columns the moved rays pass up to their farther hit, and every column where an elevation ray of a changed
    pixel's beam sits at that pixel's range, with its 8 neighbours). When nothing is left, one full sweep checks
    the fixed point; the result is a fixed point only when that full sweep changes nothing. Stops with the state seen
    before if full sweeps cycle. Returns the sweep log [(kind, columns visited, changed)].
    """
    cols = np.asarray(cols)
    in_cols = np.zeros(post.grid.n_cols, bool)
    in_cols[cols] = True
    seen, sweeps = set(), []
    todo = cols
    full = True
    while True:
        post.dirty = np.zeros(post.grid.n_cols, bool)
        changed = post.icm_sweep(todo, k_s, k_c)
        sweeps.append(('full' if full else 'dirty', int(len(todo)), changed))
        if log:
            log(f'icm sweep {len(sweeps)} ({sweeps[-1][0]}, {len(todo)} columns) changed {changed}')
        nxt = np.nonzero(post.dirty & in_cols)[0]
        post.dirty = None
        if full and changed == 0:
            return sweeps
        if full:
            key = hash(post.m.tobytes())
            if key in seen:
                sweeps.append(('cycle', 0, 0))
                return sweeps
            seen.add(key)
        if changed == 0 or not len(nxt):
            todo, full = cols, True
        else:
            todo, full = nxt, False


def fit_rho(post, rho=None, tol=1e-12):
    """EM for rho on the current map: the mean echo responsibility of the pixels the map predicts silent.

    With the lobe, a lit pixel of mean lobe weight a_bar < 1 is in the 'not shown by the lobe' branch with
    responsibility (1 - a_bar) L0 / (a_bar E + (1 - a_bar) L0), L0 = (1 - rho) N + rho E; inside that branch its echo
    responsibility is rho E / L0. rho = sum(branch x echo resp.) / sum(branch resp.), the exact EM of the lobe
    likelihood; the count returned is sum(branch resp.) (the dark pixels when no pixel is partly weighted).
    """
    s = post.sonar
    dark = s.valid & (post.count == 0)
    hist = np.bincount(s.images.reshape(-1)[dark], minlength=len(s.echo.log_echo))
    e, n = np.exp(s.echo.log_echo), np.exp(s.echo.log_noise)
    rho = s.rho if rho is None else rho
    rho = min(max(rho, 1e-12), 1 - 1e-12)
    part = np.zeros(0, np.int64)
    if s.lobe:
        lit = s.valid & (post.count > 0)
        a_all = np.where(lit, post.wsum / np.maximum(post.count, 1), 1.0)
        part = np.nonzero(lit & (a_all < 1.0))[0]
    if not len(part):
        for _ in range(100000):
            resp = rho * e / ((1 - rho) * n + rho * e)
            new = float((hist * resp).sum() / max(hist.sum(), 1))
            if abs(new - rho) <= tol:
                rho = new
                break
            rho = new
        return rho, int(hist.sum())
    a = np.clip(a_all[part], 0.0, 1.0)
    Ip = s.images.reshape(-1)[part]
    ep, np_ = e[Ip], n[Ip]
    n_branch = float(hist.sum())
    for _ in range(100000):
        resp = rho * e / ((1 - rho) * n + rho * e)
        l0 = (1 - rho) * np_ + rho * ep
        br = (1 - a) * l0 / (a * ep + (1 - a) * l0)
        num = float((hist * resp).sum() + (br * rho * ep / l0).sum())
        n_branch = float(hist.sum() + br.sum())
        new = num / max(n_branch, 1e-300)
        if abs(new - rho) <= tol:
            rho = new
            break
        rho = new
    return rho, int(round(n_branch))


def column_passes(post, cols, gaps, times_son, times_cam=None):
    """Per column: total log likelihood per sensor and its per-pass rows for every pass gap.

    Returns:
        dict column -> {'son': (n_h,), 'cam': (n_h,), 'son_pass': {gap: (P, n_h)}, 'cam_pass': {gap: (P, n_h)}}
    """
    out = {}
    cols = np.asarray(cols)
    chunk = max(1, 64 * max(1, post.threads))
    for c, t in ((c, t) for i in range(0, len(cols), chunk)
                 for c, t in zip(cols[i:i + chunk], post.terms_many(cols[i:i + chunk], with_passes=True))):
        row = {'son': t['son'], 'cam': t['cam'], 'son_pass': {}, 'cam_pass': {}}
        for key, tk, fk in (('son', times_son, 'son_frames'), ('cam', times_cam, 'cam_frames')):
            if fk not in t or not len(t[fk]):
                continue
            for g in gaps:
                lab = passes_of(t[fk], tk, g)
                M = np.zeros((lab.max() + 1, post.grid.n_h))
                np.add.at(M, lab, t[f'{key}_by_frame'])
                row[f'{key}_pass'][g] = M
        out[int(c)] = row
    return out


def k_bootstrap(pass_rows, grid, n_boot, rng, min_passes=2):
    """Magnitude adjustment k = sum Var_post / sum Var_boot (design 5.5 (c), Ribatet et al. 3.1).

    Var_post: posterior variance with k = 1. Var_boot: variance of the posterior median over pass-block bootstrap
    replicates (passes drawn with replacement, frames of a pass kept together). Columns with at least `min_passes`
    passes enter the sums (one block has no between-block variance to resample).

    Args:
        pass_rows: list of (P, n_h) arrays, one per column.
    Returns:
        dict with k, the sums, the number of columns, and per-column (P, var_post, var_boot).
    """
    vp, vb, npass = [], [], []
    for L in pass_rows:
        P = len(L)
        q = posterior(L.sum(axis=0))
        v_post = variance(q, grid)
        if P >= 1:
            w = rng.multinomial(P, np.full(P, 1.0 / P), size=n_boot)
            ll = w @ L
            Q = np.exp(ll - ll.max(axis=1, keepdims=True))
            Q /= Q.sum(axis=1, keepdims=True)
            meds = medians(Q, grid)
            v_boot = float(meds.var(ddof=1)) if n_boot > 1 else 0.0
        else:
            v_boot = 0.0
        vp.append(v_post)
        vb.append(v_boot)
        npass.append(P)
    vp, vb, npass = np.array(vp), np.array(vb), np.array(npass)
    sel = npass >= min_passes
    sp, sb = float(vp[sel].sum()), float(vb[sel].sum())
    k = sp / sb if sb > 0 else (np.inf if sp > 0 else np.nan)
    return dict(k=k, sum_var_post=sp, sum_var_boot=sb, columns=int(sel.sum()), var_post=vp, var_boot=vb,
                passes=npass)


def _llr_pairs(C, cols, key, gap, m_hat, m_min, step, min_passes=2):
    """The (column, sign) pairs of report 3.3 and their per-pass ratios d = L_p(m_hat) - L_p(m_hat +- step).

    Columns with at least `min_passes` passes at `gap`; a sign enters when the shifted value is allowed (>= m_min,
    < n_h). Returns (columns used, list of (column, shifted value), concatenated d, pair index of every d entry).
    """
    used, pairs, d, idx = [], [], [], []
    for c in cols:
        row = C.get(int(c), {}).get(f'{key}_pass', {})
        if gap not in row or len(row[gap]) < min_passes:
            continue
        L = row[gap]
        mh, mm = int(m_hat[c]), int(m_min[c]) if m_min is not None else 0
        took = False
        for s in (-step, step):
            ma = mh + s
            if ma < mm or ma >= L.shape[1]:
                continue
            idx.append(np.full(len(L), len(pairs)))
            pairs.append((int(c), ma))
            d.append(L[:, mh] - L[:, ma])
            took = True
        if took:
            used.append(int(c))
    cat = (lambda v, t: np.concatenate(v) if v else np.empty(0, t))
    return np.array(used, np.int64), pairs, cat(d, float), cat(idx, np.int64)


def simulate_sonar_dL(sonar, count, rng, wsum=None):
    """dL of one image set drawn from the model at the present state (report 4.3): every used pixel independent; a
    pixel the state lights from E, every other from (1 - rho) N + rho E. With the lobe (wsum given), a lit pixel is
    from E with probability a_bar + (1 - a_bar) rho (one uniform per pixel, as without it)."""
    e = np.exp(sonar.echo.log_echo)
    n = np.exp(sonar.echo.log_noise)
    ce, cn = np.cumsum(e / e.sum()), np.cumsum(n / n.sum())
    N = len(count)
    if wsum is None or not sonar.lobe:
        from_echo = (count > 0) | (rng.random(N) < sonar.rho)
    else:
        a = np.where(count > 0, np.clip(wsum / np.maximum(count, 1), 0.0, 1.0), 0.0)
        from_echo = rng.random(N) < a + (1.0 - a) * sonar.rho
    u = rng.random(N)
    I = np.where(from_echo, np.searchsorted(ce, u, 'right'), np.searchsorted(cn, u, 'right'))
    I = np.minimum(I, len(e) - 1)
    le, ln = sonar.echo.log_echo[I], sonar.echo.log_noise[I]
    l0 = np.logaddexp(np.log1p(-sonar.rho) + ln, np.log(sonar.rho) + le) if sonar.rho > 0 else ln
    return np.where(sonar.valid, le - l0, 0.0)


def simulate_camera_r(camera, hit_t, rng):
    """Ranges of one stereo set drawn from the model at the present state: with probability eps (or when the ray
    hits nothing) uniform on [0, R], else normal about the first hit with the ray's sigma."""
    n = len(camera.r)
    mis = (rng.random(n) < camera.eps) | ~np.isfinite(hit_t)
    u = rng.random(n) * camera.max_range
    g = np.where(np.isfinite(hit_t), hit_t, 0.0) + camera.sigma * rng.standard_normal(n)
    return np.where(mis, u, g)


def k_parametric(post, cols, C_obs, gap, step, rng, times_son, times_cam=None, keys=('son',), block=10,
                 se_rel=0.02, max_replicates=None, log=None):
    """Report 4.3 (registered before any value): magnitude adjustment from the model's own spread of the per-pass
    ratios.

    For the pairs of report 3.3 at the present state m_hat (`_llr_pairs`), the model is simulated R times (images /
    stereo ranges drawn at m_hat, rho, the echo and range laws, frames independent) and the same d computed each time;
    mu_hat, v_hat = mean and variance (ddof 1) over the replicates of every (pair, pass) entry. Then

        k = sum v_hat (1 + 1/R) / sum (d_obs - mu_hat)^2

    (1 + 1/R: E (d - mu_hat)^2 = v (1 + 1/R) when d is a draw of the model and mu_hat the mean of R others; k -> the
    registered sum v / sum (d - mu)^2 as R grows). R grows by `block` until the delete-one jackknife standard error of
    every k is <= se_rel k (report 4.3: 2 %). Data entered c times inside its pass gives k / c exactly: d_obs and mu_hat
    scale by c, the sum of c independent frame copies has variance c v.

    Returns:
        dict key -> dict(k, se, replicates, pairs, entries, sum_v, sum_res2), and 'replicates'.
    """
    s, cam = post.sonar, post.camera
    obs = {}
    for key in keys:
        used, pairs, d, idx = _llr_pairs(C_obs, cols, key, gap, post.m, post.m_min, step)
        obs[key] = dict(cols=used, pairs=pairs, d=d, idx=idx, D=[])
    sel = np.unique(np.concatenate([obs[k]['cols'] for k in keys])) if keys else np.empty(0, np.int64)
    if any(len(obs[k]['d']) == 0 for k in keys):
        # no column with two passes: k is undefined (report 3.3 / 4.3), the caller stops
        return dict({k: dict(k=np.nan, se=np.nan, replicates=0, pairs=len(obs[k]['pairs']), entries=0, columns=0,
                             sum_v=0.0, sum_res2=0.0) for k in keys}, replicates=0)
    dL0 = s.dL if s is not None else None
    r0 = cam.r if cam is not None else None
    out = {}
    try:
        while True:
            for _ in range(block):
                if 'son' in keys:
                    s.dL = simulate_sonar_dL(s, post.count, rng, post.wsum)
                if 'cam' in keys:
                    cam.r = simulate_camera_r(cam, post.c_t, rng)
                Cs = column_passes(post, sel, (gap,), times_son, times_cam)
                for key in keys:
                    o = obs[key]
                    _, pairs, d, _ = _llr_pairs(Cs, o['cols'], key, gap, post.m, post.m_min, step)
                    if pairs != o['pairs'] or len(d) != len(o['d']):
                        raise RuntimeError('simulated pass structure differs from the data (same state, same rays)')
                    o['D'].append(d)
            done = True
            for key in keys:
                o = obs[key]
                D = np.array(o['D'])
                R = len(D)
                k, sv, sr = _k_from(D, o['d'], R)
                jk = np.array([_k_from(np.delete(D, i, axis=0), o['d'], R - 1)[0] for i in range(R)])
                se = float(np.sqrt((R - 1) / R * ((jk - jk.mean()) ** 2).sum()))
                out[key] = dict(k=k, se=se, replicates=R, pairs=len(o['pairs']), entries=int(len(o['d'])),
                                columns=int(len(o['cols'])), sum_v=sv, sum_res2=sr)
                # k undefined (no entry where the data differs from the model mean: sum (d - mu)^2 = 0) also ends
                done &= bool((not np.isfinite(k)) or se <= se_rel * k)
            if log:
                log('k parametric: ' + ', '.join(f"{k} {v['k']:.5f} se {v['se']:.5f} R {v['replicates']}"
                                                 for k, v in out.items()))
            if done or (max_replicates is not None and len(obs[keys[0]]['D']) >= max_replicates):
                break
    finally:
        if s is not None:
            s.dL = dL0
        if cam is not None:
            cam.r = r0
    out['replicates'] = len(obs[keys[0]]['D']) if keys else 0
    return out


def _k_from(D, d_obs, R):
    mu = D.mean(axis=0)
    v = D.var(axis=0, ddof=1)
    sv = float(v.sum() * (1.0 + 1.0 / R))
    sr = float(((d_obs - mu) ** 2).sum())
    return (sv / sr if sr > 0 else np.nan), sv, sr


def medians(Q, grid):
    """Row-wise `median_depth` of (n, n_h) distributions (same formula, vectorised)."""
    Q = np.atleast_2d(Q)
    cdf = np.cumsum(Q, axis=1)
    m = np.minimum((cdf < 0.5).sum(axis=1), grid.n_h - 1)            # first bin whose upper cdf reaches 0.5
    below = np.take_along_axis(cdf, m[:, None], axis=1)[:, 0] - np.take_along_axis(Q, m[:, None], axis=1)[:, 0]
    qm = np.take_along_axis(Q, m[:, None], axis=1)[:, 0]
    frac = np.where(qm > 0, (0.5 - below) / np.where(qm > 0, qm, 1.0), 0.5)
    return grid.z_lo + (m + frac) * grid.dh


def summaries(q, grid, half=0.3):
    """Per column: median top (point estimate), P(|h - median| <= half), expected |h - median| (design 5.6)."""
    q = np.atleast_2d(q)
    med = np.array([median_depth(qi, grid) for qi in q])
    p = np.array([mass_within(qi, grid, mi, half) for qi, mi in zip(q, med)])
    e = np.array([expected_abs_dev(qi, grid, mi) for qi, mi in zip(q, med)])
    return med, p, e
