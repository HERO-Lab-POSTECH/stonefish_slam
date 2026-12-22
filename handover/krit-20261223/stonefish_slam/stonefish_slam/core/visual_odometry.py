#!/usr/bin/env python3
"""Camera relative motion between two keyframes, with an estimated covariance.

Runtime module: images, CameraInfo intrinsics and the camera mounts — no ground
truth, no scene model, no odometry. Monocular and stereo rigs go through the same
class; the result is a body-frame Pose2 increment (x, y, yaw) and its 3x3
covariance, ready for a gtsam BetweenFactorPose2.

Stereo (two cameras, parallel optical axes, horizontal baseline — the BlueROV2 pair
in bluerov2.scn):
  1. ORB features on the histogram-equalised image, cross-checked matches (mutual
     nearest neighbours, no ratio).
  2. Left/right rows must agree; their spread measures the feature position noise
     sigma_px of *this* image pair: an EM fit of matches (Gaussian) against
     mismatches (uniform), floored at the pixel quantisation 1/sqrt(12); a match is
     kept when it is more likely a match than a mismatch. A feature found at pyramid
     octave k is located scale_factor**k times less precisely (ORB-SLAM's per-level
     information, Mur-Artal et al. 2015/2017), so residuals are whitened by that scale
     and sigma_px is the noise at octave 0. No disparity-sign
     test: dropping the negative disparities of far points keeps only those whose
     noise made them look nearer, which biases the scale.
  3. Each point is parametrised by inverse depth (x/z, y/z, rho) in camera A —
     linear in the pixels, so a far or even "negative" depth is no singularity
     (Civera, Davison, Montiel 2008).
  4. Initial motion: PnP with RANSAC (inlier gate = the chi-square bound of the
     measured noise) on the points whose depth is positive at significance ALPHA.
  5. Two-view stereo bundle adjustment (Levenberg-Marquardt) over the B pose and
     every point's inverse depth, from the A-left, A-right and B-left pixels. The
     points are eliminated with the Schur complement; the pose covariance is
     s^2 sigma_px^2 S^-1 with s^2 the a-posteriori variance factor. Every match
     is re-tested once with a Mahalanobis chi-square gate under the full pixel
     model (image noise + its stereo point's inverse-depth covariance).
Monocular (one camera): essential matrix (MAGSAC++) + recoverPose; without scale
only the rotation is trusted, so the increment carries the yaw with its covariance
and x, y with a variance that says "no information" (NO_INFO_VAR).

The only constants are the chi-square significance (a statistical convention) and
the ORB feature budget (computation, not a decision).
"""

import cv2
import numpy as np

ALPHA = 0.003            # chi-square significance used below (CHI2_1, CHI2_2)
CHI2_1 = 8.807           # chi2.ppf(1 - ALPHA, 1)
CHI2_2 = 11.618          # chi2.ppf(1 - ALPHA, 2)
NO_INFO_VAR = 1.0e6      # m^2 — a coordinate the measurement does not constrain
PIXEL_QUANT_SIGMA = 1.0 / np.sqrt(12.0)


def rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Rz(yaw) @ Ry(pitch) @ Rx(roll) — Stonefish <origin rpy> composition."""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def se3(R, t) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return T


def body_increment(T_cam_b_a: np.ndarray, T_bc: np.ndarray) -> np.ndarray:
    """(x, y, yaw) of body B in body A, from the camera transform p_B = R p_A + t.

    The 3D increment is projected to the plane (x, y, yaw of the relative pose); the
    keyframes' roll and pitch are near zero on a passively stable ROV.
    """
    T_ab_cam = np.linalg.inv(T_cam_b_a)              # camera B pose in camera A
    T = T_bc @ T_ab_cam @ np.linalg.inv(T_bc)         # body B pose in body A
    return np.array([T[0, 3], T[1, 3], np.arctan2(T[1, 0], T[0, 0])])


def pose_from_params(p) -> np.ndarray:
    R, _ = cv2.Rodrigues(np.asarray(p[:3], np.float64).reshape(3, 1))
    return se3(R, np.asarray(p[3:6], np.float64))


def propagate_body_cov(params, cov6, T_bc):
    """Body increment and its 3x3 covariance from (rvec, tvec) and their 6x6 covariance."""
    params = np.asarray(params, np.float64)
    f0 = body_increment(pose_from_params(params), T_bc)
    J = np.zeros((3, 6))
    for i in range(6):
        h = 1e-6 * max(1.0, abs(params[i]))
        d = np.zeros(6)
        d[i] = h
        diff = body_increment(pose_from_params(params + d), T_bc) - \
            body_increment(pose_from_params(params - d), T_bc)
        diff[2] = (diff[2] + np.pi) % (2 * np.pi) - np.pi
        J[:, i] = diff / (2 * h)
    return f0, J @ cov6 @ J.T


def propagate_tangent_cov(R, t, cov6, T_bc):
    """Body increment and covariance for a pose whose covariance is in the tangent
    (left rotation increment, translation) coordinates."""
    f0 = body_increment(se3(R, t), T_bc)
    J = np.zeros((3, 6))
    for i in range(6):
        d = np.zeros(6)
        d[i] = 1e-7
        Rp, _ = cv2.Rodrigues(d[:3].reshape(3, 1))
        Rm, _ = cv2.Rodrigues(-d[:3].reshape(3, 1))
        diff = body_increment(se3(Rp @ R, t + d[3:]), T_bc) - body_increment(se3(Rm @ R, t - d[3:]), T_bc)
        diff[2] = (diff[2] + np.pi) % (2 * np.pi) - np.pi
        J[:, i] = diff / 2e-7
    return f0, J @ cov6 @ J.T


def stereo_rows(pl, pr, K=None, T_rl=None, sl=None, sr=None):
    """Row (epipolar) test of stereo matches and the feature noise it measures.

    Rectified synchronous pair: the row residual is v_left - v_right. With T_rl
    (right camera at its own stamp, `right_from_left`) it is the right row minus the
    row predicted from the left pixel and the depth that the right column gives.
    sl, sr: per-feature noise scale (pyramid scale factor ** octave for ORB — a
    feature found at a coarser level is located less precisely, the per-level
    weighting of ORB-SLAM); sigma_px is the noise at scale 1.

    Returns:
        (keep mask, sigma_px) — the row residual of two independent positions has
        variance (sl^2 + sr^2) sigma^2; keep = residual inside its chi-square bound.
    """
    pl, pr = np.asarray(pl, np.float64), np.asarray(pr, np.float64)
    if T_rl is None:
        dy = pl[:, 1] - pr[:, 1]
    else:
        th = inverse_depth(pl, pr, K, None, T_rl)
        dy = pr[:, 1] - _b_pixels(th, T_rl[:3, :3], T_rl[:3, 3], K)[0][:, 1]
    sl = np.ones(len(dy)) if sl is None else np.asarray(sl, np.float64)
    sr = np.ones(len(dy)) if sr is None else np.asarray(sr, np.float64)
    w = np.sqrt(0.5 * (sl ** 2 + sr ** 2))
    # a mismatch pairs two unrelated rows: its residual is spread over +-image height
    span = 4.0 * K[1, 2] / np.median(w) if K is not None else None
    sigma, post = _row_mixture(dy / w, span)
    return post > 0.5, float(sigma)


def _row_mixture(d, span=None, iters: int = 100):
    """EM for row residuals: matches N(mu, 2 sigma^2) + mismatches uniform over `span`.

    A median/MAD scale breaks when mismatches are half the matches or more (marine
    snow and low contrast in the 12-08 eval bag: 70 %), and collapses to 0 when most
    residuals are exactly 0 (integer keypoint positions). The mixture estimates the
    match fraction too; a match is kept when it is more likely a match than not.
    span: support of the mismatch residuals (None = the residuals' own range).

    Returns:
        (sigma, posterior match probability per residual)
    """
    if len(d) == 0:
        return PIXEL_QUANT_SIGMA, np.zeros(0)
    span = max(float(np.ptp(d)) if span is None else float(span), 1.0)
    mu, s2, pi = float(np.median(d)), 1.0, 0.5
    post = np.ones(len(d))
    for _ in range(iters):
        g = pi * np.exp(-0.25 * (d - mu) ** 2 / s2) / np.sqrt(4.0 * np.pi * s2)
        post = g / (g + (1.0 - pi) / span)
        w = post.sum()
        if w <= 0:
            break
        pi = float(np.clip(w / len(d), 1e-6, 1.0 - 1e-9))
        mu_new = float((post * d).sum() / w)
        s2_new = max(float((post * (d - mu_new) ** 2).sum() / (2.0 * w)), PIXEL_QUANT_SIGMA ** 2)
        done = abs(s2_new - s2) < 1e-9 * s2 and abs(mu_new - mu) < 1e-9
        mu, s2 = mu_new, s2_new
        if done:
            break
    return np.sqrt(s2), post


def inverse_depth(pl, pr, K, baseline, T_rl=None):
    """(x/z, y/z, rho) in the left optical frame from stereo matches.

    Rectified synchronous pair: linear in the pixels. With T_rl the depth comes from
    the right column: x_r (R_2 m + rho t_2) = R_0 m + rho t_0, m = (x/z, y/z, 1).
    """
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    if T_rl is None:
        return np.stack([(pl[:, 0] - cx) / fx, (0.5 * (pl[:, 1] + pr[:, 1]) - cy) / fy,
                         (pl[:, 0] - pr[:, 0]) / (fx * baseline)], 1)
    m = np.c_[(pl[:, 0] - cx) / fx, (pl[:, 1] - cy) / fy, np.ones(len(pl))]
    xr = (pr[:, 0] - cx) / fx
    R, t = T_rl[:3, :3], T_rl[:3, 3]
    rho = (m @ R[0] - xr * (m @ R[2])) / (xr * t[2] - t[0])
    return np.c_[m[:, :2], rho]


def inverse_depth_cov(K, baseline, sigma_l, sigma_r=None):
    """Covariance of (x/z, y/z, rho) from (u_left, u_right, v = mean row) — linear, so exact.

    sigma_l, sigma_r: scalars, or per-point arrays (then the result is (n, 3, 3)).
    """
    fx, fy = K[0, 0], K[1, 1]
    sl2 = np.square(np.asarray(sigma_l, np.float64))
    sr2 = sl2 if sigma_r is None else np.square(np.asarray(sigma_r, np.float64))
    J = np.array([[1.0 / fx, 0.0, 0.0],
                  [0.0, 0.0, 1.0 / fy],
                  [1.0 / (fx * baseline), -1.0 / (fx * baseline), 0.0]])
    D = np.zeros(np.shape(sl2) + (3, 3))
    D[..., 0, 0], D[..., 1, 1], D[..., 2, 2] = sl2, sr2, 0.25 * (sl2 + sr2)
    return J @ D @ J.T


def _skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def _b_pixels(th, R, t, K):
    """Pixels in B of inverse-depth points th of A: pi(R m + rho t), and d pixel / d Q."""
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    Q = np.c_[th[:, :2], np.ones(len(th))] @ R.T + th[:, 2:3] * t
    z = Q[:, 2]
    uv = np.stack([fx * Q[:, 0] / z + cx, fy * Q[:, 1] / z + cy], 1)
    Jpi = np.zeros((len(th), 2, 3))
    Jpi[:, 0, 0], Jpi[:, 0, 2] = fx / z, -fx * Q[:, 0] / z ** 2
    Jpi[:, 1, 1], Jpi[:, 1, 2] = fy / z, -fy * Q[:, 1] / z ** 2
    return uv, Jpi, Q


def twist_motion(v_body, w_body, dt) -> np.ndarray:
    """Body pose after dt at constant body-frame velocity (v, w), in the body at 0."""
    Rw, _ = cv2.Rodrigues((np.asarray(w_body, np.float64) * dt).reshape(3, 1))
    return se3(Rw, np.asarray(v_body, np.float64) * dt)


def right_from_left(T_bc_left, T_bc_right, T_move):
    """Transform p_right = R p_left + t between the two optical frames at their own stamps.

    T_move = body at the right image's stamp in the body at the left image's stamp
    (dead reckoning at runtime; `twist_motion` for a velocity). A stereo pair
    rendered or exposed at different instants (the archived sim bag: right 32 ms
    before left) is not rectified at the moment of capture.
    """
    return np.linalg.inv(np.linalg.inv(T_bc_left) @ T_move @ T_bc_right)


def _stereo_residuals(th, R, t, uvl, uvr, uvb, K, T_rl, w):
    """Whitened residuals (pixel residual / feature scale) of the three views."""
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    wl, wr, wb = w
    uv, Jpi, Q = _b_pixels(th, R, t, K)
    uv_r, Jpi_r, _ = _b_pixels(th, T_rl[:3, :3], T_rl[:3, 3], K)
    rl = (np.stack([fx * th[:, 0] + cx, fy * th[:, 1] + cy], 1) - uvl) * wl[:, None]
    rr = (uv_r - uvr) * wr[:, None]
    rb = (uv - uvb) * wb[:, None]
    cost = float(np.sum(rl ** 2) + np.sum(rr ** 2) + np.sum(rb ** 2))
    return (rl, rr, rb, Jpi * wb[:, None, None], Q, Jpi_r * wr[:, None, None]), cost


def _ba_normal(th, t, R, res, Jl, T_rl):
    """Normal equations of the stereo BA: pose block, pose-point blocks, point blocks.

    res carries the whitened residuals and projection Jacobians; Jl is the
    whitened left-view Jacobian per point (n, 2, 3).
    """
    rl, rr, rb, Jpi, Q, Jpi_r = res
    Rm = Q - th[:, 2:3] * t                                          # R m
    Jb_pose = np.concatenate([-Jpi @ np.stack([_skew(v) for v in Rm]),
                              Jpi * th[:, 2, None, None]], 2)           # (n, 2, 6)
    Jb_th = Jpi @ np.stack([R[:, 0], R[:, 1], t], 1)                    # (n, 2, 3)
    Rr, tr = T_rl[:3, :3], T_rl[:3, 3]
    Jr_th = Jpi_r @ np.stack([Rr[:, 0], Rr[:, 1], tr], 1)               # (n, 2, 3)
    Hpp = np.einsum('nki,nkj->ij', Jb_pose, Jb_pose)
    Hpt = np.einsum('nki,nkj->nij', Jb_pose, Jb_th)
    Htt = (np.einsum('nki,nkj->nij', Jb_th, Jb_th) + np.einsum('nki,nkj->nij', Jr_th, Jr_th)
           + np.einsum('nki,nkj->nij', Jl, Jl))
    gp = np.einsum('nki,nk->i', Jb_pose, rb)
    gt = (np.einsum('nki,nk->ni', Jb_th, rb) + np.einsum('nki,nk->ni', Jr_th, rr)
          + np.einsum('nki,nk->ni', Jl, rl))
    return Hpp, Hpt, Htt, gp, gt


def _schur(Hpp, Hpt, Htt, gp, gt):
    Htt_inv = np.linalg.inv(Htt)
    S = Hpp - np.einsum('nij,njk,nlk->il', Hpt, Htt_inv, Hpt)
    gs = gp - np.einsum('nij,njk,nk->i', Hpt, Htt_inv, gt)
    return S, gs, Htt_inv


def stereo_ba_motion(th, uvl, uvr, uvb, K, T_rl, R, t, scales=None, iters: int = 30):
    """Two-view stereo bundle adjustment: pose of camera B and every point's inverse depth.

    Unknowns: the B pose (left-multiplicative rotation increment, translation) and,
    per point, th = (x/z, y/z, rho) in camera A. Measurements: the point's pixel in
    A left, A right and B left. Levenberg-Marquardt; the points are eliminated with
    the Schur complement at each step, so the pose information S accounts for the
    depth uncertainty and the triangulation bias does not leak into the pose (it did
    with fixed triangulated points: NEES 9.8 against 3 expected, synthetic).

    T_rl is the right optical frame from the left one at the right image's own stamp
    (`right_from_left`); a rectified, synchronous pair is se3(I, (-baseline, 0, 0)).
    scales: (sl, sr, sb) per-feature noise scale of each view (None = all 1); the
    residuals are whitened by them, so S and the cost are in units of sigma at scale 1.

    Returns:
        (R, t, S, cost, n) at the solution, or None when the pose is not observable.
    """
    th = np.array(th, np.float64)
    n = len(th)
    w = tuple(np.ones(n) if s is None else 1.0 / np.asarray(s, np.float64)
              for s in (scales if scales is not None else (None, None, None)))
    Jl = np.array([[K[0, 0], 0, 0], [0, K[1, 1], 0]])[None] * w[0][:, None, None]
    res, cost = _stereo_residuals(th, R, t, uvl, uvr, uvb, K, T_rl, w)
    lam, d3 = 1e-4, np.arange(3)
    for _ in range(iters):
        Hpp, Hpt, Htt, gp, gt = _ba_normal(th, t, R, res, Jl, T_rl)
        step_taken, converged = False, False
        while lam < 1e10:
            Htt_d = Htt.copy()
            Htt_d[:, d3, d3] *= 1.0 + lam
            try:
                S, gs, Htt_inv = _schur(Hpp + lam * np.diag(np.diag(Hpp)), Hpt, Htt_d, gp, gt)
                dpose = -np.linalg.solve(S, gs)
            except np.linalg.LinAlgError:
                lam *= 10.0
                continue
            dth = -np.einsum('nij,nj->ni', Htt_inv, gt + np.einsum('nji,j->ni', Hpt, dpose))
            Rd, _ = cv2.Rodrigues(dpose[:3].reshape(3, 1))
            Rn, tn, thn = Rd @ R, t + dpose[3:], th + dth
            res_n, cost_n = _stereo_residuals(thn, Rn, tn, uvl, uvr, uvb, K, T_rl, w)
            if np.isfinite(cost_n) and cost_n < cost and np.all(res_n[4][:, 2] > 0):
                converged = cost - cost_n <= 1e-10 * cost
                R, t, th, res, cost = Rn, tn, thn, res_n, cost_n
                lam = max(lam / 10.0, 1e-12)
                step_taken = True
                break
            lam *= 10.0
        if not step_taken or converged:
            break
    Hpp, Hpt, Htt, gp, gt = _ba_normal(th, t, R, res, Jl, T_rl)
    try:
        S = _schur(Hpp, Hpt, Htt, gp, gt)[0]
        np.linalg.cholesky(S)
    except np.linalg.LinAlgError:
        return None
    return R, t, S, cost, n


def stereo_pair_motion(uvl, uvr, uvb, K, baseline, sigma_px, T_bc, T_rl=None, scales=None):
    """Stereo VO for matched pixels (A left, A right, B left): RANSAC support, then BA.

    T_rl: right optical frame from the left one at the right image's stamp
    (`right_from_left`); None = synchronous rectified pair.
    scales: (sl, sr, sb) per-feature noise scale (ORB: scale factor ** octave);
    sigma_px is the noise at scale 1. None = every feature at scale 1.

    Returns:
        dict(ok, xyyaw, cov, cov6, n_inliers, var_factor, R, t) or dict(ok=False, why).
        var_factor is the a-posteriori variance factor s^2 (1 when sigma_px is right).
        R, t: the BA solution p_B = R p_A + t (left-camera optical frames), the pose xyyaw and cov are
        propagated from — for a caller that projects it another way (core/stereo_registration.py).
    """
    uvl, uvr, uvb = (np.asarray(a, np.float64) for a in (uvl, uvr, uvb))
    if len(uvl) < 6:
        return {'ok': False, 'why': 'too_few'}
    sl, sr, sb = (np.ones(len(uvl)) if scales is None else np.asarray(s, np.float64)
                  for s in (scales if scales is not None else (None, None, None)))
    th = inverse_depth(uvl, uvr, K, baseline, T_rl)
    if T_rl is None:
        T_rl = se3(np.eye(3), np.array([-baseline, 0.0, 0.0]))
    th_cov = inverse_depth_cov(K, baseline, sigma_px * sl, sigma_px * sr)     # (n, 3, 3)
    near = np.flatnonzero(th[:, 2] > np.sqrt(CHI2_1 * th_cov[:, 2, 2]))   # depth > 0 at ALPHA
    if len(near) < 6:
        return {'ok': False, 'why': 'too_few_near'}
    P = np.c_[th[near, :2], np.ones(len(near))] / th[near, 2:3]
    ok, rvec, tvec, inl = cv2.solvePnPRansac(P, uvb[near], K, None, iterationsCount=1000,
                                             reprojectionError=float(np.sqrt(CHI2_2) * sigma_px),
                                             confidence=0.999, flags=cv2.SOLVEPNP_EPNP)
    if not ok or inl is None or len(inl) < 4:
        return {'ok': False, 'why': 'pnp'}
    R, _ = cv2.Rodrigues(rvec)
    t = tvec.ravel()
    sel = np.zeros(len(th), bool)
    sel[near[inl.ravel()]] = True
    for rnd in range(2):
        if sel.sum() < 6:
            return {'ok': False, 'why': 'dof'}
        out = stereo_ba_motion(th[sel], uvl[sel], uvr[sel], uvb[sel], K, T_rl, R, t,
                               (sl[sel], sr[sel], sb[sel]))
        if out is None:
            return {'ok': False, 'why': 'not_observable'}
        R, t, S, cost, n = out
        if rnd == 0:
            # re-test every match under the full pixel model at the BA pose
            uv, Jpi, Q = _b_pixels(th, R, t, K)
            JD = Jpi @ np.stack([R[:, 0], R[:, 1], t], 1)
            C = (JD @ th_cov @ np.transpose(JD, (0, 2, 1))
                 + (sigma_px * sb)[:, None, None] ** 2 * np.eye(2))
            r = uv - uvb
            sel = (np.einsum('ni,nij,nj->n', r, np.linalg.inv(C), r) <= CHI2_2) & (Q[:, 2] > 0)
    var_factor = cost / (sigma_px ** 2 * (3 * n - 6))     # 6n pixel residuals, 3n + 6 unknowns
    cov6 = var_factor * sigma_px ** 2 * np.linalg.inv(S)
    xyyaw, cov = propagate_tangent_cov(R, t, cov6, T_bc)
    return {'ok': True, 'xyyaw': xyyaw, 'cov': cov, 'cov6': cov6, 'n_inliers': int(n),
            'var_factor': float(var_factor), 'R': R, 't': t}


def _sampson_px(par, x1, x2, f):
    R, _ = cv2.Rodrigues(np.asarray(par[:3], np.float64).reshape(3, 1))
    th, ph = par[3], par[4]
    t = np.array([np.sin(th) * np.cos(ph), np.sin(th) * np.sin(ph), np.cos(th)])
    tx = np.array([[0, -t[2], t[1]], [t[2], 0, -t[0]], [-t[1], t[0], 0]])
    E = tx @ R
    h1 = np.c_[x1, np.ones(len(x1))]
    h2 = np.c_[x2, np.ones(len(x2))]
    Ex1 = h1 @ E.T
    Etx2 = h2 @ E
    num = np.sum(h2 * Ex1, 1)
    den = np.sqrt(Ex1[:, 0] ** 2 + Ex1[:, 1] ** 2 + Etx2[:, 0] ** 2 + Etx2[:, 1] ** 2)
    return f * num / np.maximum(den, 1e-12)


def essential_yaw(p1, p2, K, T_bc):
    """Yaw increment from one camera (rotation only; translation direction is a nuisance).

    The 5-DoF essential parameters (rotation 3 + translation direction 2) are
    refined on the Sampson error; their covariance is s^2 (J^T J)^-1, and the
    rotation block is propagated to the body yaw.
    """
    p1, p2 = np.asarray(p1, np.float64), np.asarray(p2, np.float64)
    if len(p1) < 8:
        return {'ok': False, 'why': 'too_few'}
    E, mask = cv2.findEssentialMat(p1, p2, K, method=cv2.USAC_MAGSAC, prob=0.999,
                                   threshold=float(np.sqrt(CHI2_2) * PIXEL_QUANT_SIGMA))
    if E is None or E.shape != (3, 3):
        return {'ok': False, 'why': 'essential'}
    _, R, t, mask2 = cv2.recoverPose(E, p1, p2, K, mask=mask)
    inl = mask2.ravel() > 0
    n = int(inl.sum())
    if n <= 5:
        return {'ok': False, 'why': 'dof'}
    rvec, _ = cv2.Rodrigues(R)
    t = t.ravel() / np.linalg.norm(t)
    x1 = cv2.undistortPoints(p1[inl].reshape(-1, 1, 2), K, None).reshape(-1, 2)
    x2 = cv2.undistortPoints(p2[inl].reshape(-1, 1, 2), K, None).reshape(-1, 2)
    par = np.r_[rvec.ravel(), np.arccos(np.clip(t[2], -1, 1)), np.arctan2(t[1], t[0])]
    r0 = _sampson_px(par, x1, x2, K[0, 0])
    J = np.zeros((len(r0), 5))
    for i in range(5):
        d = np.zeros(5)
        d[i] = 1e-6
        J[:, i] = (_sampson_px(par + d, x1, x2, K[0, 0]) - _sampson_px(par - d, x1, x2, K[0, 0])) / 2e-6
    s2 = float(r0 @ r0 / max(len(r0) - 5, 1))
    try:
        cov5 = s2 * np.linalg.inv(J.T @ J)
    except np.linalg.LinAlgError:
        return {'ok': False, 'why': 'singular'}
    cov6 = np.zeros((6, 6))
    cov6[:3, :3] = cov5[:3, :3]
    xyyaw, cov = propagate_body_cov(np.r_[rvec.ravel(), t], cov6, T_bc)
    out = np.zeros((3, 3))
    out[0, 0] = out[1, 1] = NO_INFO_VAR
    out[2, 2] = cov[2, 2]
    return {'ok': True, 'xyyaw': np.array([0.0, 0.0, xyyaw[2]]), 'cov': out, 'n_inliers': n, 's2': s2}


class CameraRig:
    """One camera (monocular) or a parallel stereo pair, mounted on the body."""

    def __init__(self, K, width: int, height: int, xyz, rpy):
        """Class constructor.

        Args:
            K: 3x3 / 9 intrinsics of the (left) camera, CameraInfo.k.
            width, height: image size, px.
            xyz: (n, 3) camera positions in the body frame, m — 1 row mono, 2 rows stereo (left, right).
            rpy: (n, 3) Stonefish rpy of each optical frame.
        """
        self.K = np.asarray(K, np.float64).reshape(3, 3)
        self.width, self.height = int(width), int(height)
        xyz = np.atleast_2d(np.asarray(xyz, np.float64))
        rpy = np.atleast_2d(np.asarray(rpy, np.float64))
        self.T_bc = [se3(rpy_matrix(*r), p) for p, r in zip(xyz, rpy)]
        self.stereo = len(self.T_bc) >= 2
        self.baseline = 0.0
        if self.stereo:
            rel = np.linalg.inv(self.T_bc[0]) @ self.T_bc[1]   # right camera in the left optical frame
            self.baseline = float(rel[0, 3])
            # rectified within a millionth of a radian-ish: the .scn yaw 1.571 is not
            # exactly pi/2, which tilts the baseline by 2e-4 rad — far below a pixel
            off = np.hypot(rel[1, 3], rel[2, 3])
            if off > 1e-3 * abs(rel[0, 3]) or not np.allclose(rel[:3, :3], np.eye(3), atol=1e-3):
                raise ValueError("stereo pair must be parallel with a pure x baseline (rectified)")
            if self.baseline <= 0:
                raise ValueError("right camera must sit at +x of the left optical frame")


class VisualOdometry:
    """Keyframe-to-keyframe camera motion with covariance, mono or stereo."""

    def __init__(self, rig: CameraRig, n_features: int = 2000, octave_weights: bool = True):
        """octave_weights: noise of a feature = sigma * scale_factor ** octave (ORB-SLAM's
        per-level information); False = every feature at sigma."""
        self.rig = rig
        self.orb = cv2.ORB_create(nfeatures=int(n_features))
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
        self.octave_weights = bool(octave_weights)

    def features(self, img):
        """Pixel positions, descriptors and per-feature noise scale.

        The grey image is histogram-equalised first (parameter-free): FAST's corner
        test is an intensity difference, and the hazy low-contrast underwater frames of
        the 12-08 eval bag gave 390 features of a 2000 budget and 30 % true
        left/right matches; equalised, 2000 and 94 %.
        """
        g = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        kp, des = self.orb.detectAndCompute(cv2.equalizeHist(g), None)
        pts = np.array([k.pt for k in kp], np.float64).reshape(-1, 2)
        octave = np.array([k.octave for k in kp], np.float64)
        scale = self.orb.getScaleFactor() ** octave if self.octave_weights else np.ones(len(kp))
        return pts, des, scale

    def _match(self, da, db):
        if da is None or db is None or len(da) < 2 or len(db) < 2:
            return np.zeros(0, int), np.zeros(0, int)
        m = self.matcher.match(da, db)
        return np.array([x.queryIdx for x in m], int), np.array([x.trainIdx for x in m], int)

    def stereo_frame(self, left, right, T_rl=None):
        """One stereo keyframe, kept for later pairs (sequential and loop).

        Returns:
            dict(pl, pr, des, sl, sr, sigma, T_rl) of the row-consistent left/right
            matches plus 'left' = (pts, des, scale) of every left feature, or None.
        """
        pl, dl, sl = self.features(left)
        pr, dr, sr = self.features(right)
        il, ir = self._match(dl, dr)
        if len(il) < 6:
            return None
        keep, sigma = stereo_rows(pl[il], pr[ir], self.rig.K, T_rl, sl[il], sr[ir])
        if keep.sum() < 6:
            return None
        il, ir = il[keep], ir[keep]
        return dict(pl=pl[il], pr=pr[ir], des=dl[il], sl=sl[il], sr=sr[ir], sigma=sigma, T_rl=T_rl,
                    left=(pl, dl, sl))

    def frame_motion(self, fa, b):
        """Body Pose2 increment A -> B: stereo frame A, left features b = (pts, des, scale) at B."""
        pb, db, sb = b
        ia, ib = self._match(fa['des'], db)
        res = stereo_pair_motion(fa['pl'][ia], fa['pr'][ia], pb[ib], self.rig.K, self.rig.baseline,
                                 fa['sigma'], self.rig.T_bc[0], fa['T_rl'], (fa['sl'][ia], fa['sr'][ia], sb[ib]))
        res.update(sigma_px=fa['sigma'], n_stereo=int(len(fa['pl'])), n_matches=int(len(ia)))
        return res

    def stereo_motion(self, left_a, right_a, left_b, T_rl=None):
        """Body Pose2 increment A -> B and covariance: stereo pair at A, left image at B.

        T_rl: `right_from_left(...)` when the right image's stamp differs from the left's.
        """
        fa = self.stereo_frame(left_a, right_a, T_rl)
        if fa is None:
            return {'ok': False, 'why': 'stereo_points'}
        return self.frame_motion(fa, self.features(left_b))

    def mono_motion(self, img_a, img_b):
        """Yaw increment (with covariance) from one camera; x, y carry no information."""
        return self.mono_frame_motion(self.features(img_a), self.features(img_b))

    def mono_frame_motion(self, a, b):
        """mono_motion on precomputed features a, b = (pts, des, scale)."""
        (pa, da, _), (pb, db, _) = a, b
        ia, ib = self._match(da, db)
        res = essential_yaw(pa[ia], pb[ib], self.rig.K, self.rig.T_bc[0])
        res.update(n_matches=int(len(ia)))
        return res
