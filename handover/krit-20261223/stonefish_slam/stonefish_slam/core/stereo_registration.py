#!/usr/bin/env python3
"""Stereo registration of two keyframes from matched learned features (the loop module's stereo method).

Runtime module, numpy and OpenCV only: pixels, intrinsics, the camera mounts and the two keyframes'
roll and pitch — no ground truth, no scene model, no floor. The geometry is core/visual_odometry.py's
(row test, inverse-depth points, RANSAC + two-view stereo bundle adjustment); what is added here is the
frame the result is given in. The BA solves the camera transform A -> B; the loop module wants the pose
of keyframe B in keyframe A on the level plane, because an AHRS tilts the body a little in roll and
pitch and the loop graph is planar (Pose2). The 3-D increment is therefore rotated into each keyframe's
level frame (R_lb = roll and pitch only, ``camera_place_recognition.level_from_body``) and its (x, y,
yaw) taken there — no floor height, no vertical-plane assumption — and the covariance follows by the
numerical Jacobian of that map (the same 1e-7 central difference as ``propagate_tangent_cov``).

Output frame: the *image* frame (the pose of the keyframe-B image in the keyframe-A image); the
caller carries it to the keyframes with D (``CameraPlaceRecognition.measure``).
"""

import cv2
import numpy as np

from stonefish_slam.core.visual_odometry import se3, stereo_pair_motion, stereo_rows


def _wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def level_increment(T_bc, R, t, R_lb_a, R_lb_b) -> np.ndarray:
    """(x, y, yaw) of body B in body A on the level plane, from the camera transform p_B = R p_A + t.

    R_lb_a, R_lb_b: level <- body of the two instants (roll and pitch only). With both identity this is
    ``visual_odometry.body_increment``; otherwise the translation is read in A's level frame and the
    yaw is that of B's level frame in A's.
    """
    T = T_bc @ np.linalg.inv(se3(R, t)) @ np.linalg.inv(T_bc)        # body B pose in body A
    M = R_lb_a @ T[:3, :3] @ R_lb_b.T
    xy = (R_lb_a @ T[:3, 3])[:2]
    return np.array([xy[0], xy[1], np.arctan2(M[1, 0], M[0, 0])])


def level_cov(T_bc, R, t, cov6, R_lb_a, R_lb_b):
    """level_increment and its 3x3 covariance from the pose covariance cov6 (tangent coordinates: left
    rotation increment, translation — what ``stereo_pair_motion`` returns as cov6)."""
    f0 = level_increment(T_bc, R, t, R_lb_a, R_lb_b)
    J = np.zeros((3, 6))
    for k in range(6):
        d = np.zeros(6)
        d[k] = 1e-7
        Rp, _ = cv2.Rodrigues(d[:3].reshape(3, 1))
        Rm, _ = cv2.Rodrigues(-d[:3].reshape(3, 1))
        df = level_increment(T_bc, Rp @ R, t + d[3:], R_lb_a, R_lb_b) - \
            level_increment(T_bc, Rm @ R, t - d[3:], R_lb_a, R_lb_b)
        df[2] = _wrap(df[2])
        J[:, k] = df / 2e-7
    return f0, J @ cov6 @ J.T


def stereo_frame(kp_l, kp_r, lr, K, T_rl):
    """One keyframe's left/right correspondences that agree in their image rows.

    kp_l, kp_r: (N, 2), (M, 2) keypoints of the left and right image; lr: (K, 2) index pairs (left, right)
    from the matcher; T_rl: the right optical frame from the left one at the right image's own stamp
    (``right_from_left``), or None for a synchronous rectified pair. No per-feature noise scale: the
    learned features carry none.

    Returns:
        dict(idx, uvl, uvr, sigma, T_rl) — idx = the left keypoint index of each kept pair, sigma = the
        feature noise this pair's row spread measures (``stereo_rows``) — or None with fewer than 6 matches
        (the smallest set a pair registration can use, as in ``stereo_pair_motion``).
    """
    lr = np.asarray(lr).reshape(-1, 2)
    if len(lr) < 6:
        return None
    uvl, uvr = np.asarray(kp_l)[lr[:, 0]], np.asarray(kp_r)[lr[:, 1]]
    keep, sigma = stereo_rows(uvl, uvr, K, T_rl)
    return dict(idx=lr[keep, 0], uvl=uvl[keep], uvr=uvr[keep], sigma=sigma, T_rl=T_rl)


def register(frame_a, kp_b, matches, rig, R_lb_a, R_lb_b):
    """Pose of image B in image A on the level plane, with its covariance, from A's stereo frame and B's
    left keypoints.

    frame_a: ``stereo_frame`` of A (None = A has none); kp_b: (M, 2) left keypoints of B; matches: (K, 2)
    index pairs (A's left keypoint, B's left keypoint); rig: ``CameraRig`` (stereo); R_lb_a, R_lb_b: the
    two images' level <- body.

    Returns:
        (z (x, y, yaw), B (3x3), n inliers, 'ok'), or (None, None, 0, why) with why one of 'no_stereo',
        'no_match', 'too_few' (matches carrying a triangulated point) or ``stereo_pair_motion``'s own.
    """
    if frame_a is None:
        return None, None, 0, 'no_stereo'
    if len(matches) == 0:
        return None, None, 0, 'no_match'
    pos = {int(a): q for q, a in enumerate(frame_a['idx'])}
    sel = [(pos[int(a)], int(b)) for a, b in matches if int(a) in pos]
    if len(sel) < 6:
        return None, None, 0, 'too_few'
    qa, qb = np.array(sel).T
    res = stereo_pair_motion(frame_a['uvl'][qa], frame_a['uvr'][qa], np.asarray(kp_b)[qb], rig.K, rig.baseline,
                             frame_a['sigma'], rig.T_bc[0], frame_a['T_rl'])
    if not res['ok']:
        return None, None, 0, res.get('why', 'fail')
    z, B = level_cov(rig.T_bc[0], res['R'], res['t'], res['cov6'], R_lb_a, R_lb_b)
    return z, B, int(res['n_inliers']), 'ok'
