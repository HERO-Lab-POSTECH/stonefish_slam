"""Motion-independent sonar feature association and robust SE(2) estimation."""
import cv2
import numpy as np


def sonar_features(image, drop, limits, fov, tilt):
    """Describe one sonar observation in the vehicle's horizontal coordinates.

    Args:
        image: Polar image, farthest range first.
        drop: Measured vertical drop in metres, as in the existing projection.
        limits: Minimum and maximum slant range in metres.
        fov: Horizontal field of view in radians.
        tilt: Downward mount angle in radians.

    Returns:
        An array of feature positions (m) and the associated SIFT descriptors.
    """
    if image is None or drop is None or not (0 < drop < limits[1]):
        return np.empty((0, 2)), None
    nr, nb = image.shape
    near, far = limits
    step = (far - near) / nr
    # Boresight projection from FFTLocalization.beam_bearing. Each image has
    # its own drop. No motion estimate enters this resampling or association.
    y, x = np.mgrid[-nr:nr, :nr].astype(np.float32) * step
    r = np.sqrt(x*x + y*y + drop*drop)
    beta = np.arctan2(y, x*np.cos(tilt) + drop*np.sin(tilt))
    u = ((beta/fov + .5)*(nb-1)).astype(np.float32)
    v = ((far-r)/(far-near)*(nr-1)).astype(np.float32)
    centered = image.astype(float) - np.median(image, axis=1, keepdims=True)
    # Preserve signed intensity differences around the middle of the byte range.
    gray = np.clip(centered + 128, 0, 255).astype(np.uint8)
    view = cv2.remap(gray, u, v, cv2.INTER_LINEAR, borderValue=128)
    mask = ((u>=0) & (u<=nb-1) & (v>=0) & (v<=nr-1)).astype(np.uint8)
    keys, desc = cv2.SIFT_create().detectAndCompute(view, mask)
    points = np.asarray([k.pt for k in keys], dtype=float).reshape(-1, 2)
    return (points - [0., nr])*step, desc


def rigid_fit(a, b, w):
    """Return a weighted proper planar rigid fit and its squared residuals."""
    w = w / w.sum()
    m, n = w @ a, w @ b
    h = (a-m).T @ (w[:, None]*(b-n))
    dot, cross = np.trace(h), h[0, 1]-h[1, 0]
    if dot == cross == 0:
        return None
    theta = np.arctan2(cross, dot)
    c, s = np.cos(theta), np.sin(theta)
    rotated = a @ np.array([[c, s], [-s, c]])
    t = n - w @ rotated
    residual2 = np.sum((rotated+t-b)**2, axis=1)
    return (t[0], t[1], theta), residual2


def estimate_motion(a, b, step):
    """Estimate motion by GNC-GM, Yang et al. (2020), Remark 5.

    Args:
        a: Current matched points in metres.
        b: Previous matched points in metres, in matching order.
        step: Nominal sonar sampling pitch, metres.

    Returns:
        Pose or None, translation information eigenvalue ratio, effective pairs.
    """
    if not np.isfinite(step) or step <= 0:
        raise ValueError("invalid sampling pitch")
    if len(a) < 2 or not (np.isfinite(a).all() and np.isfinite(b).all()):
        return None, 0., 0.
    w = np.ones(len(a))
    fit = rigid_fit(a, b, w)
    if fit is None:
        return None, 0., 0.
    scale2 = max(step**2, 2*fit[1].max())
    while True:
        w = (scale2 / (scale2 + fit[1]))**2
        fit = rigid_fit(a, b, w)
        if fit is None:
            return None, 0., 0.
        if scale2 == step**2:
            break
        scale2 = max(step**2, scale2/1.4)

    # With unit point precision J=[I, R perp(a)], the two eigenvalues after
    # eliminating yaw are sum(w) and sum(w)*Var_w(a)/E_w[|a|^2].
    mean = (w @ a)/w.sum()
    second = w @ np.sum(a*a, axis=1)
    ratio = (w @ np.sum((a-mean)**2, axis=1))/second
    return fit[0], ratio, w.sum()**2/(w @ w)


def match_features(current, previous, step):
    """Match mutual descriptors, counting a multi-orientation point only once."""
    a, da = current
    b, db = previous
    if da is None or db is None:
        return None, 0., 0., 0
    matches = cv2.BFMatcher(cv2.NORM_L2, crossCheck=True).match(da, db)
    used_a, used_b, pairs = set(), set(), []
    for match in sorted(matches, key=lambda m: m.distance):
        x, y = tuple(a[match.queryIdx]), tuple(b[match.trainIdx])
        if x not in used_a and y not in used_b:
            used_a.add(x)
            used_b.add(y)
            pairs.append((x, y))
    xy = np.asarray(pairs, dtype=float).reshape(-1, 2, 2)
    return (*estimate_motion(xy[:, 0], xy[:, 1], step), len(pairs))
