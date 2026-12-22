#!/usr/bin/env python3
"""Stereo registration backend of the camera place recognition (core/camera_place_recognition.py).

Where ``GroundRegistration`` remaps one image onto a level floor, this backend registers *learned stereo
features*: per keyframe a left and a right image go through the feature front end (``core/learned_features``
in the node; anything with ``extract`` / ``match`` / ``conditions`` here), their left/right matches that agree
in their image rows triangulate points, and a later keyframe's left features matched to the earlier keyframe's
give the pose by the visual odometry's stereo geometry (``core/stereo_registration.py``). No altitude, no floor
model and no scale ambiguity enter the registration.

The covariance is ``stereo_cov_scale`` x the bundle adjustment's (``loop.camera.stereo_cov_scale``). That scale
is not a measured noise level: it was fitted on two simulated recordings without ground truth (the geometric
mean of the two recordings' own fits, tracks/camera-stereo-loop.md §11.11) because the BA's covariance is
optimistic by a factor that changes from recording to recording and whose cause is not known (decision D1 of
tracks/stereo-loop-module-design.md).

The entry keeps, per keyframe, the left keypoints and descriptors (the later keyframes' matches need them), the
stereo frame (None when the right image is missing or too few pairs agree), the keyframe's level <- body at the
stereo image's instant and D, the body at that instant in the keyframe's — the D that carries this backend's
registration and its observed footprint to the keyframe.
"""

from collections import Counter

import gtsam
import numpy as np

from stonefish_slam.core.stereo_registration import register as register_pair
from stonefish_slam.core.stereo_registration import stereo_frame
from stonefish_slam.core.visual_odometry import inverse_depth


class StereoRegistration:
    """Registration backend: learned stereo features + the visual odometry's stereo geometry.

    Args:
        front: feature front end — ``extract(gray) -> Feats`` (kp (N, 2) float64, desc), ``match(fa, fb) ->
            (matches (K, 2) int32, scores)`` and ``conditions() -> dict`` (what its features depend on).
        cov_scale: ``loop.camera.stereo_cov_scale``, the BA covariance's multiplier.
    """

    method = 'stereo'

    def __init__(self, front, cov_scale: float):
        self.front = front
        self.cov_scale = float(cov_scale)
        self.rig = None
        self.rec = None
        self.count = Counter()     # why a keyframe has no stereo frame / a pair did not register

    def bind(self, rec) -> None:
        self.rec = rec

    def set_rig(self, rig) -> None:
        """The stereo CameraRig (intrinsics and the two mounts), known when the CameraInfo arrives."""
        if not rig.stereo:
            raise ValueError('stereo registration needs a stereo rig')
        self.rig = rig

    def prepare(self, gray, altitude, R_lb, D, stereo):
        """Extract once. The stereo image may have a different timestamp from the item."""
        fields = self.entry(None, stereo)
        reg = fields['reg']
        return self.footprint(fields), reg['D'] if reg is not None else None, fields

    def footprint(self, fields):
        """Horizontal extent of triangulated matches visible in both cameras."""
        reg = fields['reg']
        if reg is None or reg['frame'] is None:
            return None
        frame = reg['frame']
        T = frame['T_rl']
        with np.errstate(divide='ignore', invalid='ignore'):
            rays = inverse_depth(frame['uvl'], frame['uvr'], self.rig.K, self.rig.baseline, T)
        rays = rays[np.isfinite(rays).all(axis=1) & (rays[:, 2] > 0)]
        with np.errstate(over='ignore'):
            xyz = np.c_[rays[:, :2], np.ones(len(rays))] / rays[:, 2:3]
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        xyz = xyz[xyz @ T[2, :3] + T[2, 3] > 0]
        if not len(xyz):
            return None
        mount = self.rig.T_bc[0]
        body = xyz @ mount[:3, :3].T + mount[:3, 3]
        return body @ reg['R_lb'][:2].T

    def entry(self, floor, stereo=None) -> dict:
        """What this backend keeps for a keyframe. ``stereo``: dict(left, right (grey images; right None = missing),
        T_rl (``right_from_left``; None with a right image = no stereo frame, never a synchronous pair), R_lb (level <- body at that instant), D (gtsam.Pose2,
        that instant's body in the keyframe's)) or None (no stereo image for this keyframe: it can be neither
        A nor B of a pair)."""
        if stereo is None or self.rig is None:
            self.count['no_stereo_image'] += 1
            return dict(reg=None)
        feats = self.front.extract(stereo['left'])
        # ponytail: every keyframe keeps its left descriptors for good — 2048 x 256 x 4 B = 2 MiB each (about 2,000
        # keyframes an hour = 4 GiB; a ground entry is ~85 kB), with no cap. The descriptors' precision is not
        # lowered here: LightGlue's matches, and so the statistics measured offline (V00), would change.
        # Upgrade path: float16 descriptors or a cap / paging of old keyframes (or the left grey image alone, 0.3 MB,
        # extracted again per pair) — each changes the matches or the cost, so measure again (design §5, E2) first.
        frame = None
        if stereo['right'] is None:
            self.count['no_right_image'] += 1
        elif stereo['T_rl'] is None:
            self.count['no_relative_pose'] += 1     # never a synchronous pair assumed: no frame, the pair not attempted
        else:
            right = self.front.extract(stereo['right'])
            lr, _ = self.front.match(feats, right)
            frame = stereo_frame(feats.kp, right.kp, lr, self.rig.K, stereo['T_rl'])
            if frame is None:
                self.count['few_left_right_pairs'] += 1
        return dict(reg=dict(feats=feats, frame=frame, R_lb=np.asarray(stereo['R_lb'], np.float64), D=stereo['D']))

    def register(self, ei: dict, ej: dict):
        """(z_img, n, fit) of image i in image j (A = j, the stereo frame; B = i, its left keypoints). Three outcomes:
        registered (z, n inliers, fit = dict(B): the BA covariance, level frame); attempted and failed (None, 0,
        None) — the reason counted — which the null counts as 0 inliers; not attempted (None, None, None): a keyframe
        has no stereo input (no stereo image, no right image, no navigation pose, too few left-right pairs), so no
        registration was tried and the null must not count one (``CameraPlaceRecognition.add_null``)."""
        ri, rj = ei.get('reg'), ej.get('reg')
        if ri is None or rj is None or rj['frame'] is None:
            self.count['no_stereo'] += 1
            return None, None, None
        matches, _ = self.front.match(rj['feats'], ri['feats'])
        z, B, n, why = register_pair(rj['frame'], ri['feats'].kp, matches, self.rig, rj['R_lb'], ri['R_lb'])
        self.count[why] += 1
        return (None, 0, None) if z is None else (z, n, dict(B=B))

    def carry(self, entry: dict) -> gtsam.Pose2:
        return entry['reg']['D']

    def covariance(self, fit: dict, Ad: np.ndarray) -> np.ndarray:
        """stereo_cov_scale x the BA covariance, right perturbation of the keyframe by ``Ad`` = Ad(D_i)."""
        return self.cov_scale * (Ad @ fit['B'] @ Ad.T)

    def conditions(self) -> dict:
        """The method and the front end's (detector, matcher, weights): another one draws another null."""
        return dict(method=self.method, footprint='triangulated', **self.front.conditions())
