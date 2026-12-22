"""Single-pass sonar front end. No files, run tags or truth inputs."""

from dataclasses import dataclass

import gtsam
import numpy as np
from stonefish_slam.core.sonar_gnc import sonar_features

from .geometry import first_return, heights, lift, project
from .matching import associate, rotation, solve
from .motion import optimize, samples


@dataclass
class Observation:
    navigation: gtsam.Pose2
    attitude: tuple
    features: tuple


@dataclass
class Measurement:
    relative_nav: tuple
    sonar: object
    loop_points: np.ndarray
    loop_features: tuple
    projection_stats: np.ndarray


def estimate(current, previous, seed, cfg):
    """One-to-one image matches, joint depth and a common heading residual."""
    obs = associate(
        current.features, [(previous.features, (0.0, 0.0, 0.0))], *cfg.resolution
    )
    area = (
        np.prod(np.ptp(previous.features[0], axis=0) + cfg.resolution[0])
        if obs
        else 0.0
    )
    current_pose, previous_pose = current.attitude, previous.attitude
    obs, raw = lift(obs, current_pose, previous_pose, cfg)

    def translation(p, q, weights):
        quadrature = samples(raw, current_pose, previous_pose, rotation(seed[2]), cfg)
        result, _ = optimize(*quadrature, weights, cfg.heading)
        return result[:2]

    motion = solve(obs, seed, area, raw, translation, cfg.navigation[0], cfg.heading)[0]
    if motion is None:
        return None
    # Same configured admissible motion as the original sequential matcher.
    delta = gtsam.Pose2(*seed).between(gtsam.Pose2(*motion))
    if (
        np.linalg.norm(delta.translation()) > cfg.max_translation
        or abs(delta.theta()) > cfg.max_rotation
    ):
        return None
    return motion


class SonarFrontend:
    def __init__(self, cfg):
        self.cfg = cfg
        self.sensor = first_return(cfg)
        self.previous = None

    def step(self, image, points, nav, drop, roll, pitch, depth):
        cfg = self.cfg
        if image.shape != (cfg.bins, cfg.beams):
            raise ValueError("Sonar image dimensions disagree with configuration")
        attitude = (drop, roll, pitch, depth)
        features = sonar_features(
            image, drop, (cfg.near, cfg.far), cfg.horizontal, cfg.tilt
        )
        current = Observation(gtsam.Pose2(*nav), attitude, features)
        seed = motion = None
        if self.previous is not None:
            relative = self.previous.navigation.between(current.navigation)
            seed = (relative.x(), relative.y(), relative.theta())
            motion = estimate(current, self.previous, seed, cfg)
        first = heights(image, attitude, self.sensor)
        leveled, cloud_stats = project(points, attitude, first, cfg)
        local, feature_stats = project(features[0], attitude, first, cfg)
        self.previous = current
        return Measurement(
            seed,
            motion,
            leveled,
            (local, features[1]),
            np.stack([cloud_stats, feature_stats]),
        )
