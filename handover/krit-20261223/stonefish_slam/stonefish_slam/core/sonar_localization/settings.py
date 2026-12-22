"""Immutable snapshot of resolved ROS parameters, with SI units downstream."""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Settings:
    bins: int
    beams: int
    near: float
    far: float
    horizontal: float
    vertical: float
    tilt: float
    training: int
    max_translation: float
    max_rotation: float
    prior: tuple
    navigation: tuple
    sonar: tuple
    heading: float

    @classmethod
    def from_parameters(cls, params):
        """Read resolved values, e.g. node.get_parameter(name).value."""
        get = params.__getitem__
        return cls(
            get("sonar.num_bins"),
            get("sonar.num_beams"),
            get("sonar.range_min"),
            get("sonar.range_max"),
            np.deg2rad(get("sonar.horizontal_fov")),
            np.deg2rad(get("sonar.vertical_fov")),
            np.deg2rad(get("sonar.sonar_tilt_deg")),
            get("CFAR.Ntc"),
            get("ssm.max_translation"),
            get("ssm.max_rotation"),
            tuple(get("slam_prior_noise")),
            tuple(get("slam_odom_noise")),
            tuple(get("slam_icp_noise")),
            get("odom_heading_sigma"),
        )

    def __post_init__(self):
        if not all(
            type(n) is int for n in (self.training, self.bins, self.beams)
        ) or not (
            0 < self.training < self.bins
            and self.beams > 1
            and 0 <= self.near < self.far
        ):
            raise ValueError("Invalid sonar sampling dimensions")
        for sigmas in (self.prior, self.navigation, self.sonar):
            if len(sigmas) != 3 or min(sigmas) <= 0 or not np.isfinite(sigmas).all():
                raise ValueError("Expected three positive finite noise sigmas")
        if self.navigation[0] != self.navigation[1]:
            raise ValueError(
                "Sequential correspondence assumes isotropic navigation translation"
            )
        scales = [
            self.max_translation,
            self.max_rotation,
            self.heading,
            self.horizontal,
            self.vertical,
            self.far,
        ]
        if not np.isfinite([*scales, self.tilt]).all() or min(scales) <= 0:
            raise ValueError(
                "Expected finite geometry, motion limits and an active heading model"
            )

    @property
    def resolution(self):
        return (self.far - self.near) / self.bins, self.horizontal / (self.beams - 1)

    @property
    def nav_precision(self):
        return np.array([(1.0 / s) ** 2 for s in self.navigation[:2]] + [0.0])

    @property
    def loop_geometry(self):
        return dict(
            horizontal_fov=self.horizontal,
            vertical_fov=self.vertical,
            tilt=self.tilt,
            range_min=self.near,
            range_max=self.far,
        )
