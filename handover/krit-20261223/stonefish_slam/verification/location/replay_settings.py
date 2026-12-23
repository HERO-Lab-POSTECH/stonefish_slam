"""Offline fixture for the recorded measurements, outside the streaming package."""

from pathlib import Path

import yaml
from stonefish_slam.core.sonar_localization import Settings


def parameters():
    def load(name):
        return yaml.safe_load((Path("/code/config") / name).read_text())["/**"][
            "ros__parameters"
        ]

    raw = load("slam.yaml")
    p = {k: v for k, v in raw.items() if not isinstance(v, dict)}
    for group in ("sonar", "CFAR", "loop", "ssm"):
        p.update(
            {
                group + "." + k: v
                for k, v in raw[group].items()
                if not isinstance(v, dict)
            }
        )
    # Only the active AHRS sigma. Do not enable fused SSM.
    p["odom_heading_sigma"] = load("sim_eval_fusion.yaml")["odom_heading_sigma"]
    return p


def profile():
    p = parameters()
    options = dict(
        confidence=p["loop.confidence"],
        pcm_window=p["loop.pcm_window"],
        source_frames=p["loop.source_frames"],
        null_per_attempt=p["loop.null_per_attempt"],
        cov_scale=p["loop.covariance_scale"],
        min_pcm=None,
    )
    return Settings.from_parameters(p), options
