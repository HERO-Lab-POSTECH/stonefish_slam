"""
Localization Module

This module handles ICP-based scan matching, sequential scan matching (SSM)
and keyframe detection. Loop closure is core/loop_closure.py.

Extracted from slam_legacy.py during refactoring (2025-11-30).
"""

from __future__ import annotations

import cv2
import gtsam
import numpy as np
import time as time_pkg
from typing import Tuple, List, Optional, Union as TypingUnion
from scipy.optimize import shgo
from sklearn.covariance import MinCovDet

from stonefish_slam.core.types import (
    STATUS,
    Keyframe,
    InitializationResult,
    SMParams,
)
from stonefish_slam.core.factor_graph import FactorGraph
from stonefish_slam.cpp import pcl
from stonefish_slam.utils.sonar import OculusProperty
from stonefish_slam.utils.conversions import g2n, n2g
from stonefish_slam.utils.io import CodeTimer


def is_keyframe(criteria, frame: Keyframe, last: Optional[Keyframe]) -> bool:
    """Determine if a frame should be a keyframe.

    Criteria:
    - First frame is always keyframe
    - Reject if angular velocity too high (motion blur)
    - Must exceed minimum duration
    - Must exceed translation OR rotation threshold

    Only the two frames' stamps, dead-reckoning poses and twist are read, never the
    factor graph: slam.py decides on every frame as it arrives, while the keyframes
    already chosen may still be waiting to be processed (tracks/spread.md).

    Args:
        criteria: the thresholds — keyframe_duration, keyframe_duration_max,
            keyframe_translation, keyframe_rotation, keyframe_max_angular_vel (a
            Localization, or slam.py's own holder: mapping-only mode has no Localization)
        frame: Candidate keyframe
        last: the last keyframe chosen, None before the first

    Returns:
        True if frame should be added as keyframe
    """
    # First frame is always a keyframe
    if last is None:
        return True

    # Reject if angular velocity too high (motion blur prevention)
    if frame.twist is not None and criteria.keyframe_max_angular_vel > 0.0:
        if abs(frame.twist.angular.z) > criteria.keyframe_max_angular_vel:
            return False

    # Check time duration (ROS2: Time has sec and nanosec fields)
    frame_time_ns = frame.time.sec * 1e9 + frame.time.nanosec
    current_time_ns = last.time.sec * 1e9 + last.time.nanosec
    duration_ns = frame_time_ns - current_time_ns
    keyframe_duration_ns = criteria.keyframe_duration.nanoseconds
    if duration_ns < keyframe_duration_ns:
        return False

    # Force keyframe when maximum duration exceeded (keeps cadence steady
    # in slow segments where translation/rotation thresholds never trip)
    if criteria.keyframe_duration_max is not None:
        if duration_ns >= criteria.keyframe_duration_max.nanoseconds:
            return True

    # Check translation and rotation
    dr_odom = last.dr_pose.between(frame.dr_pose)
    translation = np.linalg.norm(dr_odom.translation())
    rotation = abs(dr_odom.theta())

    return (
        translation > criteria.keyframe_translation
        or rotation > criteria.keyframe_rotation
    )


class Localization:
    """Handles ICP-based localization and scan matching."""

    def __init__(self, factor_graph: FactorGraph):
        """Initialize localization module.

        Args:
            factor_graph: Reference to FactorGraph instance
        """
        # Dependency injection
        self.fg = factor_graph

        # Sonar configuration
        self.oculus = OculusProperty()

        # ICP instances
        self.icp = pcl.ICP()
        self.icp_ssm = pcl.ICP()

        # Keyframe criteria
        self.keyframe_duration = None
        self.keyframe_duration_max = None  # None = no forced-keyframe cadence
        self.keyframe_translation = None
        self.keyframe_rotation = None
        # 모션블러 배제 임계 [rad/s]. 0 = 끔.
        # 2026-09-02 까지 이 조건은 죽어 있었다 — slam.py 가 is_keyframe() 를 부른 뒤에야
        # frame.twist 를 대입해서 항상 None 이었다(PLAN-PHASE2 §하네스 구축 중 나온 결함).
        self.keyframe_max_angular_vel = 0.0

        # Current (non-key) frame
        self.current_frame: Keyframe = None

        # Point cloud parameters
        self.point_resolution = 0.5
        self.point_noise = 0.5

        # Scan matching parameters
        self.ssm_params = SMParams()
        self.ssm_params.initialization = True
        self.ssm_params.initialization_params = 50, 1, 0.01
        self.ssm_params.min_st_sep = 1
        self.ssm_params.min_points = 50
        self.ssm_params.max_translation = 2.0
        self.ssm_params.max_icp_move = 0.0   # m; 0 = off. gate_icp_move 참조
        self.ssm_params.max_rotation = np.pi / 6
        self.ssm_params.target_frames = 3
        self.ssm_params.cov_samples = 0
        self.ssm_params.enable = True

        # I1 계측 카운터. 아래 조기 반환은 경고 없이 일어나므로,
        # 이 값이 키프레임 총수와 같으면 "icp 0%" 의 원인이
        # 알고리즘이 아니라 **설정**임이 확정된다. slam.py 가 읽어 요약에 싣는다.
        self.ssm_disabled_count = 0

        # Noise model sigmas (set externally)
        self.odom_sigmas = None
        self.icp_odom_sigmas = None

        # Debug flags
        self.save_fig = False
        self.save_data = False

    @staticmethod
    def gate_icp_move(initial: gtsam.Pose2, estimated: gtsam.Pose2, max_move: float):
        """ICP 결과가 시드에서 max_move(m) 보다 멀리 갔으면 시드를 돌려준다.

        tilt 30° 의 바닥 반사 띠는 전진 이동에 거의 불변이라 ICP 가 띠를 따라 미끄러져
        전진 노름을 무너뜨린다 — shallow 34 런 11,881 스텝에서 시드 대비 0.3 m 초과
        이동의 90% 가 노름 하한만으로도 시드보다 나빴다(finding/044). 시드는 FFT 결과라
        (seed_dr=0) 되돌려도 DR 궤적이 되지 않는다. max_move <= 0 이면 끈다.

        Returns (transform, move, rejected).
        """
        move = float(np.linalg.norm(initial.between(estimated).translation()))
        if max_move > 0 and move > max_move:
            return initial, move, True
        return estimated, move, False

    def is_keyframe(self, frame: Keyframe, last: Optional[Keyframe]) -> bool:
        """The module's is_keyframe(), with this Localization's thresholds."""
        return is_keyframe(self, frame, last)

    def compute_icp(
        self,
        source_points: np.ndarray,
        target_points: np.ndarray,
        guess: gtsam.Pose2 = gtsam.Pose2(),
    ) -> Tuple[str, gtsam.Pose2]:
        """Compute standard ICP alignment.

        Args:
            source_points: Source point cloud [N x 2]
            target_points: Target point cloud [M x 2]
            guess: Initial transformation guess

        Returns:
            Tuple of (status_message, estimated_transform)
        """
        source_points = np.array(source_points, np.float32)
        target_points = np.array(target_points, np.float32)

        guess_matrix = guess.matrix()
        message, T = self.icp.compute(source_points, target_points, guess_matrix)

        # Parse result
        x, y = T[:2, 2]
        theta = np.arctan2(T[1, 0], T[0, 0])

        return message, gtsam.Pose2(x, y, theta)

    def compute_icp_with_cov(
        self,
        source_points: np.ndarray,
        target_points: np.ndarray,
        guesses: List[gtsam.Pose2],
    ) -> Tuple[str, gtsam.Pose2, np.ndarray, np.ndarray]:
        """Compute ICP with covariance estimation.

        Uses multiple initial guesses and robust covariance estimation.

        Args:
            source_points: Source point cloud
            target_points: Target point cloud
            guesses: List of initial transformation guesses

        Returns:
            Tuple of (message, transform, covariance, sample_transforms)
        """
        source_points = np.array(source_points, np.float32)
        target_points = np.array(target_points, np.float32)

        sample_transforms = []
        start = time_pkg.time()

        for g in guesses:
            g_matrix = g.matrix()
            message, T = self.icp.compute(source_points, target_points, g_matrix)

            if message == "success":
                x, y = T[:2, 2]
                theta = np.arctan2(T[1, 0], T[0, 0])
                sample_transforms.append((x, y, theta))

            # Enforce maximum runtime (2 seconds)
            if time_pkg.time() - start >= 2.0:
                break

        sample_transforms = np.array(sample_transforms)
        if len(sample_transforms) < 5:
            return "Too few samples for covariance computation", None, None, None

        # Robust covariance estimation (handles outliers)
        try:
            fcov = MinCovDet(store_precision=False, support_fraction=0.8).fit(
                sample_transforms
            )
        except (ValueError, np.linalg.LinAlgError):
            # LinAlgError is NOT a ValueError subclass — a singular scatter
            # matrix propagated straight out of the ROS2 callback.
            return "Failed to calculate covariance", None, None, None

        # Extract mean and covariance
        m = n2g(fcov.location_, "Pose2")
        cov = fcov.covariance_

        # Unrotate covariance to local frame
        R = m.rotation().matrix()
        cov[:2, :] = R.T.dot(cov[:2, :])
        cov[:, :2] = cov[:, :2].dot(R)

        # Ensure covariance not smaller than default
        default_cov = np.diag(self.icp_odom_sigmas) ** 2
        if np.linalg.det(cov) < np.linalg.det(default_cov):
            cov = default_cov

        return "success", m, cov, sample_transforms

    def get_overlap(
        self,
        source_points: np.ndarray,
        target_points: np.ndarray,
        source_pose: gtsam.Pose2 = None,
        target_pose: gtsam.Pose2 = None,
        return_indices: bool = False,
    ) -> TypingUnion[int, Tuple[int, np.ndarray]]:
        """Compute overlap between point clouds.

        Args:
            source_points: Source point cloud
            target_points: Target point cloud
            source_pose: Optional source transformation
            target_pose: Optional target transformation
            return_indices: If True, return matched indices

        Returns:
            Number of overlapping points, or (count, indices) if return_indices=True
        """
        if source_pose:
            source_points = Keyframe.transform_points(source_points, source_pose)
        if target_pose:
            target_points = Keyframe.transform_points(target_points, target_pose)

        indices, dists = pcl.match(target_points, source_points, 1, self.point_noise)

        if return_indices:
            return np.sum(indices != -1), indices
        else:
            return np.sum(indices != -1)

    def get_matching_cost_subroutine1(
        self,
        source_points: np.ndarray,
        source_pose: gtsam.Pose2,
        target_points: np.ndarray,
        target_pose: gtsam.Pose2,
        source_pose_cov: np.ndarray = None,
    ) -> Tuple[callable, list]:
        """Create cost function for global scan matching.

        Grid-based matching cost computation for initialization.

        Args:
            source_points: Source point cloud
            source_pose: Source pose
            target_points: Target point cloud
            target_pose: Target pose
            source_pose_cov: Source covariance

        Returns:
            Tuple of (optimization_function, pose_samples_list)
        """
        pose_samples = []

        # Create grid for target points
        xmin, ymin = np.min(target_points, axis=0) - 2 * self.point_noise
        xmax, ymax = np.max(target_points, axis=0) + 2 * self.point_noise
        resolution = self.point_noise / 10.0
        xs = np.arange(xmin, xmax, resolution)
        ys = np.arange(ymin, ymax, resolution)
        target_grids = np.zeros((len(ys), len(xs)), np.uint8)

        # Populate grid
        r = np.int32(np.round((target_points[:, 1] - ymin) / resolution))
        c = np.int32(np.round((target_points[:, 0] - xmin) / resolution))
        r = np.clip(r, 0, target_grids.shape[0] - 1)
        c = np.clip(c, 0, target_grids.shape[1] - 1)
        target_grids[r, c] = 255

        # Dilate grid to account for point noise
        dilate_hs = int(np.ceil(self.point_noise / resolution))
        dilate_size = 2 * dilate_hs + 1
        kernel = cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE, (dilate_size, dilate_size), (dilate_hs, dilate_hs)
        )
        target_grids = cv2.dilate(target_grids, kernel)

        def subroutine(x: np.ndarray) -> float:
            """Optimization subroutine for scipy.shgo.

            Args:
                x: Pose delta [dx, dy, dtheta]

            Returns:
                Matching cost (negative overlap count)
            """
            delta = n2g(x, "Pose2")
            sample_source_pose = source_pose.compose(delta)
            sample_transform = target_pose.between(sample_source_pose)

            points = Keyframe.transform_points(source_points, sample_transform)
            r = np.int32(np.round((points[:, 1] - ymin) / resolution))
            c = np.int32(np.round((points[:, 0] - xmin) / resolution))
            inside = (
                (0 <= r)
                & (r < target_grids.shape[0])
                & (0 <= c)
                & (c < target_grids.shape[1])
            )

            cost = -np.sum(target_grids[r[inside], c[inside]] > 0)
            pose_samples.append(np.r_[g2n(sample_source_pose), cost])

            return cost

        return subroutine, pose_samples

    def initialize_sequential_scan_matching(
        self, keyframe: Keyframe
    ) -> InitializationResult:
        """Initialize sequential scan matching with global optimization.

        Args:
            keyframe: Current keyframe to match

        Returns:
            Initialization result with global ICP estimate
        """
        ret = InitializationResult()
        ret.status = STATUS.SUCCESS
        ret.status.description = None

        # Setup source and target
        ret.source_key = self.fg.current_key
        ret.target_key = self.fg.current_key - 1
        ret.source_pose = keyframe.pose
        ret.target_pose = self.fg.current_keyframe.pose

        # Accumulate points from previous k frames
        ret.source_points = keyframe.points
        target_frames = range(self.fg.current_key)[-self.ssm_params.target_frames:]
        ret.target_points = self.get_points(target_frames, ret.target_key)
        ret.cov = np.diag(self.odom_sigmas)

        # Check if SSM is enabled
        if not self.ssm_params.enable:
            self.ssm_disabled_count += 1   # I1
            ret.status = STATUS.NOT_ENOUGH_POINTS
            ret.status.description = f"SSM disabled"
            return ret

        # Validate source points
        if len(ret.source_points) < self.ssm_params.min_points:
            ret.status = STATUS.NOT_ENOUGH_POINTS
            ret.status.description = f"source points {len(ret.source_points)}"
            return ret

        # Validate target points
        if len(ret.target_points) < self.ssm_params.min_points:
            ret.status = STATUS.NOT_ENOUGH_POINTS
            ret.status.description = f"target points {len(ret.target_points)}"
            return ret

        # Global initialization
        if not self.ssm_params.initialization:
            return ret

        with CodeTimer("SLAM - sequential scan matching - sampling"):
            # Define search bounds
            pose_stds = np.array([self.odom_sigmas]).T
            pose_bounds = 5.0 * np.c_[-pose_stds, pose_stds]

            # Create cost function
            subroutine, pose_samples = self.get_matching_cost_subroutine1(
                ret.source_points,
                ret.source_pose,
                ret.target_points,
                ret.target_pose,
                ret.cov,
            )

            # Optimize with scipy.shgo
            result = shgo(
                func=subroutine,
                bounds=pose_bounds,
                n=self.ssm_params.initialization_params[0],
                iters=self.ssm_params.initialization_params[1],
                sampling_method="sobol",
                minimizer_kwargs={
                    "options": {"ftol": self.ssm_params.initialization_params[2]}
                },
            )

        if result.success:
            ret.source_pose_samples = np.array(pose_samples)
            ret.estimated_source_pose = ret.source_pose.compose(n2g(result.x, "Pose2"))
            ret.status.description = f"matching cost {result.fun:.2f}"

            if self.save_data:
                ret.save(f"step-{self.fg.current_key}-ssm-sampling.npz")
        else:
            ret.status = STATUS.INITIALIZATION_FAILURE
            ret.status.description = result.message

        return ret

    def get_points(
        self, frames: list = None, ref_frame: TypingUnion[int, gtsam.Pose2] = None, return_keys: bool = False
    ) -> np.ndarray:
        """Get accumulated point cloud from keyframes.

        Args:
            frames: List of keyframe indices (None = all)
            ref_frame: Reference frame (int index or gtsam.Pose2)
            return_keys: If True, append keyframe index to each point

        Returns:
            Point cloud array [N x 2] or [N x 3] if return_keys=True
        """
        if frames is None:
            frames = range(self.fg.current_key)

        if ref_frame is not None:
            if isinstance(ref_frame, gtsam.Pose2):
                ref_pose = ref_frame
            else:
                ref_pose = self.fg.keyframes[ref_frame].pose

        if return_keys:
            all_points = [np.zeros((0, 3), np.float32)]
        else:
            all_points = [np.zeros((0, 2), np.float32)]

        for key in frames:
            if ref_frame is not None:
                points = self.fg.keyframes[key].points
                pose = self.fg.keyframes[key].pose
                transf = ref_pose.between(pose)
                transf_points = Keyframe.transform_points(points, transf)
            else:
                transf_points = self.fg.keyframes[key].transf_points

            if return_keys:
                transf_points = np.c_[
                    transf_points, key * np.ones((len(transf_points), 1))
                ]
            all_points.append(transf_points)

        all_points = np.concatenate(all_points)

        if return_keys:
            return pcl.downsample(
                all_points[:, :2], all_points[:, (2,)], self.point_resolution
            )
        else:
            return pcl.downsample(all_points, self.point_resolution)
