"""
Factor Graph Management Module

This module handles GTSAM factor graph operations and keyframe management.
Loop closure (candidates, verification, PCM) is core/loop_closure.py; it inserts
its factors through add_icp_factor(robust=True) and uses find_cliques.

Extracted from slam_legacy.py during refactoring (2025-11-30).
"""

from __future__ import annotations

import logging

import gtsam
import numpy as np
from typing import List
from collections import defaultdict

from stonefish_slam.core.types import Keyframe
from stonefish_slam.utils.conversions import L, X


def _seconds(t) -> float:
    """Seconds from a builtin_interfaces Time, an rclpy Time or a number."""
    if hasattr(t, 'sec'):
        return t.sec + t.nanosec * 1e-9
    if hasattr(t, 'nanoseconds'):
        return t.nanoseconds * 1e-9
    return float(t)


class FactorGraph:
    """Manages GTSAM factor graph and keyframes."""

    def __init__(self):
        """Initialize the factor graph manager."""

        # GTSAM components
        self.isam_params = gtsam.ISAM2Params()
        self.isam = gtsam.ISAM2(self.isam_params)
        self.graph = gtsam.NonlinearFactorGraph()
        self.values = gtsam.Values()

        # Keyframe storage (single source of truth)
        self.keyframes: List[Keyframe] = []

        # Noise models (initialized externally via configure())
        self.prior_model = None
        self.odom_model = None
        self.icp_odom_model = None

        # How many trailing keyframes get their pose refreshed from ISAM2 each
        # tick. <= 0 refreshes the whole history (O(N) per update).
        self.pose_refresh_window = 10

        # 계측 (I7) — PCM 이 실제로 그래프에 넣은 루프 팩터 수(core/loop_closure.py 가 센다).
        # 판정에 쓰이지 않는다.
        self.pcm_inserted_count = 0

        # Heading-bias state (core/heading_bias.py), set by the node when heading_bias.enable; None = off,
        # every method below then runs as before.
        self.heading_bias = None

        # Robust cost parameter for loop closure factors only.
        # Cauchy kernel: c=3.0 means "down-weight at ~3σ" (conservative).
        self.robust_loop_c: float = 3.0

        # ---- Semantic landmarks (object detections as BearingRange factors) ----
        # Committed landmarks: j -> {'cls', 'pos' (world x,y), 'n_obs'}. Only
        # written after ISAM2 accepts the update that introduced them, so a
        # failed tick cannot leave a landmark id that no variable backs.
        self.landmarks: dict = {}
        # Landmarks introduced in the current, not-yet-pushed batch.
        self.pending_landmarks: dict = {}
        self.next_landmark_id: int = 0
        # Same class within this radius (m) is taken to be the same object.
        self.landmark_assoc_radius: float = 3.0
        # [bearing_sigma_rad, range_sigma_m] — the order BearingRange2D expects.
        # Deliberately loose: the landmark is meant to record that a detection
        # was used, not to pull the trajectory.
        self.landmark_sigmas: np.ndarray = np.array([np.radians(10.0), 1.0])
        # Cauchy c for landmark factors. Independent of robust_loop_c: a false
        # detection and a false loop closure are different failure rates.
        self.robust_landmark_c: float = 3.0

    @property
    def current_key(self) -> int:
        """Get the number of keyframes in the graph.

        Returns:
            int: Number of keyframes
        """
        return len(self.keyframes)

    @property
    def current_keyframe(self) -> Keyframe:
        """Get the most recent keyframe.

        Returns:
            Keyframe: The last keyframe in the list
        """
        return self.keyframes[-1]

    def set_noise_models(self, prior_model, odom_model, icp_odom_model):
        """Set noise models for factors.

        Args:
            prior_model: Prior factor noise model
            odom_model: Odometry factor noise model
            icp_odom_model: ICP odometry factor noise model
        """
        self.prior_model = prior_model
        self.odom_model = odom_model
        self.icp_odom_model = icp_odom_model

    def add_prior_factor(self, keyframe: Keyframe) -> None:
        """Add prior factor for the first keyframe.

        Args:
            keyframe: Initial keyframe
        """
        pose = keyframe.pose
        factor = gtsam.PriorFactorPose2(X(0), pose, self.prior_model)
        self.graph.add(factor)
        self.values.insert(X(0), pose)
        hb = self.heading_bias
        if hb is not None:   # the bias variable starts with the first keyframe: its value 0 and its prior
            hb.observe_keyframe(0, keyframe.dr_pose, _seconds(keyframe.time))
            if hb.state:
                self.values.insert(hb.key, hb.initial_value())
                self.graph.add(hb.prior_factor())

    def add_odometry_factor(self, keyframe: Keyframe, noise_model=None,
                            insert_value: bool = True) -> None:
        """Add odometry factor between current and previous keyframe.

        Args:
            keyframe: Current keyframe
            noise_model: overrides `self.odom_model` (e.g. a covariance from the
                navigation sensor's noise model); None keeps the fixed model.
            insert_value: False when another factor (the ICP one) already
                inserted the initial value of this keyframe — the odometry
                factor is then fused with it rather than replacing it.
        """
        # Compute odometry from dead reckoning
        dr_odom = self.keyframes[-1].pose.between(keyframe.pose)

        # Add factor
        factor = gtsam.BetweenFactorPose2(
            X(self.current_key - 1),
            X(self.current_key),
            dr_odom,
            self.odom_model if noise_model is None else noise_model
        )
        self.graph.add(factor)
        if insert_value:
            self.values.insert(X(self.current_key), keyframe.pose)

    def add_heading_factor(self, keyframe: Keyframe, sigma: float, odometry_noise=None) -> None:
        """Unary factor on the heading of the newest keyframe at the navigation's absolute
        heading (keyframe.dr_pose), standard deviation `sigma` rad; position left free
        (zero precision on x and y).

        With the heading-bias state (self.heading_bias) the keyframe is first handed to it with the
        increment factor's noise model just added (``odometry_noise``, None = the fixed odom_model), and
        the factor becomes its two-key heading factor on (X(k), Theta) — the same factor at Theta = 0.
        """
        hb = self.heading_bias
        if hb is not None:
            hb.observe_keyframe(self.current_key, keyframe.dr_pose, _seconds(keyframe.time),
                                hb.position_cov(self.odom_model if odometry_noise is None else odometry_noise))
            if hb.state:
                self.graph.add(hb.heading_factor(self.current_key))
                return
        model = gtsam.noiseModel.Diagonal.Precisions(np.array([0.0, 0.0, 1.0 / sigma ** 2]))
        self.graph.add(gtsam.PriorFactorPose2(
            X(self.current_key), gtsam.Pose2(0.0, 0.0, keyframe.dr_pose.theta()), model))

    def add_icp_factor(
        self,
        source_key: int,
        target_key: int,
        transform: gtsam.Pose2,
        cov: np.ndarray = None,
        robust: bool = False,
        robust_c: float = None,
        insert_value: bool = False,
    ) -> None:
        """Add ICP-based constraint factor.

        Args:
            source_key: Source keyframe index
            target_key: Target keyframe index
            transform: Relative transform from ICP
            cov: Covariance matrix (if None, uses default)
            robust: If True, wrap noise model with Cauchy robust kernel.
                    Should be True only for loop closure factors (core/loop_closure.py).
            robust_c: Cauchy constant for a sequential-matching factor
                    (ssm.icp_robust_c); takes precedence over `robust`.
            insert_value: True when this factor alone links the new keyframe (ssm.sequential
                    'sonar_main'): its initial value is the target keyframe's pose composed with
                    `transform`. False (loops, fused) leaves the value to another factor.

        With the heading-bias state (self.heading_bias.state) a sequential factor (not a loop's)
        constrains the translation only, its rotation marginalised (HeadingBiasModel.translation_only):
        Theta learns from its prior and the loops, not from the sequential rotations.
        """
        # Select noise model
        hb = self.heading_bias
        if hb is not None and hb.state and (robust_c is not None or not robust):
            base = hb.translation_only(cov if cov is not None else self.icp_odom_model.covariance())
            noise_model = base if robust_c is None else gtsam.noiseModel.Robust.Create(
                gtsam.noiseModel.mEstimator.Cauchy.Create(robust_c), base)
        elif robust_c is not None:
            # Sequential matching with its own Cauchy kernel (ssm.icp_robust_c);
            # also wraps the fixed model when no covariance is given.
            base = self.create_full_noise_model(cov) if cov is not None else self.icp_odom_model
            noise_model = gtsam.noiseModel.Robust.Create(
                gtsam.noiseModel.mEstimator.Cauchy.Create(robust_c), base)
        elif cov is not None:
            if robust:
                noise_model = self.create_robust_full_noise_model(cov)
            else:
                noise_model = self.create_full_noise_model(cov)
        else:
            noise_model = self.icp_odom_model

        # Add factor
        factor = gtsam.BetweenFactorPose2(
            X(target_key),
            X(source_key),
            transform,
            noise_model
        )
        self.graph.add(factor)
        if insert_value:
            self.values.insert(X(source_key), self.keyframes[target_key].pose.compose(transform))

    def create_landmark_noise_model(self) -> gtsam.noiseModel.Robust:
        """Robust noise model for a semantic landmark observation.

        `create_robust_full_noise_model` cannot be reused: it takes a
        covariance matrix and hardcodes `self.robust_loop_c`, while a landmark
        measurement is a (bearing, range) pair with its own sigmas and its own
        robust parameter.

        Returns:
            gtsam.noiseModel.Robust: Cauchy(robust_landmark_c) over a diagonal
            model with `self.landmark_sigmas`.
        """
        model = gtsam.noiseModel.Diagonal.Sigmas(self.landmark_sigmas)
        robust = gtsam.noiseModel.mEstimator.Cauchy.Create(self.robust_landmark_c)
        return gtsam.noiseModel.Robust.Create(robust, model)

    def _associate_landmark(self, cls: int, world_guess: np.ndarray):
        """Nearest committed-or-pending landmark of the same class, if close.

        Args:
            cls (int): detection class index.
            world_guess (np.ndarray): (2,) world position the observation implies.

        Returns:
            int | None: the landmark id to reuse, or None to mint a new one.
        """
        best_id, best_d = None, self.landmark_assoc_radius
        for j, meta in list(self.landmarks.items()) + list(self.pending_landmarks.items()):
            if meta['cls'] != cls:
                continue
            d = float(np.linalg.norm(np.asarray(meta['pos']) - world_guess))
            if d <= best_d:
                best_id, best_d = j, d
        return best_id

    def add_landmark_factor(self, pose_key: int, cls: int, bearing: float,
                            rng: float, world_guess: np.ndarray) -> tuple:
        """Constrain a pose by an object detection.

        This is where the detection result actually enters the estimator: the
        factor sits in the same graph as the ICP and odometry factors and is
        optimized with them.

        Args:
            pose_key (int): index of the keyframe the detection belongs to
                (the X symbol it will be attached to).
            cls (int): detection class index; only same-class landmarks associate.
            bearing (float): measured bearing, radians in the sonar/base frame.
            rng (float): measured range, metres.
            world_guess (np.ndarray): (2,) initial world position for a new
                landmark — ignored when an existing one is reused.

        Returns:
            tuple: `(landmark_id, is_new)`.
        """
        world_guess = np.asarray(world_guess, dtype=np.float64).reshape(2)

        j = self._associate_landmark(cls, world_guess)
        is_new = j is None
        if is_new:
            j = self.next_landmark_id
            self.next_landmark_id += 1
            self.pending_landmarks[j] = {'cls': int(cls), 'pos': world_guess, 'n_obs': 0}

        # Insert the variable only once. A second insert of the same key raises,
        # and two detections in one tick can associate to the same new landmark.
        # valueExists is an O(1) theta_ lookup; calculateEstimate() would
        # re-solve the whole Bayes tree once per detection.
        if not self.values.exists(L(j)) and not self.isam.valueExists(L(j)):
            self.values.insert(L(j), world_guess)

        self.graph.add(gtsam.BearingRangeFactor2D(
            X(pose_key), L(j), gtsam.Rot2(float(bearing)), float(rng),
            self.create_landmark_noise_model()))

        meta = self.pending_landmarks.get(j) or self.landmarks.get(j)
        # Counts factors built, ISAM2 failures included; the authoritative
        # "was it used" number is slam.py's landmark_factors_added counter.
        meta['n_obs'] += 1
        return j, is_new

    def _default_covariance(self) -> np.ndarray:
        """Covariance to stand in for a marginal GTSAM could not compute.

        Returns:
            np.ndarray: 3x3 covariance from the odometry noise model, or a
            conservative identity when noise models have not been set yet.
        """
        if self.odom_model is not None:
            return np.asarray(self.odom_model.covariance())
        return np.eye(3)

    def update_graph(self, keyframe: Keyframe = None) -> bool:
        """Update ISAM2 with new factors and optimize.

        Args:
            keyframe: Optional keyframe to add before optimization

        Returns:
            False when the ISAM2 update failed and its pending factors were dropped.
        """
        # Add new keyframe if provided
        if keyframe:
            self.keyframes.append(keyframe)

        # Push factors to ISAM2.
        #
        # A degenerate linearization makes GTSAM raise (IndeterminantLinear-
        # SystemException surfaces as RuntimeError through the pybind layer),
        # which would otherwise kill the node mid-mission. Catching it is only
        # half the fix: the pending graph/values MUST still be cleared, or the
        # offending factors stay queued and every later keyframe re-pushes them,
        # leaving ISAM2 permanently failing for the rest of the node's life.
        # Hence the finally — the clear happens on both paths.
        try:
            self.isam.update(self.graph, self.values)
        except RuntimeError as e:
            logging.error("[FactorGraph] ISAM2 update failed, skipping this tick "
                          "(pending factors dropped): %s", e)
            # The keyframe was appended above and keeps its dead-reckoning pose.
            # Give it a covariance too — add_icp_factor has a None guard, but
            # leaving None here would silently degrade every loop closure the
            # frame takes part in.
            if self.keyframes and self.keyframes[-1].cov is None:
                self.keyframes[-1].cov = self._default_covariance()
            # Drop the metadata for landmarks this tick introduced. Measured
            # 2026-09-02: a failed update still leaves the variable in the
            # estimate (and re-inserting the same key then raises "key already
            # exists"), so the id must never be reused — which is why
            # next_landmark_id only ever moves forward and add_landmark_factor
            # checks exists() before inserting. What is left behind is an
            # orphan variable with no metadata and no further factors.
            self.pending_landmarks.clear()
            return False
        finally:
            self.graph.resize(0)
            self.values.clear()

        # The update took, so the landmarks it introduced are real now.
        if self.pending_landmarks:
            self.landmarks.update(self.pending_landmarks)
            self.pending_landmarks.clear()

        # Update keyframe poses — only the most recent window each tick (a loop
        # closure refreshes every keyframe itself, core/loop_closure.py).
        # Full-history refresh is O(N) per update and was measured dominating
        # the callback on long real-data runs; ISAM2 rarely moves old poses
        # without loop closures. pose_refresh_window <= 0 restores the
        # full-history refresh for consumers that need always-fresh poses.
        values = self.isam.calculateEstimate()
        # Keyframe count, NOT values.size(): landmarks share the Values, so
        # size() overshoots the pose count the moment a detection is used and
        # atPose2(X(size-1)) then asks for a key that does not exist.
        n = len(self.keyframes)
        window = self.pose_refresh_window
        start_idx = 0 if window <= 0 else max(0, n - window)
        for x in range(start_idx, n):
            if not values.exists(X(x)):
                # A keyframe whose update was dropped (see the except above)
                # has no variable. Skipping keeps its dead-reckoning pose.
                continue
            self.keyframes[x].update(values.atPose2(X(x)))

        # Refresh landmark positions from the optimized estimate so the
        # association radius is measured against current values.
        for j, meta in self.landmarks.items():
            if values.exists(L(j)):
                meta['pos'] = np.asarray(values.atPoint2(L(j)), dtype=np.float64)

        # Update latest covariance. A marginal can be indeterminate even when
        # the update above succeeded; leaving cov as None then breaks the loop
        # module's covariance algebra later, so substitute the odometry noise
        # model's own covariance rather than propagating a None.
        hb = self.heading_bias
        try:
            if hb is not None and hb.state:
                if values.exists(hb.key):
                    hb.theta_hat = np.asarray(values.atVector(hb.key), dtype=np.float64)
                try:
                    # the pose's spread given Theta (today's meaning) and Theta's marginal (the gate's P_Theta)
                    cov, hb.P_theta = hb.conditional_marginal(self.isam, X(n - 1))
                except (RuntimeError, IndexError) as e:
                    # the batch solve failed where ISAM2's own marginal may not: that one (it holds the
                    # bias part — the conservative side); P_Theta keeps its last value; counted
                    hb.marginal_fallback += 1
                    logging.warning("[FactorGraph] Theta-conditional marginal of X(%d) failed (%d so far), "
                                    "using ISAM2's marginal: %s", n - 1, hb.marginal_fallback, e)
                    cov = self.isam.marginalCovariance(X(n - 1))
            else:
                cov = self.isam.marginalCovariance(X(n - 1))
        except (RuntimeError, IndexError) as e:
            # IndexError is not redundant: after a failed update the variable is
            # in theta_ but may never have been eliminated, and GTSAM then
            # raises "Requested the BayesTree clique for a key that is not in
            # the BayesTree" rather than the indeterminate-system RuntimeError.
            cov = self._default_covariance()
            logging.warning("[FactorGraph] marginalCovariance(X(%d)) failed, using the "
                            "odometry noise model instead: %s", n - 1, e)
        if values.exists(X(n - 1)):
            self.keyframes[-1].update(values.atPose2(X(n - 1)), cov)
        return True

    def find_cliques(self, G: defaultdict):
        """Find all maximal cliques in undirected graph.

        Bron-Kerbosch algorithm implementation.

        Args:
            G: Adjacency list representation of graph

        Yields:
            List of nodes forming a maximal clique
        """
        if len(G) == 0:
            return

        adj = {u: {v for v in G[u] if v != u} for u in G}
        Q = [None]

        subg = set(G)
        cand = set(G)
        u = max(subg, key=lambda u: len(cand & adj[u]))
        ext_u = cand - adj[u]
        stack = []

        try:
            while True:
                if ext_u:
                    q = ext_u.pop()
                    cand.remove(q)
                    Q[-1] = q
                    adj_q = adj[q]
                    subg_q = subg & adj_q
                    if not subg_q:
                        yield Q[:]
                    else:
                        cand_q = cand & adj_q
                        if cand_q:
                            stack.append((subg, cand, ext_u))
                            Q.append(None)
                            subg = subg_q
                            cand = cand_q
                            u = max(subg, key=lambda u: len(cand & adj[u]))
                            ext_u = cand - adj[u]
                else:
                    Q.pop()
                    subg, cand, ext_u = stack.pop()
        except IndexError:
            pass

    @staticmethod
    def create_full_noise_model(cov: np.ndarray) -> gtsam.noiseModel.Gaussian:
        """Create GTSAM noise model from covariance matrix.

        Args:
            cov: Covariance matrix

        Returns:
            GTSAM Gaussian noise model
        """
        return gtsam.noiseModel.Gaussian.Covariance(cov)

    def create_robust_full_noise_model(self, cov: np.ndarray) -> gtsam.noiseModel.Robust:
        """Create robust GTSAM noise model from covariance matrix.

        Uses self.robust_loop_c as the Cauchy kernel parameter (default 3.0).
        c controls at how many sigma the weight starts dropping:
        Cauchy(c=3.0).weight(3.0) ≈ 0.5 (conservative down-weighting).

        Args:
            cov: Covariance matrix

        Returns:
            GTSAM robust noise model with Cauchy kernel
        """
        model = gtsam.noiseModel.Gaussian.Covariance(cov)
        robust = gtsam.noiseModel.mEstimator.Cauchy.Create(self.robust_loop_c)
        return gtsam.noiseModel.Robust.Create(robust, model)
