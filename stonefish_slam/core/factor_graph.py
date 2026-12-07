"""
Factor Graph Management Module

This module handles GTSAM factor graph operations, keyframe management,
and Non-Sequential Scan Matching (NSSM) for loop closure detection.

Extracted from slam_legacy.py during refactoring (2025-11-30).
"""

from __future__ import annotations

import logging

import gtsam
import numpy as np
from typing import List
from itertools import combinations
from collections import defaultdict

from stonefish_slam.core.types import Keyframe, ICPResult
from stonefish_slam.utils.conversions import L, X


class FactorGraph:
    """Manages GTSAM factor graph, keyframes, and loop closure verification."""

    def __init__(self):
        """Initialize the factor graph manager."""

        # GTSAM components
        self.isam_params = gtsam.ISAM2Params()
        self.isam = gtsam.ISAM2(self.isam_params)
        self.graph = gtsam.NonlinearFactorGraph()
        self.values = gtsam.Values()

        # Keyframe storage (single source of truth)
        self.keyframes: List[Keyframe] = []

        # Loop closure queue for PCM verification
        self.nssm_queue: List[ICPResult] = []

        # Noise models (initialized externally via configure())
        self.prior_model = None
        self.odom_model = None
        self.icp_odom_model = None

        # PCM parameters
        self.pcm_queue_size = 5
        self.min_pcm = 4

        # How many trailing keyframes get their pose refreshed from ISAM2 each
        # tick. <= 0 refreshes the whole history (O(N) per update).
        self.pose_refresh_window = 10

        # 계측 (I7) — PCM 이 실제로 그래프에 넣은 루프 팩터 수. 판정에 쓰이지 않는다.
        self.pcm_inserted_count = 0
        # I16 (proposal L1) — verify_pcm 이 채운다. 큐 인덱스 → 그 후보를 담은 가장 큰
        # 극대 클리크의 크기. -1 은 "그래프를 안 만들었다"(큐가 min_pcm 미만이라 조기
        # 반환). 로깅 전용이며 판정에 쓰이지 않는다.
        self.last_clique_size = []
        self.last_pcm_rows = []

        # Robust cost parameter for loop closure (NSSM) factors only.
        # Cauchy kernel: c=3.0 means "down-weight at ~3σ" (conservative).
        self.robust_loop_c: float = 3.0
        # 루프 인자의 몸체 전진축(x) 표준편차 배율. 1.0 = 끔. inflate_loop_cov 참조.
        self.loop_along_sigma_scale: float = 1.0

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

    def add_heading_factor(self, keyframe: Keyframe, sigma: float) -> None:
        """Unary factor on the heading of the newest keyframe at the navigation's absolute
        heading (keyframe.dr_pose), standard deviation `sigma` rad; position left free
        (zero precision on x and y)."""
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
    ) -> None:
        """Add ICP-based constraint factor.

        Args:
            source_key: Source keyframe index
            target_key: Target keyframe index
            transform: Relative transform from ICP
            cov: Covariance matrix (if None, uses default)
            robust: If True, wrap noise model with Cauchy robust kernel.
                    Should be True only for loop closure (NSSM) factors.
            robust_c: Cauchy constant for a sequential-matching factor
                    (ssm.icp_robust_c); takes precedence over `robust`.
        """
        # Select noise model
        if robust_c is not None:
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

    def _trim_nssm_queue(self, current_key: int) -> None:
        """Drop loop-closure candidates older than the PCM window.

        Args:
            current_key: Keyframe index the window is measured back from
        """
        while (
            self.nssm_queue
            and current_key - self.nssm_queue[0].source_key > self.pcm_queue_size
        ):
            self.nssm_queue.pop(0)

    def _default_covariance(self) -> np.ndarray:
        """Covariance to stand in for a marginal GTSAM could not compute.

        Returns:
            np.ndarray: 3x3 covariance from the odometry noise model, or a
            conservative identity when noise models have not been set yet.
        """
        if self.odom_model is not None:
            return np.asarray(self.odom_model.covariance())
        return np.eye(3)

    def update_graph(self, keyframe: Keyframe = None) -> None:
        """Update ISAM2 with new factors and optimize.

        Args:
            keyframe: Optional keyframe to add before optimization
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
            # Give it a covariance too — verify_pcm and add_icp_factor both have
            # None guards, but leaving None here would silently degrade every
            # loop closure the frame takes part in.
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
            return
        finally:
            self.graph.resize(0)
            self.values.clear()

        # The update took, so the landmarks it introduced are real now.
        if self.pending_landmarks:
            self.landmarks.update(self.pending_landmarks)
            self.pending_landmarks.clear()

        # Drop loop-closure candidates that have aged out of the PCM window.
        # Trimming used to happen only when a NEW candidate arrived, so once the
        # vehicle left a loopy area the queue never emptied and the pose refresh
        # below stayed pinned to the O(N) full-history path for the rest of the
        # mission — exactly the cost the window was introduced to avoid.
        self._trim_nssm_queue(self.current_key)

        # Update keyframe poses — only the most recent window each tick, unless
        # a pending loop closure (nssm_queue) may have moved older poses.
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
        start_idx = 0 if (window <= 0 or self.nssm_queue) else max(0, n - window)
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
        # the update above succeeded; leaving cov as None then crashes
        # verify_pcm's np.linalg.solve later, so substitute the odometry noise
        # model's own covariance rather than propagating a None.
        try:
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

        # Update poses in pending loop closures for PCM
        for ret in self.nssm_queue:
            ret.source_pose = self.keyframes[ret.source_key].pose
            ret.target_pose = self.keyframes[ret.target_key].pose
            if ret.inserted:
                ret.estimated_transform = ret.target_pose.between(ret.source_pose)

    @staticmethod
    def inflate_loop_cov(cov, transform, scale: float):
        """루프 인자 공분산의 전진축 성분만 키운다.

        tilt 30° 의 바닥 반사 띠는 전진 이동에 거의 불변이라 점군이 전진축을
        약하게만 구속한다 — 그런데 ICP 표본 공분산은 등방으로 나온다(실측
        cxx 0.39 / cyy 0.41, i1base 324 후보). 없는 정보를 신뢰하지 않도록
        전진축 표준편차만 scale 배 한다. scale <= 1 이면 그대로 돌려준다.

        전진축은 인자 자신의 병진 방향으로 잡는다(루프의 두 키프레임을 잇는
        방향). 병진이 0 에 가까우면 방향이 정의되지 않으므로 건드리지 않는다.
        """
        if cov is None or scale <= 1.0:
            return cov
        t = transform.translation()
        n = float(np.linalg.norm(t))
        if n < 1e-3:
            return cov
        c, s = float(t[0]) / n, float(t[1]) / n
        # 전진축을 x 로 보내는 회전 R 로 옮겨 x 분산만 키우고 되돌린다.
        R = np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]])
        D = np.eye(3)
        D[0, 0] = scale
        M = R.T @ D @ R
        return M @ np.asarray(cov) @ M.T

    def add_loop_closure(self, icp_result: ICPResult) -> None:
        """Add loop closure candidate to NSSM queue.

        Args:
            icp_result: ICP result containing loop closure
        """
        # Update queue (remove old entries)
        self._trim_nssm_queue(icp_result.source_key)

        # Add new candidate
        self.nssm_queue.append(icp_result)

        # Verify PCM
        pcm_indices = self.verify_pcm(self.nssm_queue, self.min_pcm)

        # I16 (proposal L1) — 이 호출에서 큐에 있던 후보 전부의 (src, tgt, clique,
        # accepted, inserted). accepted 는 최대 클리크에 들었다는 뜻이고 inserted 는
        # 이번 호출에서 실제로 인자가 들어갔다는 뜻이다(이미 들어간 것은 0).
        # 방출은 slam.py 가 한다 — core 층에는 로거가 없다.
        accepted = set(pcm_indices)
        self.last_pcm_rows = [
            (r.source_key, r.target_key,
             self.last_clique_size[k] if k < len(self.last_clique_size) else -1,
             int(k in accepted), int(k in accepted and not r.inserted))
            for k, r in enumerate(self.nssm_queue)
        ]

        # Add verified loop closures to graph
        for idx in pcm_indices:
            ret = self.nssm_queue[idx]
            if not ret.inserted:
                # Add factor
                self.add_icp_factor(
                    ret.source_key,
                    ret.target_key,
                    ret.estimated_transform,
                    self.inflate_loop_cov(ret.cov, ret.estimated_transform,
                                          self.loop_along_sigma_scale),
                    robust=True,
                )

                # Log constraint in keyframe
                self.keyframes[ret.source_key].constraints.append(
                    (ret.target_key, ret.estimated_transform)
                )

                ret.inserted = True
                self.pcm_inserted_count += 1

    def verify_pcm(self, queue: List[ICPResult], min_pcm_value: int) -> List[int]:
        """Verify Pairwise Consistent Measurements (PCM).

        Geometric verification for loop closures using consistency graph.

        Args:
            queue: List of loop closure candidates
            min_pcm_value: Minimum number of consistent measurements

        Returns:
            List of indices in queue that form maximum clique
        """
        # I16 — 후보별 클리크 크기 기록을 초기화한다(로깅 전용).
        self.last_clique_size = [-1] * len(queue)

        if len(queue) < min_pcm_value:
            return []

        # Build consistency graph
        G = defaultdict(list)
        for (a, ret_il), (b, ret_jk) in combinations(zip(range(len(queue)), queue), 2):
            # Same guard add_icp_factor already has: cov is None whenever the
            # ICP path was configured to skip covariance sampling
            # (nssm.cov_samples == 0). Without an uncertainty there is no
            # Mahalanobis distance to compare, so claim no consistency for this
            # pair rather than letting np.linalg.solve raise LinAlgError.
            if ret_jk.cov is None:
                continue

            pi = ret_il.target_pose
            pj = ret_jk.target_pose
            pil = ret_il.estimated_transform
            plk = ret_il.source_pose.between(ret_jk.source_pose)
            pjk1 = ret_jk.estimated_transform
            pjk2 = pj.between(pi.compose(pil).compose(plk))

            # Squared Mahalanobis distance via solve (numerically stabler than
            # forming the explicit inverse; identical on well-conditioned cov).
            error = gtsam.Pose2.Logmap(pjk1.between(pjk2))
            md = error.dot(np.linalg.solve(ret_jk.cov, error))

            # PCM consistency gate. md is the SQUARED Mahalanobis distance, so it
            # is compared against a chi2 quantile directly:
            #   chi2.ppf(0.99, 3) = 11.34  (3 dof = Pose2 x,y,theta; 99% confidence)
            # 0.99 is the community-standard operating point (Mangelson et al.,
            # ICRA 2018; AEROS, Antonante et al. 2022 uses chi2_inv(0.99,3)=11.35).
            # Known limitation (inherited from the canonical PCM implementation):
            # only ret_jk.cov is used — the joint covariance of both measurements
            # and the odometry path (plk) is omitted, making the gate marginally
            # stricter than the nominal 0.99. Correcting this needs odometry-cov
            # propagation (research-grade), deferred beyond P4.
            if md < 11.34:
                G[a].append(b)
                G[b].append(a)

        # Find maximal cliques
        maximal_cliques = list(self.find_cliques(G))

        # I16 — 각 후보가 속한 가장 큰 극대 클리크의 크기. 어느 클리크에도 없으면 0.
        # min_pcm 이 개수를 줄이는지 부류를 거르는지 가르는 유일한 관측이다.
        self.last_clique_size = [0] * len(queue)
        for clq in maximal_cliques:
            for idx in clq:
                if idx < len(self.last_clique_size):
                    self.last_clique_size[idx] = max(self.last_clique_size[idx], len(clq))

        if not maximal_cliques:
            return []

        # Return largest clique if it meets minimum size
        maximum_clique = sorted(maximal_cliques, key=len, reverse=True)[0]
        if len(maximum_clique) < min_pcm_value:
            return []

        return maximum_clique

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
