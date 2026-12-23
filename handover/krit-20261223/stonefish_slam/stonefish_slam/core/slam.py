# python imports
import os
import threading
import time
import types
from collections import deque
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from tf2_ros import TransformBroadcaster
import cv_bridge
from nav_msgs.msg import Odometry
from message_filters import Subscriber
from sensor_msgs.msg import PointCloud2, Image, CompressedImage, Imu, Range
from visualization_msgs.msg import Marker
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from octomap_msgs.msg import Octomap
from ament_index_python.packages import get_package_share_directory

# stonefish_slam imports
from stonefish_slam.utils.io import CodeTimer
from stonefish_slam.utils.conversions import g2n, g2r, n2g, n2r, r2g
from stonefish_slam.utils.visualization import ros_colorline_trajectory, ros_constraints
from stonefish_slam.core.factor_graph import FactorGraph
from stonefish_slam.core.lignav import LIGnavAnchor, NavInbox, SonarNavPairer, StreamClock, lignav_local_pose3
from stonefish_slam.core.keyframe_source import ExternalStamps, OwnRule
from stonefish_slam.core.localization import Localization, is_keyframe
from stonefish_slam.core.loop_closure import LoopClosure
from stonefish_slam.core.heading_bias import HeadingBiasModel
from scipy.stats import chi2
from stonefish_slam.core.nav_covariance import agreement_d2, increment_position_covariance
from stonefish_slam.core.nav_rate_output import NavRateOutput
from stonefish_slam.core.scan_match_covariance import (
    icp_hessian_covariance, icp_point_to_line_covariance, outlier_params_from_icp_yaml,
    random_walk_covariance, position_only_precisions)
from stonefish_slam.core.types import Keyframe, STATUS, ICPResult
from stonefish_slam.core.mapping_2d import SonarMapping2D
from stonefish_slam.core.mapping_3d import SonarMapping3D
from stonefish_slam.core.feature_extraction import FeatureExtraction
from stonefish_slam.core.localization_fft import FFTLocalizer
from stonefish_slam.core.sonar_floor import FirstReturnDrop, roll_pitch_ned
from stonefish_slam.core.semantic import (
    PendingSemantic, aligned_labels, detection_rows, floor_bearing_range,
    labels_from_detections, landmark_pose_key_is_valid, pixel_to_bearing_range)
from stonefish_slam.cpp import pcl
from stonefish_slam.utils.topics import (
    LOCALIZATION_ODOM_TOPIC, SLAM_CLOUD_TOPIC, SLAM_CONSTRAINT_TOPIC,
    SLAM_NS, SLAM_ODOM_TOPIC, SLAM_POSE_TOPIC, SLAM_TRAJ_TOPIC, publisher_counts)


def _stamp_to_ns(stamp) -> int:
    """builtin_interfaces/Time → 나노초 정수.

    Args:
        stamp: a `builtin_interfaces.msg.Time` (a message header's stamp).

    Returns:
        int: nanoseconds since epoch, the key the pending-semantic queue is
        indexed by. Integers, so two headers copied from the same image compare
        exactly.
    """
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


class SLAMNode(Node):
    """ROS2 SLAM node using modular factor graph and localization components.
    """

    def __init__(self):
        # Initialize ROS2 Node first
        Node.__init__(self, 'slam_node')

        # Declare mode parameter BEFORE using it
        self.declare_parameter('mode', 'slam')
        self.mode = self.get_parameter('mode').value
        self.get_logger().info(f"Operating mode: {self.mode}")

        # Validate mode
        valid_modes = ['slam', 'localization-only', 'mapping-only']
        if self.mode not in valid_modes:
            self.get_logger().error(f"Invalid mode '{self.mode}'. Must be one of {valid_modes}")
            raise ValueError(f"Invalid mode: {self.mode}")

        # ===== Declare all parameters from YAML files (BEFORE init_node) =====

        # Sonar parameters (slam.yaml: sonar section)
        self.declare_parameter('vehicle_name', 'bluerov2')
        # Note: sonar_image_topic is constructed from vehicle_name unless
        # sonar_topic/odom_topic override it (real-bag replay: e.g.
        # /vehicle_synced/image/fls2/image/compressed + /lig_nav).
        self.declare_parameter('sonar_topic', '')       # '' = /{vehicle_name}/fls/image
        # Default = the dead-reckoning node's output (config/slam.yaml). '' = /{vehicle_name}/odometry, the
        # simulator's ground truth — PRIVILEGED, comparison runs only, never the default.
        self.declare_parameter('odom_topic', '/dead_reck/odom')
        self.declare_parameter('sonar_compressed', False)  # True: subscribe CompressedImage
        # Message type on odom_topic. 'odometry' = nav_msgs/Odometry (simulator,
        # girona500 real bag); 'lignav' = nav_interfaces/LIGnav (/lig_nav of the
        # v2.7 scenario: dead reckoning in world_ned's axes with the drift it has
        # accumulated, not a frame that starts at the origin — core/lignav.py).
        self.declare_parameter('odom_type', 'odometry')
        # PRIVILEGED, opt-in: erase the drift /lig_nav has accumulated by the first
        # frame (5-7 m on the v2.7 bags) by pinning it to ground truth interpolated
        # at the LIGnav stamp. Evaluation and multi-institution
        # integration only — tank and sea runs have no ground truth, so nothing in
        # the estimation path may need it. '' = off: /lig_nav stays in its own
        # frame and no frame waits for ground truth.
        self.declare_parameter('lignav_gt_anchor_topic', '')
        # Sonar + odometry pairing (core/lignav.py SonarNavPairer), for both odom_types:
        # every sonar frame gets the navigation pose interpolated AT ITS OWN STAMP between
        # the two samples around it. `sync_max_delay` (s) is the widest allowed spacing of
        # those two samples — a dropout is not interpolated across, the frame is dropped. A
        # frame waits for navigation while newer frames span less than the navigation history
        # (a stamp rule; the count bound `sync_queue_size` went on 2026-12-08, tracks/spread.md).
        # `[INSTR] sync` logs what the pairing really does; its dt is the age of the
        # pose (the distance to the farther sample it was interpolated from). This replaced
        # the greedy ApproximateTimeSynchronizer, which paired with the first message inside
        # its slop (up to `slop` off, so the DR of a keyframe was stale). The v2.7 port had
        # kept the synchronizer for odom_type 'odometry' because a node slower than real
        # time lost odometry from its input queue; the KEEP_ALL navigation subscription
        # below removed that loss (evaluation replays: 207 -> 19 frames dropped, 12 of them
        # gaps of the recorded stream itself).
        self.declare_parameter('sync_max_delay', 0.5)
        # Altimeter (sensor_msgs/Range), the input of sonar.projection: altitude.
        self.declare_parameter('altitude_topic', '')    # '' = /{vehicle_name}/altitude
        self.declare_parameter('sonar.horizontal_fov', 130.0)
        self.declare_parameter('sonar.vertical_fov', 20.0)
        self.declare_parameter('sonar.num_beams', 512)
        self.declare_parameter('sonar.num_bins', 500)
        self.declare_parameter('sonar.range_min', 0.5)
        self.declare_parameter('sonar.range_max', 40.0)
        self.declare_parameter('sonar.sonar_position', [0.0, 0.0, 0.0])
        self.declare_parameter('sonar.sonar_tilt_deg', 30.0)
        # 경사거리 → 수평거리 투영. legacy | inv_cos_tilt | altitude
        # (core/feature_extraction.py:_project_range 가 규약의 정본)
        self.declare_parameter('sonar.projection', 'altitude')
        # The floor drop of the altitude projection (points and FFT seed): first_return = the sonar's
        # own first bottom return (core/sonar_floor.py), the altimeter where it finds none;
        # altimeter = the altimeter value only.
        self.declare_parameter('sonar.drop_source', 'first_return')

        # Feature extraction parameters (slam.yaml: feature section)
        self.declare_parameter('CFAR.Ntc', 20)
        self.declare_parameter('CFAR.Ngc', 10)
        self.declare_parameter('CFAR.Pfa', 0.01)
        self.declare_parameter('CFAR.rank', 10)
        self.declare_parameter('CFAR.alg', 'SOCA')
        self.declare_parameter('filter.threshold', 80)
        self.declare_parameter('filter.resolution', 0.5)
        self.declare_parameter('filter.radius', 1.0)
        self.declare_parameter('filter.min_points', 5)
        self.declare_parameter('visualization.coordinates', 'cartesian')
        self.declare_parameter('visualization.radius', 2.0)
        self.declare_parameter('visualization.color', 'green')

        # Localization parameters (slam.yaml: localization section)
        self.declare_parameter('keyframe_duration', 1.0)
        # 0.0 disables the forced-keyframe cadence; >0 forces a keyframe after
        # this many seconds even without motion (steady cadence in slow segments)
        self.declare_parameter('keyframe_duration_max', 0.0)
        self.declare_parameter('keyframe_translation', 3.0)
        self.declare_parameter('keyframe_rotation', 0.5236)
        # 선회 중 흐린 프레임을 키프레임에서 뺀다. 0 = 끔(기존 동작).
        self.declare_parameter('keyframe_max_angular_vel', 0.0)  # rad/s
        # '' = this node's own rule (the five keyframe_* values above). A topic name = another node
        # chooses the keyframes: one sensor_msgs/Image per keyframe, only its header stamp is read
        # (core/keyframe_source.py; e.g. /knu/slam/keyframe). The keyframe_* values are then unused.
        self.declare_parameter('keyframe_source_topic', '')
        self.declare_parameter('slam_prior_noise', [0.1, 0.1, 0.01])
        self.declare_parameter('slam_odom_noise', [0.2, 0.2, 0.02])
        self.declare_parameter('slam_icp_noise', [0.1, 0.1, 0.01])
        self.declare_parameter('slam_loop_robust_c', 3.0)
        self.declare_parameter('point_downsample_resolution', 0.5)
        self.declare_parameter('ssm.enable', False)
        self.declare_parameter('ssm.min_points', 50)
        self.declare_parameter('ssm.max_translation', 3.0)
        self.declare_parameter('ssm.max_icp_move', 0.0)
        self.declare_parameter('ssm.max_rotation', 0.5236)
        self.declare_parameter('ssm.target_frames', 3)
        # How a keyframe pair's sequential factor is made (config/slam.yaml ssm.sequential):
        # 'sonar_main' = the ICP factor alone when ICP succeeds, the navigation factor alone when it
        # fails (fixed slam_icp_noise / slam_odom_noise); 'fused' = both factors on every matched pair.
        self.declare_parameter('ssm.sequential', 'sonar_main')
        # Fusion of navigation and scan matching (ssm.sequential 'fused'; config/slam.yaml documents the values).
        self.declare_parameter('ssm.icp_covariance_scale', 1.0)
        self.declare_parameter('ssm.icp_robust_c', 0.0)
        # [x m/sqrt(s), y m/sqrt(s), yaw rad/sqrt(s)]: the evaluation scene's vehicle datasheet
        # noise, derived in config/slam.yaml (odom_noise_density). Other navigation: say so there.
        self.declare_parameter('odom_noise_density', [1.12e-3, 1.0e-3, 6.17e-3])
        # Absolute heading of the navigation input, rad 1 sigma; 0 = off (config/slam.yaml).
        self.declare_parameter('odom_heading_sigma', 0.0)
        # Heading-bias state = core/heading_bias.py (config/slam.yaml: heading_bias). Off by default. A sigma
        # no profile gives stays NaN — enabling then stops the node; 0 is a value (no drift / no scale term).
        self.declare_parameter('heading_bias.enable', False)
        self.declare_parameter('heading_bias.deviation_sigma', float('nan'))
        self.declare_parameter('heading_bias.drift_sigma', float('nan'))
        self.declare_parameter('heading_bias.scale_sigma', float('nan'))
        # Gyro compass swing (core/gyro_swing.py): learns B, C from /{vehicle_name}/imu's angular_velocity before
        # any loop. Needs heading_bias.enable. Off: no subscription, nothing built, every result as before.
        self.declare_parameter('heading_bias.gyro', False)
        default_icp_config = os.path.join(
            get_package_share_directory('stonefish_slam'), 'config', 'icp.yaml')
        self.declare_parameter('icp_config', default_icp_config)

        # Loop closure = core/loop_closure.py, slam mode only (config/slam.yaml: loop)
        self.declare_parameter('loop.enable', True)
        self.declare_parameter('loop.source_frames', 5)
        self.declare_parameter('loop.try_interval', 1)
        self.declare_parameter('loop.confidence', 0.99)
        self.declare_parameter('loop.pcm_window', 20)
        self.declare_parameter('loop.null_per_attempt', 5)
        self.declare_parameter('loop.covariance_scale', 0.041)
        self.declare_parameter('loop.dump_path', '')  # '' = off; LoopClosure.dump
        self.declare_parameter('pose_refresh_window', 10)

        # Mapping parameters (slam.yaml: mapping section)
        self.declare_parameter('mapping_2d.map_2d_resolution', 0.2)
        self.declare_parameter('mapping_2d.map_size', [4000, 4000])
        self.declare_parameter('mapping_2d.map_update_interval', 1)
        self.declare_parameter('mapping_2d.intensity_threshold', 10)
        self.declare_parameter('mapping_3d.map_3d_voxel_size', 0.2)
        self.declare_parameter('mapping_3d.min_probability', 0.6)
        self.declare_parameter('mapping_3d.log_odds_occupied', 2.0)
        self.declare_parameter('mapping_3d.log_odds_free', -3.0)
        self.declare_parameter('mapping_3d.log_odds_min', -30.0)
        self.declare_parameter('mapping_3d.log_odds_max', 20.0)
        self.declare_parameter('mapping_3d.adaptive_update', True)
        self.declare_parameter('mapping_3d.adaptive_threshold', 0.5)
        self.declare_parameter('mapping_3d.adaptive_max_ratio', 0.3)
        self.declare_parameter('mapping_3d.use_range_weighting', True)
        self.declare_parameter('mapping_3d.lambda_decay', 0.1)
        self.declare_parameter('mapping_3d.use_cpp_backend', True)
        self.declare_parameter('mapping_3d.enable_propagation', False)
        self.declare_parameter('mapping_3d.propagation_radius', 2)
        self.declare_parameter('mapping_3d.propagation_sigma', 1.5)
        self.declare_parameter('mapping_3d.enable_gaussian_weighting', False)
        self.declare_parameter('mapping_3d.use_dda_traversal', True)
        self.declare_parameter('mapping_3d.bearing_step', 1)
        # Probability update method + its method-specific parameters
        # (config/mapping/method_*.yaml). Defaults mirror mapping_3d.py's own
        # fallbacks so an undeclared method file cannot shift behaviour.
        self.declare_parameter('mapping_3d.update_method', 'log_odds')
        self.declare_parameter('mapping_3d.intensity_threshold', 35)
        self.declare_parameter('mapping_3d.sharpness', 1.0)
        self.declare_parameter('mapping_3d.decay_rate', 0.05)
        self.declare_parameter('mapping_3d.min_alpha', 0.3)
        self.declare_parameter('mapping_3d.use_cpp_ray_processor', True)
        # Its own prefix: the mapping_3d parameter set stays what it was with this off or on.
        self.declare_parameter('depth_map.enable', False)

        # SLAM integration parameters (slam.yaml)
        self.declare_parameter('enable_2d_mapping', False)
        self.declare_parameter('enable_3d_mapping', True)
        # publish_point_cloud() rebuilds every keyframe's cloud per call
        # (O(N*P)); on dense real-bag data this was measured blocking the
        # callback thread ~30s at N=45 keyframes. Disable when the cloud
        # topic is not consumed.
        self.declare_parameter('publish_point_cloud', True)

        # FFT localization parameters
        self.declare_parameter('fft_localization.enable', False)
        self.declare_parameter('fft_localization.range_min', 0.5)
        self.declare_parameter('fft_localization.verbose', False)
        self.declare_parameter('fft_localization.trans_erosion_iterations', 4)
        self.declare_parameter('fft_localization.trans_gaussian_sigma', 4.0)
        self.declare_parameter('fft_localization.trans_gaussian_truncate', 4.0)
        # 극좌표 행 평균(= 몸체 고정 거리 띠) 제거. core/localization_fft.py:remove_band_envelope
        self.declare_parameter('fft_localization.remove_radial_mean', False)
        # E1c — 상관 전에 내용이 있는 사각형으로 두 영상을 함께 자른다. tilt 30° 에서
        # 바닥 반사는 직교영상 497행 중 약 86행에만 몰리므로 나머지 83% 는 위상 상관에
        # 0-shift 성분만 보탠다. 크롭 박스가 두 영상에 동일하므로 상대 변위는 불변이다.
        self.declare_parameter('fft_localization.use_roi', False)
        self.declare_parameter('fft_localization.roi_threshold', 10.0)  # mono8 강도
        # 극좌표 상관면에서 시험할 회전 가설 수. 1 이면 전역 최대만 쓰는 옛 동작.
        # 근거·측정은 .hq/community/posts/finding/019.
        self.declare_parameter('fft_localization.rotation_candidates', 9)
        self.declare_parameter('fft_localization.trans_lowpass', 0.0)
        self.declare_parameter('fft_localization.trans_clahe', True)
        self.declare_parameter('fft_localization.trans_window', '')
        # 위상상관 피크의 upsampled-DFT 서브픽셀 보정(Guizar-Sicairos 2008).
        # 끄면 포물선 적합까지만 쓴다 — 오프라인 188쌍에서 게이트는 동률인데
        # 중앙 0.127→0.119 m·p75 0.190→0.159 m 이고 쌍당 시간이 29% 줄었다.
        self.declare_parameter('fft_localization.dft_refinement_enable', True)
        # 두 영상을 기울어진 FLS 기하로 바닥에 놓고 상관한다(FFTLocalizer floor_geometry).
        # false 는 빔 방위를 수평 방위로 읽는 옛 경로 — 끔 · 켬 비교용.
        self.declare_parameter('fft_localization.floor_geometry', True)

        # FFT validation parameters
        self.declare_parameter('fft_localization.validate_with_odom', True)
        # The FFT position is checked against the navigation increment with a chi-square test on
        # both covariances (validate_fft_with_odom), at the one confidence of the pipeline's
        # chi-square tests. The loop module (feat/loop-closure) declares the same name; whichever
        # code runs first declares it, so a merge keeps one parameter.
        if not self.has_parameter('loop.confidence'):
            self.declare_parameter('loop.confidence', 0.99)
        # 게이트가 기각한 쌍에만 역워프 1패스를 주고 재검증한다(finding/023).
        # 기본 false — 켜면 기각쌍 한정으로 쌍당 비용이 약 5% 늘고 DR 폴백이 줄어든다.
        self.declare_parameter('fft_localization.warp_retry', False)
        self.declare_parameter('fft_localization.max_rotation_error', 0.35)  # radians (~20 deg)
        self.declare_parameter('fft_localization.use_dr_rotation', False)

        # Semantic (object-detection) parameters — slam.yaml `semantic:` section.
        # Every one of these is inert while `semantic.enable` is false: no
        # subscription, no extra publisher, no extra [INSTR] line, no
        # vision_msgs import, and /slam/cloud keeps its 4-field XYZI schema.
        # That run is the A/B baseline, so its OUTPUT must match the
        # pre-semantic node (the parameter list itself does grow by these five).
        self.declare_parameter('semantic.enable', False)
        self.declare_parameter('semantic.detection_topic', '')   # '' = /sonar_yolo/detections
        self.declare_parameter('semantic.max_stamp_delta', 0.05)  # s
        self.declare_parameter('semantic.pending_timeout', 3.0)   # s
        self.declare_parameter('semantic.min_conf', 0.25)
        # Landmark factors: the path by which a detection actually constrains
        # the pose graph. Sigmas are deliberately loose — the point is that the
        # detection is used, not that it dominates ICP and odometry.
        self.declare_parameter('semantic.landmark.enable', True)
        self.declare_parameter('semantic.landmark.assoc_radius', 3.0)      # m
        self.declare_parameter('semantic.landmark.range_sigma', 1.0)       # m
        self.declare_parameter('semantic.landmark.bearing_sigma_deg', 10.0)
        self.declare_parameter('semantic.landmark.robust_c', 3.0)
        # 3D voxel labels + the labelled cloud topic they are published on.
        self.declare_parameter('semantic.label_3d', True)

        # Initialize SLAM modules (composition instead of inheritance)
        self.fg = FactorGraph()

        # Conditional localization instantiation
        if self.mode != 'mapping-only':
            self.localization = Localization(self.fg)
            self.get_logger().info("Localization module enabled")
        else:
            self.localization = None
            self.get_logger().info("Localization module disabled (mapping-only mode)")

        # Feature extraction module (integrated internally)
        self.feature_extractor = FeatureExtraction(self)
        self.get_logger().info("Feature extraction module integrated")
        self.floor_drop = self._init_floor_drop()

        # No lock needed (synchronous processing)

        # Mapping statistics
        self.mapping_stats = {
            'keyframes_total': 0
        }

        # 계측 카운터 (I1~I6). 위치 추정 파이프라인이 실제로 어느 경로를 탔는지
        # 세는 것이 목적이다 — "icp 0%" 같은 보고가 분모 없이 나오던 상태를 끝낸다.
        # `[INSTR]` 태그로 키프레임마다 한 줄 요약을 낸다(grep 으로 뽑아 쓴다).
        # 계측 전용이고 어떤 판정에도 쓰이지 않는다.
        self.instr = {
            'icp_attempted': 0,         # I2 — ICP 호출 횟수(분모)
            'icp_converged': 0,         # I2 — message == "success"
            'icp_factor_added': 0,      # I3 — factor graph 에 ICP factor 가 들어간 횟수
            'odom_factor_fallback': 0,  # I3 — ICP 를 돌렸으나 실패해 odometry 로 떨어진 횟수
            'ssm_init_failed': 0,       # I3 — SSM 초기화 실패로 ICP 에 도달조차 못한 횟수
            'seed_fft': 0,              # I4 — FFT 가 실제로 시드를 준 횟수
            'seed_dr_fallback': 0,      # I4 — DR fallback 이 시드로 쓰인 횟수
            'reject_pos': 0,            # I6 — 위치 오차로 기각
            'reject_rot': 0,            # I6 — 회전 오차로 기각
            'feat_frames': 0,           # I8 — 피처 추출이 성공한 소나 프레임 수(분모)
            'feat_points_sum': 0,       # I8 — 그 프레임들의 피처 점 수 합(평균의 분자)
            'icp_inert': 0,             # I12 — ICP 가 시드에서 1 cm 미만 움직인 횟수
            'icp_move_rejected': 0,     # I14 — ssm.max_icp_move 게이트로 시드로 되돌린 횟수
            'warp_attempted': 0,        # I13 — 게이트 기각 후 역워프 재시도를 돌린 횟수(분모)
            'warp_rescued': 0,          # I13 — 그 재시도가 게이트를 통과시켜 DR 폴백을 막은 횟수
        }

        # Altimeter. Samples are kept with their stamps (_altitude_callback, navigation group) and a
        # frame is projected with the newest sample stamped at or before its own stamp
        # (_altitude_at): the value last received when the frame happens to be handled depends on
        # thread timing (tracks/spread.md), and a frame waits until no sample at or before its stamp
        # can still arrive (_release_paired_frames). `altitude_m` is that value for the frame the sonar
        # callback is selecting (feature extraction reads it there); keyframe processing reads the
        # altitude its keyframe carries (`frame.altitude`), never this.
        self.altitude_m = None
        self._altitude_history = deque()      # (stamp_ns, metres) of the valid samples, increasing stamps
        self._altitude_lock = threading.Lock()
        self._altitude_clock = None           # the altimeter's message stamps, valid value or not (StreamClock)
        # Paired frames waiting until no altimeter sample at or before their stamp can still arrive
        # (_release_paired_frames), oldest first; how often the altimeter was found stalled; and the
        # frames dropped because navigation's time jumped back past them.
        self._frames_waiting_altitude = deque()
        self.altitude_wait_stats = {'stalled': 0, 'stall_wait_max_s': 0.0, 'dropped_timeback': 0}
        # Keyframes chosen by the sonar callback, waiting for keyframe processing (its own
        # callback group, _process_next_keyframe), oldest first.
        # ponytail: unbounded. A node whose processing is slower than keyframes come (the vehicle's
        # computer, a heavy loop search) falls behind without limit — memory and output latency
        # grow; a bound would again drop keyframes by load. The limit for the vehicle is the
        # operator's decision (rev-spread, 12-09).
        self._keyframes_waiting = deque()
        self._last_chosen = None              # the last keyframe chosen (is_keyframe's reference)
        self.keyframe_altitude = None         # the altitude of the keyframe being processed

        # sonar − odom header-stamp offset of every synchronized pair (s). Its own
        # `[INSTR] sync` line: the counters line format is the A/B baseline.
        self.sync_stats = {'pairs': 0, 'abs_sum': 0.0, 'abs_max': 0.0, 'last': 0.0, 't_ns': 0}
        # Pairs sonar frames with the odometry pose at their stamp (core/lignav.py
        # SonarNavPairer); built in _init_subscribers_and_publishers.
        self.nav_pairer = None

        # Mapping initialization (configured in init_node)
        self.mapper = None
        # Set before init_node() so every consumer can read it; _init_semantic
        # re-reads the parameter and is the only place that turns it on.
        self.semantic_enable = False
        self.enable_2d_mapping = False
        self.map_update_interval = 1  # 매 키프레임마다 업데이트
        self.last_map_update_kf = 0
        self.bridge = cv_bridge.CvBridge()

        # Initialize node parameters and subscribers/publishers
        self.init_node()

    def init_node(self, ns="~") -> None:
        """Configures the SLAM node

        Args:
            ns (str, optional): The namespace of the node. Defaults to "~".
        """
        self._init_keyframe_and_noise_params()
        self._init_sonar_and_scan_matching_params()
        self._init_mappers()
        self._init_fft_localizer()
        self._init_subscribers_and_publishers()
        self._init_semantic()
        self._finalize_node_config()

    def _init_keyframe_and_noise_params(self) -> None:
        """Configures keyframe criteria and noise models (loaded from slam.yaml)."""
        # keyframe paramters, how often to add them (loaded from slam.yaml)
        keyframe_duration_sec = self.get_parameter('keyframe_duration').value
        keyframe_duration = Duration(seconds=keyframe_duration_sec)
        keyframe_duration_max_sec = self.get_parameter('keyframe_duration_max').value
        keyframe_duration_max = (
            Duration(seconds=keyframe_duration_max_sec)
            if keyframe_duration_max_sec > 0.0 else None)
        keyframe_translation = self.get_parameter('keyframe_translation').value
        keyframe_rotation = self.get_parameter('keyframe_rotation').value
        keyframe_max_ang_vel = self.get_parameter('keyframe_max_angular_vel').value

        # The motion test of the sonar-side keyframe choice (localization.is_keyframe) reads these
        # alone, in every mode: mapping-only mode has no Localization, and without the test it took
        # every 18 Hz frame with features as a keyframe (rev-spread, 12-09).
        self.keyframe_criteria = types.SimpleNamespace(
            keyframe_duration=keyframe_duration, keyframe_duration_max=keyframe_duration_max,
            keyframe_translation=keyframe_translation, keyframe_rotation=keyframe_rotation,
            keyframe_max_angular_vel=keyframe_max_ang_vel)

        # Set keyframe criteria in localization module (skip if mapping-only mode)
        if self.localization is not None:
            self.localization.keyframe_duration = keyframe_duration
            self.localization.keyframe_duration_max = keyframe_duration_max
            self.localization.keyframe_translation = keyframe_translation
            self.localization.keyframe_rotation = keyframe_rotation
            self.localization.keyframe_max_angular_vel = keyframe_max_ang_vel

        # noise models (loaded from slam.yaml)
        prior_sigmas = self.get_parameter('slam_prior_noise').value
        odom_sigmas = self.get_parameter('slam_odom_noise').value
        icp_odom_sigmas = self.get_parameter('slam_icp_noise').value

        # Store noise sigmas for later noise model creation
        self.prior_sigmas = prior_sigmas
        self.odom_sigmas = odom_sigmas
        self.icp_odom_sigmas = icp_odom_sigmas

        # Set noise sigmas in localization module (skip if mapping-only mode)
        if self.localization is not None:
            self.localization.odom_sigmas = odom_sigmas
            self.localization.icp_odom_sigmas = icp_odom_sigmas

    def _init_sonar_and_scan_matching_params(self) -> None:
        """Configures sonar hardware, SSM and loop closure (loaded from slam.yaml)."""
        # resultion for map downsampling (loaded from slam.yaml)
        point_resolution = self.get_parameter('point_downsample_resolution').value
        if self.localization is not None:
            self.localization.point_resolution = point_resolution

        # Sonar configuration (loaded from slam.yaml)
        if self.localization is not None:
            # Configure oculus object with parameters from slam.yaml (sonar section)
            # Note: In original code, this was done via oculus.configure(ping) message callback
            # Now we use ROS2 parameters instead
            sonar_range_max = self.get_parameter('sonar.range_max').value
            sonar_range_min = self.get_parameter('sonar.range_min').value
            sonar_horizontal_fov = self.get_parameter('sonar.horizontal_fov').value
            sonar_vertical_fov = self.get_parameter('sonar.vertical_fov').value
            # Get sonar dimensions from slam.yaml (sonar section)
            sonar_num_bins = self.get_parameter('sonar.num_bins').value
            sonar_num_beams = self.get_parameter('sonar.num_beams').value

            # Set critical parameters manually (configure() requires ping message)
            self.localization.oculus.range_max = sonar_range_max
            self.localization.oculus.range_resolution = sonar_range_max / sonar_num_bins
            self.localization.oculus.num_ranges = sonar_num_bins
            self.localization.oculus.horizontal_fov = np.radians(sonar_horizontal_fov)
            self.localization.oculus.vertical_fov = np.radians(sonar_vertical_fov)
            self.localization.oculus.num_beams = sonar_num_beams
            self.localization.oculus.angular_resolution = np.radians(sonar_horizontal_fov) / sonar_num_beams

            self.get_logger().info(f"Sonar configured: range_max={sonar_range_max}m, "
                                   f"resolution={self.localization.oculus.range_resolution:.3f}m, "
                                   f"FOV={sonar_horizontal_fov}deg")

        # sequential scan matching parameters (SSM) (loaded from slam.yaml)
        if self.localization is not None:
            # SSM is disabled in mapping-only mode
            if self.mode == 'mapping-only':
                self.localization.ssm_params.enable = False
            else:
                self.localization.ssm_params.enable = self.get_parameter('ssm.enable').value
            self.localization.ssm_params.min_points = self.get_parameter('ssm.min_points').value
            self.localization.ssm_params.max_translation = self.get_parameter('ssm.max_translation').value
            self.localization.ssm_params.max_icp_move = self.get_parameter('ssm.max_icp_move').value
            self.localization.ssm_params.max_rotation = self.get_parameter('ssm.max_rotation').value
            self.localization.ssm_params.target_frames = self.get_parameter('ssm.target_frames').value
            self.get_logger().info(f"SSM: {self.localization.ssm_params.enable}")

        # How navigation and scan matching enter the graph (see config/slam.yaml).
        self.ssm_sequential = str(self.get_parameter('ssm.sequential').value)
        if self.ssm_sequential not in ('sonar_main', 'fused'):
            raise ValueError(f"ssm.sequential={self.ssm_sequential!r}: must be 'sonar_main' or 'fused'")
        self.ssm_icp_covariance_scale = float(self.get_parameter('ssm.icp_covariance_scale').value)
        if not self.ssm_icp_covariance_scale > 0.0:
            raise ValueError(f"ssm.icp_covariance_scale={self.ssm_icp_covariance_scale}: must be > 0")
        self.ssm_icp_robust_c = float(self.get_parameter('ssm.icp_robust_c').value)
        if self.ssm_icp_robust_c < 0.0:
            raise ValueError(f"ssm.icp_robust_c={self.ssm_icp_robust_c}: must be >= 0 (0 = off)")
        self.odom_noise_density = [float(v) for v in self.get_parameter('odom_noise_density').value]
        if len(self.odom_noise_density) != 3 or min(self.odom_noise_density) <= 0.0:
            raise ValueError("odom_noise_density needs three positive "
                             f"values [x m/sqrt(s), y m/sqrt(s), yaw rad/sqrt(s)], got {self.odom_noise_density}")
        self.odom_heading_sigma = float(self.get_parameter('odom_heading_sigma').value)
        if self.odom_heading_sigma < 0.0:
            raise ValueError(f"odom_heading_sigma={self.odom_heading_sigma}: must be >= 0 (0 = off)")
        if self.ssm_sequential == 'sonar_main':
            self.get_logger().info(
                f"SSM sequential: sonar_main — ICP factor alone (slam_icp_noise {list(self.icp_odom_sigmas)}) "
                f"when ICP succeeds, navigation factor alone (slam_odom_noise {list(self.odom_sigmas)}) when it "
                f"fails; odom_heading_sigma={self.odom_heading_sigma}")
        else:
            self.get_logger().info(
                f"SSM sequential: fused — icp_covariance=point_to_line "
                f"x{self.ssm_icp_covariance_scale} robust_c={self.ssm_icp_robust_c} "
                f"odom_noise_density={self.odom_noise_density} "
                f"odom_heading_sigma={self.odom_heading_sigma}")
        # Off: nothing is built and the graph, the loop gate and the published covariance run as before.
        if self.get_parameter('heading_bias.enable').value:
            self.fg.heading_bias = HeadingBiasModel(
                deviation_sigma=float(self.get_parameter('heading_bias.deviation_sigma').value),
                drift_sigma=float(self.get_parameter('heading_bias.drift_sigma').value),
                scale_sigma=float(self.get_parameter('heading_bias.scale_sigma').value),
                heading_sigma=self.odom_heading_sigma,
                start_heading_sigma=float(self.prior_sigmas[2]))
            # one line with everything the on run's loop gate depends on, the loop scale included: it is not in
            # config/heading_bias_spec.yaml (code review C1), so the run's log must say which value it ran with
            self.get_logger().info(
                f"[HBIAS] config heading_bias.enable=True "
                f"deviation_sigma={self.get_parameter('heading_bias.deviation_sigma').value} "
                f"drift_sigma={self.get_parameter('heading_bias.drift_sigma').value} "
                f"scale_sigma={self.get_parameter('heading_bias.scale_sigma').value} "
                f"odom_heading_sigma={self.odom_heading_sigma} "
                f"loop.covariance_scale={self.get_parameter('loop.covariance_scale').value}")
        self._gyro = None
        if self.get_parameter('heading_bias.gyro').value:
            if self.fg.heading_bias is None:
                raise ValueError("heading_bias.gyro needs heading_bias.enable (the filter feeds Theta)")
            from stonefish_slam.core.gyro_swing import GyroKeyframeFeed
            self._gyro = GyroKeyframeFeed(
                self.fg.heading_bias.key,
                deviation_sigma=float(self.get_parameter('heading_bias.deviation_sigma').value),
                drift_sigma=float(self.get_parameter('heading_bias.drift_sigma').value),
                heading_sigma=self.odom_heading_sigma)
            self.get_logger().info("[GYRO] config heading_bias.gyro=True")

        self.fg.pose_refresh_window = self.get_parameter('pose_refresh_window').value

        # Loop closure (core/loop_closure.py), slam mode only. loop.enable is the one gate.
        self.loop_closure = None
        self.loop_try_interval = max(1, self.get_parameter('loop.try_interval').value)
        if self.localization is not None and self.mode == 'slam' and self.get_parameter('loop.enable').value:
            self.loop_closure = self._make_loop_closure()
        self.get_logger().info(f"Loop closure: {self.loop_closure is not None}")

    def _make_loop_closure(self):
        return LoopClosure(
            self.fg, self.localization,
            sonar={'horizontal_fov': np.radians(self.get_parameter('sonar.horizontal_fov').value),
                   'vertical_fov': np.radians(self.get_parameter('sonar.vertical_fov').value),
                   'tilt': np.radians(self.get_parameter('sonar.sonar_tilt_deg').value),
                   'range_min': self.get_parameter('sonar.range_min').value,
                   'range_max': self.get_parameter('sonar.range_max').value},
            confidence=self.get_parameter('loop.confidence').value,
            pcm_window=self.get_parameter('loop.pcm_window').value,
            source_frames=self.get_parameter('loop.source_frames').value,
            null_per_attempt=self.get_parameter('loop.null_per_attempt').value,
            cov_scale=self.get_parameter('loop.covariance_scale').value,
            dump_path=self.get_parameter('loop.dump_path').value,
            log=self.get_logger().info,
            heading_bias=self.fg.heading_bias)

    def _init_mappers(self) -> None:
        """Configures and creates the 2D and 3D sonar mappers (loaded from slam.yaml)."""
        # ===== Sonar Hardware Parameters ===== (loaded from slam.yaml)
        # ===== 2D Mapping Parameters ===== (slam.yaml: mapping_2d)
        # ===== 3D Mapping Parameters ===== (slam.yaml: mapping_3d)
        # ===== Mapping Enable Flags ===== (slam.yaml)

        self.enable_2d_mapping = self.get_parameter('enable_2d_mapping').value
        self.map_update_interval = self.get_parameter('mapping_2d.map_update_interval').value

        # Build sonar config dict (unified for 2D and 3D)
        sonar_config = {
            'range_max': self.get_parameter('sonar.range_max').value,
            'range_min': self.get_parameter('sonar.range_min').value,
            'horizontal_fov': self.get_parameter('sonar.horizontal_fov').value,
            'vertical_fov': self.get_parameter('sonar.vertical_fov').value,
            'num_beams': self.get_parameter('sonar.num_beams').value,
            'num_bins': self.get_parameter('sonar.num_bins').value,
            'sonar_position': self.get_parameter('sonar.sonar_position').value,
            'sonar_tilt_deg': self.get_parameter('sonar.sonar_tilt_deg').value,
        }

        # 0.2 m/px keeps the grid message ~1 MB (sonar_range/sonar_bins ≈ 0.078 m
        # would be 26x). The yaml key used to advertise 0.1 while this line
        # hard-coded 0.2; the parameter is the only source now.
        map_resolution = self.get_parameter('mapping_2d.map_2d_resolution').value

        if self.enable_2d_mapping:
            map_size = tuple(self.get_parameter('mapping_2d.map_size').value)
            intensity_threshold = self.get_parameter('mapping_2d.intensity_threshold').value

            self.mapper = SonarMapping2D(
                map_resolution=map_resolution,
                map_size=map_size,
                sonar_range=sonar_config['range_max'],
                sonar_fov=sonar_config['horizontal_fov'],
                sonar_tilt_deg=sonar_config['sonar_tilt_deg'],
                intensity_threshold=intensity_threshold
            )
            self.get_logger().info(
                f"2D Mapping enabled: resolution={map_resolution}m/px, "
                f"range_max={sonar_config['range_max']}m, tilt={sonar_config['sonar_tilt_deg']}°, "
                f"intensity_threshold={intensity_threshold}"
            )

        # Store sonar parameters for compatibility
        self.sonar_fov = sonar_config['horizontal_fov']
        self.sonar_range = sonar_config['range_max']
        self.intensity_threshold = self.get_parameter('mapping_2d.intensity_threshold').value

        # Initialize 3D mapper
        self.enable_3d_mapping = self.get_parameter('enable_3d_mapping').value
        self.mapper_3d = None
        self.map_3d_pub = None

        if self.enable_3d_mapping:
            self.get_logger().info("Initializing 3D mapping...")

            # Build 3D mapping config dict (includes sonar + 3D-specific params)
            mapping_3d_config = {
                # Sonar parameters (shared from sonar_config)
                'range_max': sonar_config['range_max'],
                'range_min': sonar_config['range_min'],
                'horizontal_fov': sonar_config['horizontal_fov'],
                'vertical_fov': sonar_config['vertical_fov'],
                'num_beams': sonar_config['num_beams'],
                'num_bins': sonar_config['num_bins'],
                'sonar_position': sonar_config['sonar_position'],
                'sonar_tilt_deg': sonar_config['sonar_tilt_deg'],
                # 3D threshold, not self.intensity_threshold (that one is the
                # 2D occupancy grid's, mapping_2d.intensity_threshold).
                'intensity_threshold': self.get_parameter('mapping_3d.intensity_threshold').value,

                # 3D mapping specific
                'voxel_resolution': self.get_parameter('mapping_3d.map_3d_voxel_size').value,
                'min_probability': self.get_parameter('mapping_3d.min_probability').value,
                'log_odds_occupied': self.get_parameter('mapping_3d.log_odds_occupied').value,
                'log_odds_free': self.get_parameter('mapping_3d.log_odds_free').value,
                'log_odds_min': self.get_parameter('mapping_3d.log_odds_min').value,
                'log_odds_max': self.get_parameter('mapping_3d.log_odds_max').value,
                'adaptive_update': self.get_parameter('mapping_3d.adaptive_update').value,
                'adaptive_threshold': self.get_parameter('mapping_3d.adaptive_threshold').value,
                'adaptive_max_ratio': self.get_parameter('mapping_3d.adaptive_max_ratio').value,
                'use_cpp_backend': self.get_parameter('mapping_3d.use_cpp_backend').value,
                'enable_propagation': self.get_parameter('mapping_3d.enable_propagation').value,
                'propagation_radius': self.get_parameter('mapping_3d.propagation_radius').value,
                'propagation_sigma': self.get_parameter('mapping_3d.propagation_sigma').value,
                'use_range_weighting': self.get_parameter('mapping_3d.use_range_weighting').value,
                'lambda_decay': self.get_parameter('mapping_3d.lambda_decay').value,
                'enable_gaussian_weighting': self.get_parameter('mapping_3d.enable_gaussian_weighting').value,
                'use_dda_traversal': self.get_parameter('mapping_3d.use_dda_traversal').value,
                'bearing_step': self.get_parameter('mapping_3d.bearing_step').value,

                # Update method + its method-specific params. Without these
                # SonarMapping3D falls back to log_odds regardless of what
                # config/slam.yaml and the method_*.yaml file select.
                'update_method': self.get_parameter('mapping_3d.update_method').value,
                'sharpness': self.get_parameter('mapping_3d.sharpness').value,
                'decay_rate': self.get_parameter('mapping_3d.decay_rate').value,
                'min_alpha': self.get_parameter('mapping_3d.min_alpha').value,
                'use_cpp_ray_processor': self.get_parameter('mapping_3d.use_cpp_ray_processor').value,

                # Fixed parameters
                'max_frames': 0,
                'dynamic_expansion': True,
            }

            # Create mapper
            self.mapper_3d = SonarMapping3D(config=mapping_3d_config)
            self.get_logger().info(
                f"3D Mapper initialized: resolution={mapping_3d_config['voxel_resolution']}m, "
                f"range_max={mapping_3d_config['range_max']}m, tilt={mapping_3d_config['sonar_tilt_deg']}°"
            )

    def _init_floor_drop(self):
        """The first-return drop estimator (sonar.drop_source: first_return, altitude projection), else None.

        Built from the sonar's own settings and the node's CFAR training length — no number of its own
        (core/sonar_floor.py).
        """
        source = self.get_parameter('sonar.drop_source').value
        if source not in ('first_return', 'altimeter'):
            raise ValueError(f"sonar.drop_source must be 'first_return' or 'altimeter', got {source!r}")
        if source != 'first_return' or self.get_parameter('sonar.projection').value != 'altitude':
            self.get_logger().info(f"Floor drop: altimeter (sonar.drop_source={source})")
            return None
        g = lambda name: self.get_parameter(name).value  # noqa: E731
        est = FirstReturnDrop(g('sonar.num_bins'), g('sonar.num_beams'), g('sonar.range_min'), g('sonar.range_max'),
                              np.radians(g('sonar.horizontal_fov')), np.radians(g('sonar.vertical_fov')),
                              np.radians(g('sonar.sonar_tilt_deg')), g('CFAR.Ntc'))
        self.get_logger().info(f"Floor drop: first_return (leading window {est.n} cells, altimeter where none)")
        return est

    def _first_return_drop(self, sonar_msg, odom_msg) -> tuple:
        """The frame's floor drop from its first bottom return, with the navigation's roll and pitch (IMU).

        Returns:
            tuple: (drop m or None, beams with a return, roll rad, pitch rad).
        """
        if self.sonar_compressed:
            img = self.bridge.compressed_imgmsg_to_cv2(sonar_msg, desired_encoding="passthrough")
        else:
            img = self.bridge.imgmsg_to_cv2(sonar_msg, desired_encoding="passthrough")
        if img.ndim == 3:
            import cv2 as _cv2
            img = _cv2.cvtColor(img, _cv2.COLOR_BGR2GRAY)
        roll, pitch = roll_pitch_ned(odom_msg.pose.pose.orientation)
        h, beams = self.floor_drop.estimate(img, roll, pitch)
        return h, beams, roll, pitch

    def _init_fft_localizer(self) -> None:
        """Configures the optional FFT localizer (loaded from fft_localization.* params)."""
        # FFT localizer initialization (optional)
        self.fft_enable = self.get_parameter('fft_localization.enable').value
        if self.fft_enable:
            if self.localization is not None:
                fft_range_min = self.get_parameter('fft_localization.range_min').value

                # Pass sonar tilt angle to OculusProperty
                sonar_tilt_deg = self.get_parameter('sonar.sonar_tilt_deg').value
                self.localization.oculus.tilt_angle_deg = sonar_tilt_deg
                self.localization.oculus.tilt_angle_rad = np.deg2rad(sonar_tilt_deg)
                # 투영 규약도 같이 넘긴다. 이게 없으면 점군만 투영되고 FFT 직교영상은
                # legacy 로 남아 시드와 점군이 서로 다른 좌표계가 된다.
                self.localization.oculus.projection = self.get_parameter('sonar.projection').value

                fft_verbose = self.get_parameter('fft_localization.verbose').value
                fft_erosion = self.get_parameter('fft_localization.trans_erosion_iterations').value
                fft_gaussian_sigma = self.get_parameter('fft_localization.trans_gaussian_sigma').value
                fft_gaussian_truncate = self.get_parameter('fft_localization.trans_gaussian_truncate').value
                fft_remove_radial = self.get_parameter('fft_localization.remove_radial_mean').value
                fft_use_roi = self.get_parameter('fft_localization.use_roi').value
                fft_roi_threshold = self.get_parameter('fft_localization.roi_threshold').value
                fft_rotation_candidates = self.get_parameter('fft_localization.rotation_candidates').value
                fft_trans_lowpass = self.get_parameter('fft_localization.trans_lowpass').value
                fft_trans_clahe = self.get_parameter('fft_localization.trans_clahe').value
                fft_trans_window = self.get_parameter('fft_localization.trans_window').value
                fft_dft_refine = self.get_parameter('fft_localization.dft_refinement_enable').value
                fft_floor_geometry = self.get_parameter('fft_localization.floor_geometry').value
                self.fft_localizer = FFTLocalizer(
                    oculus=self.localization.oculus,
                    range_min=fft_range_min,
                    verbose=fft_verbose,
                    trans_erosion_iterations=fft_erosion,
                    trans_gaussian_sigma=fft_gaussian_sigma,
                    trans_gaussian_truncate=fft_gaussian_truncate,
                    remove_radial_mean=fft_remove_radial,
                    use_roi=fft_use_roi,
                    roi_threshold=fft_roi_threshold,
                    rotation_candidates=fft_rotation_candidates,
                    floor_geometry=fft_floor_geometry,
                    trans_lowpass=fft_trans_lowpass,
                    trans_clahe=fft_trans_clahe,
                    trans_window=fft_trans_window,
                    dft_refinement_enable=fft_dft_refine
                )
                self.get_logger().info(f"FFT localization enabled (tilt={sonar_tilt_deg}°, "
                                       f"floor_geometry={bool(fft_floor_geometry)})")

                # FFT validation parameters
                self.fft_validate = self.get_parameter('fft_localization.validate_with_odom').value
                # chi-square quantile of the FFT position gate (2 dof: x, y)
                self.fft_pos_chi2 = float(chi2.ppf(self.get_parameter('loop.confidence').value, 2))
                self.fft_warp_retry = self.get_parameter('fft_localization.warp_retry').value
                self.fft_max_rot_error = self.get_parameter('fft_localization.max_rotation_error').value
                self.fft_use_dr_rotation = self.get_parameter('fft_localization.use_dr_rotation').value

                # Previous polar sonar image storage
                self.prev_polar_sonar = None
            else:
                self.get_logger().warn("FFT localization disabled: requires localization module (not available in mapping-only mode)")
                self.fft_enable = False
                self.fft_localizer = None
        else:
            self.fft_localizer = None
            self.get_logger().info("FFT localization disabled")

    def _init_subscribers_and_publishers(self) -> None:
        """Sets up QoS profiles, subscribers, the time synchronizer, and all publishers."""
        # max delay between an incoming point cloud and dead reckoning
        self.feature_odom_sync_max_delay = self.get_parameter('sync_max_delay').value

        # QoS profile for subscriptions (matching simulator's BEST_EFFORT)
        qos_sub_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=20
        )

        # QoS profile for publishers
        qos_pub_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # QoS profile for image publishers (BEST_EFFORT for compatibility with image viewers)
        qos_image_pub_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # QoS profile for PointCloud2 (RELIABLE for RViz compatibility)
        qos_pointcloud_pub_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # Subscribe to sonar image and odometry
        # NOTE: Feature extraction is now INTERNAL - no external feature topic subscription
        # Topic overrides support real-bag replay (e.g. compressed FLS + external nav).
        vehicle_name = self.get_parameter('vehicle_name').value
        sonar_image_topic = self.get_parameter('sonar_topic').value or f'/{vehicle_name}/fls/image'
        odom_topic = self.get_parameter('odom_topic').value or f'/{vehicle_name}/odometry'
        self.sonar_compressed = self.get_parameter('sonar_compressed').value
        sonar_msg_type = CompressedImage if self.sonar_compressed else Image
        # The estimation's inputs — sonar, navigation, altimeter — keep every message (KEEP_ALL) and
        # are delivered reliably (RELIABLE). Every sonar frame goes through the keyframe test, and the
        # frames that reach it must not depend on how long keyframe processing takes or on the
        # transport: with depth 20 (1.1 s of 18 Hz frames) and processing in the same thread, 270-1040
        # frames a live replay were lost, a different set each run, and the keyframes and loops
        # changed with them; with processing in a group of its own, an idle BEST_EFFORT reader still
        # missed 3-5 of 2593 frames at load 4 (fragments of 256 kB images), a RELIABLE one none
        # (tracks/spread.md). Every source used here offers RELIABLE: the simulator's FLS and the
        # evaluation bags record it, `ros2 bag play` publishes RELIABLE when a bag recorded no QoS
        # (v2.7), and the dead-reckoning node publishes with the default profile. A BEST_EFFORT
        # source does not match a RELIABLE reader — ROS 2 warns "incompatible QoS" and nothing arrives.
        input_qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_ALL,
        )
        self.sonar_sub = Subscriber(self, sonar_msg_type, sonar_image_topic, qos_profile=input_qos_profile)
        self.odom_type = self.get_parameter('odom_type').value
        if self.odom_type == 'odometry':
            odom_msg_type = Odometry
        elif self.odom_type == 'lignav':
            # Imported here, not at module scope: only the v2.7 scenario needs
            # nav_interfaces (stonefish_sim repo), the default run must not.
            from nav_interfaces.msg import LIGnav
            odom_msg_type = LIGnav
            anchor_topic = self.get_parameter('lignav_gt_anchor_topic').value
            if anchor_topic:
                self.lignav_anchor = LIGnavAnchor()
                self.create_subscription(
                    Odometry, anchor_topic, self._lignav_anchor_callback, qos_sub_profile)
                self.get_logger().warn(
                    f"odom_type=lignav: {odom_topic} anchored to world_ned with PRIVILEGED "
                    f"ground truth on {anchor_topic} — evaluation/integration only")
            else:
                self.lignav_anchor = None
                self.get_logger().info(
                    f"odom_type=lignav: {odom_topic} used as it is, drift included "
                    f"(no ground truth in the estimation path)")
        else:
            raise ValueError(f"Invalid odom_type: {self.odom_type!r} (odometry | lignav)")
        # The navigation subscription keeps every sample (KEEP_ALL). When it shared the
        # single-threaded executor with keyframe processing, a bounded history lost
        # whatever arrived beyond it: 20 messages of 100 Hz /lig_nav are 0.2 s, a 5 Hz dead
        # reckoning loses samples over every stall longer than 4 s, and even depth 1000
        # overflowed in replays slower than real time (v2.7: 77 % of the sonar frames fell
        # into holes, eval-loc ana_pairloss.py; evaluation recordings: 77-207 frames a run
        # for gaps the recorded navigation stream does not have). Navigation messages are
        # small, and what the reader queues for the pairing is cut to the pairing's own history
        # (NavInbox), so nothing the pairing could still use is thrown away at the reader.
        # The reader runs in a callback group of its own (main() spins one thread per group),
        # so keyframe processing never holds it up: every sample is
        # published at once as the SLAM output (core/nav_rate_output.py) and queued for the
        # pairing, which the sonar callback feeds first (_nav_callback, _sonar_callback).
        # A second reader of the topic in the default group, feeding the pairing directly, was
        # tried and lost: the executor yields ready subscriptions in creation order, so
        # while frames were backed up the sonar won every turn, navigation reached the
        # pairing late and waiting frames overflowed (live replay of evaluation recording B:
        # waiting frames median 4 -> 9, overflow 0 -> 82, frames paired 2915 -> 2595).
        navigation_group = MutuallyExclusiveCallbackGroup()
        self.odom_sub = Subscriber(self, odom_msg_type, odom_topic, qos_profile=input_qos_profile,
                                   callback_group=navigation_group)

        # 고도계 — sonar.projection == 'altitude' 의 입력이자, 다른 모드에서도
        # 계측 줄에 실려 투영 오차를 사후에 해석할 수 있게 한다(4 Hz, 소나 프레임보다 느리다).
        # 시각과 함께 쌓아 두고 프레임마다 그 stamp 이하 최신 값을 쓴다(_altitude_at). 항법 그룹에서
        # 받는다: 소나 콜백과 같은 그룹이면 실행기가 먼저 만든 소나 구독을 먼저 돌려, 이미 도착한
        # 고도 표본이 프레임보다 늦게 쌓일 수 있다.
        altitude_topic = self.get_parameter('altitude_topic').value or f'/{vehicle_name}/altitude'
        self.altitude_sub = self.create_subscription(
            Range, altitude_topic, self._altitude_callback, input_qos_profile, callback_group=navigation_group)
        # How many publishers each input has, and how many this reader can connect to, logged once at
        # the first keyframe (`[INSTR] inputs`, utils/topics.py): at start-up the bag players are not
        # up yet (scripts start them after the node), and a source with another reliability connects
        # silently to nothing.
        self._input_topics = [('sonar', sonar_image_topic, input_qos_profile),
                              ('navigation', odom_topic, input_qos_profile),
                              ('altitude', altitude_topic, input_qos_profile)]
        # The IMU the dead reckoning already reads (core/gyro_swing.py): read only with heading_bias.gyro, in the
        # navigation group — a keyframe waits for its IMU samples in the keyframe group's thread.
        if self._gyro is not None:
            imu_topic = f'/{vehicle_name}/imu'
            self.imu_sub = self.create_subscription(
                Imu, imu_topic, self._gyro.add_imu, input_qos_profile, callback_group=navigation_group)
            self._input_topics.append(('imu', imu_topic, input_qos_profile))
            self.get_logger().info(f"Subscribing to IMU (gyro compass swing): {imu_topic}")

        # Keyframe processing (FFT, scan matching, graph, loop closure, maps, publishing) runs in a
        # callback group of its own: the sonar callback queues a chosen keyframe and triggers this
        # guard condition, and _process_next_keyframe takes the keyframes in order. Everything that
        # reads or writes the factor graph runs in this group (semantic detections, camera_vo).
        self.keyframe_group = MutuallyExclusiveCallbackGroup()
        self._keyframe_gc = self.create_guard_condition(self._process_next_keyframe,
                                                        callback_group=self.keyframe_group)

        # Camera relative-motion factor between consecutive keyframes (camera_vo.*,
        # core/camera_vo_input.py). Off by default: nothing is subscribed or added.
        self.declare_parameter('camera_vo.enable', False)
        self.camera_vo = None
        if self.get_parameter('camera_vo.enable').value:
            if self.odom_type != 'odometry':
                self.get_logger().warn("camera_vo.enable needs odom_type 'odometry' (dead-reckoning poses); off")
            else:
                from stonefish_slam.core.camera_vo_input import CameraVOInput
                self.camera_vo = CameraVOInput(self, odom_topic, qos_sub_profile,
                                               callback_group=self.keyframe_group)

        # Camera loop source (core/camera_loop_input.py), the loop module's second sensor. Each
        # image's attitude and timing come from the navigation pairing's history (dead-reckoning
        # poses, odom_type 'odometry'); nav_pairer is created below, read at keyframes only — from
        # the keyframe group's thread, under the pairer's lock (SonarNavPairer.pose_at).
        # None when loop.camera.image_topic is empty or the vocabulary is unreadable (logged).
        self.camera_loop = None
        if self.loop_closure is not None and self.odom_type == 'odometry':
            from stonefish_slam.core.camera_loop_input import CameraLoopInput
            self.camera_loop = CameraLoopInput.create(self, qos_sub_profile, lambda ns: self.nav_pairer.pose_at(ns))
            if self.camera_loop is not None:
                self.loop_closure.attach_camera(self.camera_loop.recognition)

        # Stereo depth into the published 3D map (core/depth_map_input.py), off by default. It reads the loop
        # camera source's stereo images, so it needs that source with the stereo method and the C++ octree.
        self.depth_map = None
        if self.get_parameter('depth_map.enable').value:
            usable = (self.enable_3d_mapping and self.mapper_3d is not None and self.mapper_3d.use_cpp_backend
                      and self.camera_loop is not None and self.camera_loop.stereo)
            if usable:
                from stonefish_slam.core.depth_map_input import DepthMapInput
                self.depth_map = DepthMapInput(self.mapper_3d, self.camera_loop, self.get_logger())
                self.get_logger().info("depth map: stereo depth evidence into the 3D map, worker thread on")
            else:
                self.get_logger().error("depth_map.enable needs the 3D map with the C++ octree and the loop camera "
                                        "source with loop.camera.method stereo; stereo depth stays off")

        # Add debug prints for topic names
        self.get_logger().info(f"Subscribing to sonar image: {sonar_image_topic} (internal feature extraction)")
        self.get_logger().info(f"Subscribing to odom topic: {odom_topic}")
        self.get_logger().info(f"Subscribing to altitude topic: {altitude_topic}")

        # Pair each sonar frame with the odometry pose at its own stamp. The odometry
        # is a stream of 10-100 Hz samples, so the pose at the sonar stamp is had by
        # interpolation (translation linear, rotation slerp) instead of taking the
        # nearest or the first sample inside a slop, which left the DR of every
        # keyframe tens to hundreds of ms off. Subscriber callbacks run in
        # registration order.
        self.nav_pairer = SonarNavPairer(self._paired, self.feature_odom_sync_max_delay)
        # Navigation samples on their way from the navigation group to the pairing, in arrival
        # order: one producer (_nav_callback), one consumer (_sonar_callback); the queue holds
        # the pairer's history at most (NavInbox, locked). The output's reference is locked
        # inside NavRateOutput.
        self._nav_inbox = NavInbox(self.nav_pairer.horizon_ns)
        self._altitude_clock = StreamClock(self.nav_pairer.horizon_ns, 'altimeter')
        # Navigation and altimeter messages wake the pairing and the release in the sonar's group
        # (default group, _input_arrived): without that, what came after the last sonar frame (the
        # end of a recording, a sonar dropout) completed no waiting frame, and how many of the last
        # frames went on depended on whether those messages beat the last frame (rev-spread probe
        # p2 case 2, once the altimeter wait no longer settled frames ahead of its stamps).
        self._input_gc = self.create_guard_condition(self._input_arrived)
        self.nav_output = NavRateOutput()
        # Who chooses the keyframes (core/keyframe_source.py). The outside stamps come in the
        # default group, like the sonar frames they decide — one thread, so no lock.
        keyframe_source_topic = self.get_parameter('keyframe_source_topic').value
        if keyframe_source_topic:
            self.keyframe_source = ExternalStamps(self.nav_pairer.horizon_ns)
            self.keyframe_stamp_sub = self.create_subscription(
                Image, keyframe_source_topic, self._keyframe_stamp_given,
                QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                           history=HistoryPolicy.KEEP_LAST, depth=100))
            self.get_logger().info(f"Keyframes: the stamps of {keyframe_source_topic} (own rule off)")
        else:
            self.keyframe_source = OwnRule(
                lambda frame, last: is_keyframe(self.keyframe_criteria, frame, last))
        self.sonar_sub.registerCallback(self._sonar_callback)
        self.odom_sub.registerCallback(self._nav_callback)
        self.get_logger().info(
            "Pairing sonar + odom by interpolating the odometry at the sonar stamp "
            f"(max sample spacing {self.feature_odom_sync_max_delay}, frames wait up to "
            f"{self.nav_pairer.horizon_ns * 1e-9:.0f} s of stamps)")

        # pose publisher
        self.pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, SLAM_POSE_TOPIC, 10)

        # dead reckoning topic
        self.odom_pub = self.create_publisher(Odometry, SLAM_ODOM_TOPIC, 10)

        # SLAM trajectory topic
        self.traj_pub = self.create_publisher(
            PointCloud2, SLAM_TRAJ_TOPIC, qos_pub_profile)

        # constraints between poses
        self.constraint_pub = self.create_publisher(
            Marker, SLAM_CONSTRAINT_TOPIC, qos_pub_profile)

        # point cloud publisher topic
        self.cloud_pub = self.create_publisher(
            PointCloud2, SLAM_CLOUD_TOPIC, qos_pub_profile)

        # 2D map publisher
        if self.enable_2d_mapping:
            self.map_2d_pub = self.create_publisher(
                Image,
                SLAM_NS + 'mapping/map_2d_image',
                qos_profile=qos_image_pub_profile
            )
            self.get_logger().info(f"Publishing 2D map to: {SLAM_NS}mapping/map_2d_image (QoS: BEST_EFFORT)")

        # 3D map publisher
        if self.enable_3d_mapping:
            self.map_3d_pub = self.create_publisher(
                Octomap,
                SLAM_NS + 'mapping/map_3d_octomap',
                qos_profile=qos_pointcloud_pub_profile
            )
            self.get_logger().info(f"Publishing 3D map to: {SLAM_NS}mapping/map_3d_octomap (QoS: RELIABLE)")
        # The labelled 3D cloud is created in _init_semantic, not here: with the
        # feature off the topic must not exist at all.
        self.cloud_3d_pub = None
        self.qos_pointcloud_pub_profile = qos_pointcloud_pub_profile

        # tf broadcaster to show pose
        self.tf = TransformBroadcaster(self)

        # cv bridge object

    def _init_semantic(self) -> None:
        """Wires the object-detection input, or leaves the node untouched.

        Returns early — before importing vision_msgs, before creating any
        subscription or counter — when `semantic.enable` is false, so a machine
        without `vision_msgs` runs exactly the node it ran before.
        """
        self.semantic_enable = self.get_parameter('semantic.enable').value
        if not self.semantic_enable:
            return

        # Imported here, not at module scope: the dependency must not be
        # required by a run that has the feature switched off.
        from vision_msgs.msg import Detection2DArray

        self.semantic_min_conf = float(self.get_parameter('semantic.min_conf').value)
        self.landmark_enable = self.get_parameter('semantic.landmark.enable').value
        # Tied to 3D mapping on purpose: the queue below is only drained from
        # the map tick, which lives inside `if self.enable_3d_mapping`. Leaving
        # label_3d true without a mapper makes every detected keyframe pile up
        # in pending_semantic_map for the life of the process.
        self.label_3d = (self.get_parameter('semantic.label_3d').value
                         and self.enable_3d_mapping)
        # Keyframes whose detections are confirmed but whose voxels have not been
        # labelled yet. NOT the same set as `new_keyframes`: a detection can land
        # on a keyframe the mapper already consumed, and
        # `keyframes[last_map_update_kf:]` never hands that one back.
        self.pending_semantic_map = []
        if self.landmark_enable:
            self.fg.landmark_assoc_radius = float(
                self.get_parameter('semantic.landmark.assoc_radius').value)
            self.fg.landmark_sigmas = np.array([
                np.radians(float(self.get_parameter('semantic.landmark.bearing_sigma_deg').value)),
                float(self.get_parameter('semantic.landmark.range_sigma').value)])
            self.fg.robust_landmark_c = float(
                self.get_parameter('semantic.landmark.robust_c').value)
        max_delta_s = float(self.get_parameter('semantic.max_stamp_delta').value)
        timeout_s = float(self.get_parameter('semantic.pending_timeout').value)
        self.pending_semantic = PendingSemantic(
            int(max_delta_s * 1e9), int(timeout_s * 1e9))

        # 계측 카운터 (semantic). `[INSTR] semantic` 로 따로 나간다 — 기존
        # `[INSTR] counters` 줄은 off/on 어느 쪽에서도 형식이 그대로여야 한다.
        self.semantic_instr = {
            'det_received': 0,          # 구독한 Detection2DArray 메시지 수
            'det_empty': 0,             # 그중 **발행자가** 탐지 0건으로 보낸 메시지 수
                                        # (필터로 비워진 것은 아래 두 카운터가 센다)
            'det_below_conf': 0,        # min_conf 미만이라 버린 탐지 수
            'det_bad_class': 0,         # class_id 가 정수 문자열이 아니라 버린 탐지 수
            'det_duplicate': 0,         # 같은 stamp 의 **미결** 검출을 덮어쓴 횟수
                                        # (이미 소비된 stamp 의 재전송은 여기 안 잡힌다)
            'kf_stamp_collision': 0,    # 같은 stamp 의 미결 키프레임을 덮어쓴 횟수
            'det_missing': 0,           # 워터마크까지 검출이 안 온 키프레임 수
            'det_expired': 0,           # 짝지을 키프레임 없이 만료된 검출 수
            'det_matched': 0,           # 키프레임과 짝지어진 검출 메시지 수
            'det_no_labeled_peaks': 0,  # 짝은 맞았으나 bbox 안 CFAR 피크가 0
            'landmark_factors_added': 0,  # ★ "검출이 위치 추정에 쓰였다"의 유일한 증거
            'landmarks_created': 0,     # 새로 만들어진 랜드마크 변수 수
            'landmark_no_floor_range': 0,  # 경사거리 <= 낙차라 수평 성분이 없어 factor 를 안 만든 검출
            'voxels_labeled': 0,        # 역투영으로 라벨이 붙은 복셀 수(누적)
            'pose_key_mismatch': 0,     # 큐에 잡아둔 X 인덱스가 그 키프레임이 아니었다
        }

        if self.label_3d and self.enable_3d_mapping:
            self.cloud_3d_pub = self.create_publisher(
                PointCloud2, SLAM_NS + 'mapping/cloud_3d',
                qos_profile=self.qos_pointcloud_pub_profile)
            self.get_logger().info(
                f"Publishing labelled 3D cloud to: {SLAM_NS}mapping/cloud_3d")

        topic = self.get_parameter('semantic.detection_topic').value or '/sonar_yolo/detections'
        # 깊이 10 을 **유지한다** — 얕아서 검출을 놓치는 것처럼 보이지만,
        # 100 으로 늘려 같은 bag 을 재생한 결과 `det_missing` 이 오히려
        # 나빠졌다(`det_matched=37` 시점에서 4 → 71, 2026-09-02 실측).
        # 검출 콜백이 키프레임 처리와 같은 콜백 그룹(상호 배타, 2026-12-08 부터 키프레임 그룹 —
        # 그래프 · `PendingSemantic` 을 키프레임 처리와 한 스레드만 만지게)이라 ICP 도는 수백 ms 동안
        # 멈추는데, 큐를 깊게 잡으면 그 정체가 **유실**이 아니라 **지연**으로
        # 바뀐다. 매칭은 `semantic.pending_timeout`(3 s) 안에서만 성립하므로
        # 뒤늦게 꺼낸 검출은 이미 만료된 키프레임을 찾는다. 오래된 것을 버리는
        # KEEP_LAST(10) 이 이 파이프라인에서 옳은 정책이다.
        # ponytail: 진짜 지렛대는 큐 깊이가 아니라 검출 콜백을 별도 콜백 그룹으로 빼는
        # 것. `PendingSemantic` 과 `semantic_instr` 의 동시 접근 설계가 선행돼야 해서
        # 여기서는 하지 않는다.
        self.detection_sub = self.create_subscription(
            Detection2DArray, topic, self.semantic_detection_callback, 10,
            callback_group=self.keyframe_group)
        self.get_logger().info(
            f"Semantic labelling enabled: subscribing to {topic} "
            f"(max_stamp_delta={max_delta_s}s, pending_timeout={timeout_s}s, "
            f"min_conf={self.semantic_min_conf}, landmark={self.landmark_enable})")

    def _detections_from_msg(self, msg) -> np.ndarray:
        """Detection2DArray → Kx6 `[class, conf, x1, y1, x2, y2]` 픽셀 배열.

        Args:
            msg (vision_msgs.msg.Detection2DArray): 구독한 메시지.

        Returns:
            np.ndarray: (K, 6) float32. `min_conf` 미만이거나 `class_id` 가
            정수 문자열이 아닌 탐지는 카운터를 올리고 버린다 — `class_id` 는
            `vision_msgs` 규격상 문자열이라 발행자가 이름을 실을 수도 있고,
            그건 이 파이프라인이 라벨로 쓸 수 없는 값이다.
        """
        items = [
            (det.results[0].hypothesis.class_id,
             det.results[0].hypothesis.score,
             det.bbox.center.position.x, det.bbox.center.position.y,
             det.bbox.size_x, det.bbox.size_y)
            for det in msg.detections if det.results
        ]
        rows, n_below_conf, n_bad_class = detection_rows(items, self.semantic_min_conf)
        self.semantic_instr['det_below_conf'] += n_below_conf
        self.semantic_instr['det_bad_class'] += n_bad_class
        return rows

    def semantic_detection_callback(self, msg) -> None:
        """Detection2DArray 를 받아 같은 소나 프레임의 키프레임에 붙인다.

        검출은 추론 지연 때문에 그 키프레임보다 늦게 오는 것이 정상이므로,
        짝이 아직 없으면 큐에 남겨 두고 키프레임 쪽에서 집어 간다.

        Args:
            msg (vision_msgs.msg.Detection2DArray): 발행자가 이미지 header 를
                복사해 둔 메시지.
        """
        stamp_ns = _stamp_to_ns(msg.header.stamp)
        self.semantic_instr['det_received'] += 1
        if not msg.detections:
            # 발행자가 "추론했고 아무것도 없었다"로 보낸 것. 신뢰도·class_id
            # 필터로 비워진 것과 구분해야 A/B 에서 검출기 상태를 읽을 수 있다.
            self.semantic_instr['det_empty'] += 1
        dets = self._detections_from_msg(msg)

        if self.pending_semantic.has_detection(stamp_ns):
            self.semantic_instr['det_duplicate'] += 1
        pending = self.pending_semantic.offer_detection(stamp_ns, dets)
        if pending is not None:
            frame, peak_locs, pose_key = pending
            self._apply_semantic(frame, peak_locs, pose_key, dets,
                                 pre_append=False)
            # 늦게 온 검출은 slam 콜백 밖에서 소비되므로, 여기서 요약을 내지
            # 않으면 `det_matched` 증가가 로그에 영영 안 나타난다.
            self._log_instrumentation()

        # 키프레임이 더 안 생기는 구간(정지·특징 없음)에서도 큐가 자라지 않도록
        # 검출 쪽에서도 워터마크를 돌린다.
        self._expire_semantic(stamp_ns)

    def _apply_semantic(self, frame: Keyframe, peak_locs, pose_key: int, dets,
                        *, pre_append: bool) -> None:
        """검출을 키프레임의 점 라벨과 랜드마크 factor 로 굳힌다.

        Args:
            frame (Keyframe): 짝이 맞은 키프레임.
            peak_locs: 그 키프레임의 CFAR 피크 픽셀 (N, 2) `[row, col]`.
            pose_key (int): 그 키프레임이 factor graph 에서 갖는 X 인덱스.
            pre_append (bool): 키프레임 콜백 안에서 부르는가 —
                `semantic.landmark_pose_key_is_valid` 로 그대로 넘어간다.
            dets: `_detections_from_msg` 의 (K, 6) 배열.
        """
        self.semantic_instr['det_matched'] += 1
        frame.detections = dets
        frame.labels = labels_from_detections(peak_locs, dets)
        if len(dets) > 0 and not frame.labels.any():
            # bbox 는 왔는데 그 안에 CFAR 피크가 하나도 없다 — 3D 라벨이
            # 비는 원인이라 따로 센다(랜드마크 factor 와는 무관하다).
            self.semantic_instr['det_no_labeled_peaks'] += 1
        if self.landmark_enable and self.mode != 'mapping-only':
            self._add_landmark_factors(frame, pose_key, dets,
                                       pre_append=pre_append)
        if self.label_3d and len(dets) > 0:
            self.pending_semantic_map.append(frame)

    def _add_landmark_factors(self, frame: Keyframe, pose_key: int, dets,
                              *, pre_append: bool) -> None:
        """검출 하나마다 BearingRange factor 하나를 factor graph 에 넣는다.

        측정값은 **bbox 중심 픽셀**이다. 라벨이 붙은 CFAR 점의 centroid 를 쓰면
        bbox 안에 피크가 하나도 없는 프레임에서 factor 가 아예 안 생기는데, 그러면
        "검출이 위치 추정에 쓰였는가"의 답이 검출기 성능에 의존해 버린다. bbox
        중심을 쓰면 검출 1건 ⇒ factor 1건이 구성상 보장되고, factor 가 0 이 되는
        원인은 검출 부재·stamp 불일치·ISAM2 실패 셋뿐이라 카운터로 갈린다.

        Args:
            frame (Keyframe): 짝이 맞은 키프레임.
            pose_key (int): 그 키프레임의 X 인덱스.
            pre_append (bool): 키프레임 콜백 안에서 부르는가. 늦은 검출
                경로(False)는 append 동일성까지 확인한다.
            dets: (K, 6) `[class, conf, x1, y1, x2, y2]`.
        """
        # 큐에 잡아둔 X 인덱스가 정말 이 키프레임의 것인지 확인한다
        # (판정 근거는 `semantic.landmark_pose_key_is_valid` 의 docstring).
        if not landmark_pose_key_is_valid(pose_key, self.fg.keyframes, frame,
                                          pre_append=pre_append):
            self.semantic_instr['pose_key_mismatch'] += 1
            return

        for cls, _conf, x1, y1, x2, y2 in dets:
            col_c, row_c = 0.5 * (x1 + x2), 0.5 * (y1 + y2)
            bearing, rng = pixel_to_bearing_range(
                row_c, col_c,
                num_bins=self.feature_extractor.num_bins,
                num_beams=self.feature_extractor.num_beams,
                range_min=self.feature_extractor.range_min,
                range_max=self.feature_extractor.range_max,
                horizontal_fov_deg=self.feature_extractor.horizontal_fov)
            if self.feature_extractor.projection == 'altitude':
                # The plane Keyframe.points live in (core/semantic.floor_bearing_range).
                floor = floor_bearing_range(bearing, rng, frame.altitude,
                                            self.feature_extractor.sonar_tilt_rad)
                if floor is None:
                    self.semantic_instr['landmark_no_floor_range'] += 1
                    continue
                bearing, rng = floor
            world_guess = frame.pose.transformFrom(
                np.array([rng * np.cos(bearing), rng * np.sin(bearing)]))
            try:
                _j, is_new = self.fg.add_landmark_factor(
                    pose_key, int(cls), float(bearing), float(rng), world_guess)
            except Exception as e:  # noqa: BLE001 — 계측이 붙은 부가 경로다
                # A landmark factor must never take the node down: it is the
                # formal "detection was used" path, not the estimator itself.
                self.get_logger().error(f"landmark factor failed: {e}")
                continue
            self.semantic_instr['landmark_factors_added'] += 1
            if is_new:
                self.semantic_instr['landmarks_created'] += 1
            # One line per factor: which keyframe observed which landmark (the counters
            # above cannot say whether a landmark was seen again on a later pass).
            self.get_logger().info(
                f"[INSTR] landmark key={pose_key} t={_stamp_to_ns(frame.time)} cls={int(cls)} "
                f"id={_j} new={int(is_new)} bearing={float(bearing):.5f} range={float(rng):.3f}")

    def _expire_semantic(self, now_ns: int) -> None:
        """워터마크를 넘긴 미결 항목을 정리하고 센다.

        키프레임 콜백과 검출 콜백 **양쪽에서** 부른다. 한쪽에서만 부르면 다른
        쪽만 들어오는 구간(차량 정지로 키프레임이 안 생기거나, 특징이 없어
        키프레임 판정이 계속 false 인 구간)에서 큐가 무한히 자란다.

        Args:
            now_ns (int): 방금 처리한 소나 프레임의 stamp(ns).
        """
        stale_kfs, stale_dets = self.pending_semantic.expire(now_ns)
        self.semantic_instr['det_missing'] += len(stale_kfs)
        self.semantic_instr['det_expired'] += len(stale_dets)

    def _offer_keyframe_semantic(self, frame: Keyframe, peak_locs, stamp_ns: int) -> None:
        """키프레임을 미결 큐에 넣고, 워터마크를 넘긴 항목을 정리한다.

        Args:
            frame (Keyframe): 방금 만들어진 키프레임.
            peak_locs: 그 키프레임의 CFAR 피크 픽셀 (N, 2).
            stamp_ns (int): 그 소나 프레임의 stamp(ns).
        """
        # The keyframe is offered before update_graph() appends it, so the X
        # index it will get is the current length. Carrying it in the payload
        # keeps the key stable for a detection that arrives several frames later.
        pose_key = len(self.fg.keyframes)
        if self.pending_semantic.has_keyframe(stamp_ns):
            self.semantic_instr['kf_stamp_collision'] += 1
        dets = self.pending_semantic.offer_keyframe(
            stamp_ns, (frame, peak_locs, pose_key))
        if dets is not None:
            self._apply_semantic(frame, peak_locs, pose_key, dets,
                                 pre_append=True)

        self._expire_semantic(stamp_ns)

    def _label_and_publish_cloud_3d(self) -> None:
        """미결 키프레임의 검출을 복셀 라벨로 굳히고 라벨 점군을 발행한다.

        `new_keyframes` 로는 부족하다 — 검출이 늦게 도착한 키프레임은 이미
        `last_map_update_kf` 뒤로 지나가 다시는 목록에 안 들어온다. 그래서
        검출이 확정된 키프레임을 따로 모아 두었다가 여기서 비운다.
        """
        try:
            # 지도는 이 안에서 안 바뀌므로 점유 복셀을 한 번만 읽는다 —
            # 프레임마다 다시 읽으면 C++ 옥트리 순회가 M+1 번 돈다.
            cloud = self.mapper_3d.get_point_cloud()
            for frame in self.pending_semantic_map:
                self.semantic_instr['voxels_labeled'] += \
                    self.mapper_3d.label_voxels_from_keyframe(
                        self.mapper_3d.keyframe_pose_dict(frame), frame.detections,
                        points=cloud['points'])

            points, probs = cloud['points'], cloud['probabilities']
            if len(points) == 0:
                return
            labels = self.mapper_3d.labels_for_points(points)
            msg = n2r(np.c_[points, probs.reshape(-1, 1),
                            labels.reshape(-1, 1).astype(np.float64)],
                      "PointCloudXYZPL")
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "world_ned"
            self.cloud_3d_pub.publish(msg)
        except Exception as e:  # noqa: BLE001 — 부가 산출물이 매핑을 못 죽인다
            import traceback
            self.get_logger().error(
                f"labelled 3D cloud failed: {e}\n{traceback.format_exc()}")
        finally:
            # 실패한 프레임을 큐에 남기면 매 틱마다 같은 예외가 다시 난다.
            self.pending_semantic_map.clear()

    def _finalize_node_config(self) -> None:
        """Loads ICP config, extracts the robot ID, and calls configure() to finish init."""
        # get the ICP configuration from the yaml file (loaded from slam.yaml)
        icp_config = self.get_parameter('icp_config').value
        # Correspondence gates of the ICP chain, reused to rebuild its
        # correspondences for the Hessian covariance (keep everything = no file).
        self.icp_outlier_params = (float('inf'), 1.0)
        if icp_config and self.localization is not None:
            self.localization.icp.loadFromYaml(icp_config)
            try:
                self.icp_outlier_params = outlier_params_from_icp_yaml(icp_config)
            except (OSError, yaml.YAMLError) as e:
                self.get_logger().warn(f"ICP outlier gates not read from {icp_config}: {e}")

        # Extract robot ID from odometry topic
        # LOCALIZATION_ODOM_TOPIC = "/bluerov2/odometry" → rov_id = "bluerov2"
        if LOCALIZATION_ODOM_TOPIC.startswith('/'):
            parts = LOCALIZATION_ODOM_TOPIC.split('/')
            self.rov_id = parts[1] if len(parts) > 1 else ""
        else:
            self.rov_id = ""

        self.get_logger().info(f"Detected vehicle ID: '{self.rov_id}' from topic {LOCALIZATION_ODOM_TOPIC}")

        # call the configure function
        self.configure()
        self.get_logger().info("SLAM node is initialized")

        # 2D mapping uses synchronous processing (no thread needed)
        if self.enable_2d_mapping:
            self.get_logger().info("2D mapping enabled (synchronous mode)")

    def configure(self) -> None:
        """Configure SLAM noise models."""
        import gtsam

        # Create noise models using GTSAM
        prior_model = gtsam.noiseModel.Diagonal.Sigmas(np.r_[self.prior_sigmas])
        odom_model = gtsam.noiseModel.Diagonal.Sigmas(np.r_[self.odom_sigmas])
        icp_odom_model = gtsam.noiseModel.Diagonal.Sigmas(np.r_[self.icp_odom_sigmas])

        # Set noise models in factor graph
        self.fg.set_noise_models(prior_model, odom_model, icp_odom_model)
        self.fg.robust_loop_c = self.get_parameter('slam_loop_robust_c').value

    def _fft_warp_retry(self, polar_prev, polar_curr, fft_result):
        """게이트가 기각한 쌍에 역워프 1 패스를 주고 재추정한다.

        1 패스 추정 (tx, ty, dyaw) 로 프레임2 를 프레임1 격자에 되감으면 두 영상이
        대략 겹친다. 남은 회전을 다시 풀어 누적하고, **병진은 원본 직교영상에서**
        그 회전으로 다시 푼다 — 워프된 영상에서 잰 병진을 합성하면 오차가 쌓인다.

        오프라인 188 쌍 실측: 게이트 기각 32 쌍 중 12 (38%) 가 통과로 바뀌고,
        통과 156 쌍 중 4 (2.6%) 만 반대로 간다. 그래서 기각쌍에만 쓴다.

        Returns:
            새 estimate_transform 결과 dict, 또는 재추정이 실패하면 None.
        """
        self.instr['warp_attempted'] += 1
        try:
            warped = self.fft_localizer.polar_warp(
                polar_curr,
                fft_result['translation'][0],
                fft_result['translation'][1],
                fft_result['rotation'])
            res2 = self.fft_localizer.estimate_transform(polar_prev, warped)
            if not res2['success']:
                return None
            rot2 = fft_result['rotation'] + res2['rotation']
            retried = self.fft_localizer.estimate_transform(
                polar_prev, polar_curr, rotation_override=rot2)
            return retried if retried['success'] else None
        except Exception as e:
            self.get_logger().warn(f"FFT warp retry failed: {e}",
                                   throttle_duration_sec=2.0)
            return None

    def validate_fft_with_odom(self, fft_result: dict, dr_transform, dr_cov, count: bool = True):
        """
        Validate FFT result against dead reckoning odometry.

        Position: chi-square test (2 dof, loop.confidence) of FFT - navigation against the sum of
        the FFT covariance and the navigation increment's covariance — no fixed distance. While the
        DVL is lost the navigation covariance grows and the FFT is kept; with a good navigation the
        test is as tight as the two uncertainties. Rotation: still the fixed max_rotation_error.

        Args:
            fft_result: FFT estimate_transform result with covariance
            dr_transform: Dead reckoning transform (gtsam.Pose2)
            dr_cov: 2x2 position covariance of that increment (_navigation_increment_cov)

        Returns:
            (is_valid, validation_info dict)
        """
        # FFT transform
        fft_tx = fft_result['translation'][0]
        fft_ty = fft_result['translation'][1]
        fft_theta = np.radians(fft_result['rotation'])

        # DR transform
        dr_tx = dr_transform.x()
        dr_ty = dr_transform.y()
        dr_theta = dr_transform.theta()

        # Position error (m, for the log) and its chi-square distance (the test)
        pos_error = np.sqrt((fft_tx - dr_tx)**2 + (fft_ty - dr_ty)**2)
        fft_cov = fft_result.get('covariance')
        fft_cov_xy = (np.asarray(fft_cov, dtype=float)[:2, :2] if fft_cov is not None
                      else np.full((2, 2), np.nan))
        pos_d2 = agreement_d2((fft_tx, fft_ty), fft_cov_xy, (dr_tx, dr_ty), dr_cov)

        # Rotation error (wrap to [-pi, pi])
        rot_error = abs(fft_theta - dr_theta)
        rot_error = min(rot_error, 2*np.pi - rot_error)

        # Validation info
        info = {
            'fft': (fft_tx, fft_ty, np.degrees(fft_theta)),
            'dr': (dr_tx, dr_ty, np.degrees(dr_theta)),
            'pos_err': pos_error,
            'pos_d2': pos_d2,
            'rot_err_deg': np.degrees(rot_error),
            'pos_threshold': self.fft_pos_chi2,
            'rot_threshold_deg': np.degrees(self.fft_max_rot_error),
            'reasons': []
        }

        # Validation checks
        if not pos_d2 <= self.fft_pos_chi2:
            info['reasons'].append('pos')
        if rot_error > self.fft_max_rot_error:
            info['reasons'].append('rot')

        # I6 — 기각 사유를 나눠 센다. `use_dr_rotation: true` 에서는 회전 오차가
        # 항등 0 이라 'rot' 이 영영 0 으로 나와야 한다(회전 게이트 사문화 가설).
        # 그게 실측되면 17% 기각의 분모와 사유가 확정된다.
        # 키를 f-string 으로 만들지 않는 이유는 두 가지다 — 선언에 없는 사유가
        # 추가되면 KeyError 로 죽고, 정적 검증(테스트)이 닿지 않는다.
        # count=False 는 역워프 재시도의 재검증이다 — 기각 카운터는 1 패스 기준을
        # 유지해야 `warp_rescued` 의 분모(reject_*)가 과거 런과 비교 가능하다.
        if count and 'pos' in info['reasons']:
            self.instr['reject_pos'] += 1
        if count and 'rot' in info['reasons']:
            self.instr['reject_rot'] += 1

        # I7~I10 — 판정에 쓰지 않고 기록만 하는 값들. FFT 가 이미 계산해 반환
        # dict 에 실어 보내는데 아무도 읽지 않던 것들이라 소비만 추가한다.
        #   I7  dr_ty  : 기각이 |ty| 큰 구간에 몰리면 ty 부호 오류, 균등하면 게이트가 빡빡한 것
        #   I8  peak   : 품질 게이트 임계값을 정하려면 분포가 먼저 필요하다(P1-5)
        #   I9  cov    : FFT 자체 불확실도가 DR 불일치를 예측하는지 상관 분석용
        #   I10 rot_fft: `use_dr_rotation` 을 끌 수 있는지 판단할 유일한 근거
        # np.diag 는 입력 차원에 따라 길이가 달라진다 — 2x2 면 길이 2, 1-D 면 정사각
        # 행렬. 로그 한 줄 때문에 IndexError 가 나면 caller 의 broad except 가 그걸
        # FFT 실패로 바꾸므로 "계측은 판정을 바꾸지 않는다" 는 전제가 깨진다.
        # 길이를 3 으로 못 박아 그 경로 자체를 없앤다(적대 검증 NIT).
        cov = fft_result.get('covariance')
        cov_diag = tuple(np.ravel(np.diag(np.atleast_2d(cov)))) if cov is not None else ()
        cov_diag = cov_diag + (np.nan,) * 3
        self.get_logger().info(
            f"[INSTR] gate pos_err={pos_error:.3f} pos_d2={pos_d2:.2f} rot_err_deg={np.degrees(rot_error):.2f} "
            f"dr_ty={dr_ty:.3f} "
            f"rot_peak={fft_result.get('rot_peak', float('nan')):.4f} "
            f"trans_peak={fft_result.get('trans_peak', float('nan')):.4f} "
            f"cov=({cov_diag[0]:.4f},{cov_diag[1]:.4f},{cov_diag[2]:.4f}) "
            f"rot_fft={fft_result.get('rotation_fft', float('nan')):.2f} "
            f"rot_used={fft_result['rotation']:.2f} "
            f"dr_rot_override={fft_result.get('rotation_override_used', False)} "
            f"reasons={'|'.join(info['reasons']) or 'none'}"
        )

        return len(info['reasons']) == 0, info

    def _note_sync_offset(self, sonar_stamp, odom_stamp) -> None:
        """Accumulates the sonar − odom header-stamp offset of one paired frame."""
        dt = (_stamp_to_ns(sonar_stamp) - _stamp_to_ns(odom_stamp)) * 1e-9
        if self.nav_pairer is not None:
            # The pose is interpolated at the sonar stamp, so the stamp difference
            # is 0; what says how stale the pose is = the distance to the farther sample
            # it was interpolated from (the held sample when one was held).
            dt = self.nav_pairer.stats['age_last_s']
        s = self.sync_stats
        s['t_ns'] = _stamp_to_ns(sonar_stamp)
        s['pairs'] += 1
        s['abs_sum'] += abs(dt)
        s['abs_max'] = max(s['abs_max'], abs(dt))
        s['last'] = dt

    def _sync_line(self) -> str:
        """`[INSTR] sync` — pair offset of this keyframe and the running |offset| stats.

        A line of its own, once per keyframe: `grep '\\[INSTR\\] sync'` gives the
        series. The pose is interpolated at the sonar stamp, so dt is the age of the
        pose: the distance to the farther of the two samples it was interpolated from (the
        held sample's distance when a dropout made it hold one; `held` counts those).
        `nearest_*` and `gap_max` describe the sample spacing. `t` is the sonar stamp
        (ns) of this keyframe. Taken when the sonar callback chooses the keyframe and logged
        when its processing starts (_process_keyframe adds how long it waited); `sel_lag` is the
        node clock minus `t` at the choice, how far the choosing is behind the input.
        `alt_waiting` is the paired frames still waiting for the altimeter, `alt_stalled` how many
        frames went on a stalled altimeter and `alt_stall_wait_max` the most navigation data time
        (s) one of those waited past its stamp (_altitude_settled). `dropped_timeback` and
        `alt_dropped_timeback` count the frames dropped, waiting in the pairer or for the
        altimeter, because navigation's time jumped back past them.
        """
        s = self.sync_stats
        mean = s['abs_sum'] / s['pairs'] if s['pairs'] else float('nan')
        extra = ""
        p = self.nav_pairer
        if p is not None:
            st = p.stats
            near_mean = st['nearest_abs_sum_s'] / st['emitted'] if st['emitted'] else float('nan')
            extra = (f" interp=1 nearest_mean={near_mean:.4f} nearest_max={st['nearest_abs_max_s']:.4f} "
                     f"gap_max={st['gap_max_s']:.4f} pending={p.pending} "
                     f"held={st['held']} dropped_old={st['dropped_old']} dropped_gap={st['dropped_gap']} "
                     f"dropped_overflow={st['dropped_overflow']} dropped_timeback={st['dropped_timeback']}")
        lag = (self.get_clock().now().nanoseconds - s['t_ns']) * 1e-9
        a = self.altitude_wait_stats
        return (f"[INSTR] sync dt={s['last']:+.4f} abs_mean={mean:.4f} abs_max={s['abs_max']:.4f} "
                f"pairs={s['pairs']} slop={self.feature_odom_sync_max_delay} "
                f"t={s['t_ns']}" + extra + f" sel_lag={lag:.3f}"
                f" alt_waiting={len(self._frames_waiting_altitude)} alt_stalled={a['stalled']}"
                f" alt_stall_wait_max={a['stall_wait_max_s']:.3f}"
                f" alt_dropped_timeback={a['dropped_timeback']}")

    def _lignav_anchor_callback(self, msg: Odometry) -> None:
        """Buffers ground truth (world_ned) for the privileged LIGnav anchor."""
        self.lignav_anchor.add_ground_truth(_stamp_to_ns(msg.header.stamp), r2g(msg.pose.pose))

    def _sonar_callback(self, sonar_msg) -> None:
        """Sonar frame -> the pairer, after the navigation received so far (default group).

        The queued navigation samples go in first, in arrival order; each may complete a
        waiting frame, which the pairer emits (_paired). The frame then waits in the pairer
        until navigation reaches its stamp, and paired frames wait for the altimeter
        (_release_paired_frames) — released here too, as altimeter samples come in between.
        """
        for sample in self._nav_inbox.drain():
            self.nav_pairer.add_nav(*sample)
        self.nav_pairer.add_sonar(_stamp_to_ns(sonar_msg.header.stamp), sonar_msg)
        self._release_paired_frames()

    def _input_arrived(self) -> None:
        """Guard-condition callback (default group, the sonar's): navigation or altimeter data came.

        Pairs and releases what it completes, as the sonar callback does, without a new frame.
        Triggers that come while it waits or runs fire it once.
        """
        for sample in self._nav_inbox.drain():
            self.nav_pairer.add_nav(*sample)
        self._release_paired_frames()

    def _nav_callback(self, msg) -> None:
        """Odometry sample (Odometry | LIGnav), navigation group: the SLAM output, and the pairing's queue."""
        pose = lignav_local_pose3(msg) if self.odom_type == 'lignav' else r2g(msg.pose.pose)
        self._nav_inbox.push(_stamp_to_ns(msg.header.stamp), pose, msg)
        self._input_gc.trigger()
        self._publish_nav_rate_pose(msg, pose)

    def _publish_nav_rate_pose(self, msg, pose) -> None:
        """Navigation sample -> /slam/pose + /slam/odom at its stamp.

        The latest optimized keyframe composed with the navigation since it
        (core/nav_rate_output.py). Runs in the navigation group, while a keyframe may be
        processed in the default group: it reads only `nav_output` (locked) and the LIGnav
        anchor's T0, which the keyframe path fixes once and never changes, and writes no
        estimation state. Nothing is published before the first keyframe nor, anchor on,
        before the anchor is fixed.

        Args:
            msg (Odometry | LIGnav): the navigation message
            pose (gtsam.Pose3): its pose, as `_nav_callback` read it (LIGnav: its own frame)
        """
        if self.odom_type == 'lignav':
            if self.lignav_anchor is not None:
                T0 = self.lignav_anchor.T0
                if T0 is None:
                    return
                pose = T0.compose(pose)
            twist = Twist()                    # as _lignav_to_world_odom: LIGnav has no angular rate
            twist.linear.x = float(msg.velocity_vehicle.vx)
            twist.linear.y = float(msg.velocity_vehicle.vy)
            twist.linear.z = float(msg.velocity_vehicle.vz)
        else:
            twist = msg.twist.twist
        out = self.nav_output.pose_at(pose)
        if out is not None:
            self.publish_pose(msg.header.stamp, out[0], out[1], twist)

    def _paired(self, sonar_msg, pose, nav_msg) -> None:
        """A sonar frame with the odometry pose at its own stamp -> the altimeter wait -> the SLAM callback."""
        stamp = sonar_msg.header.stamp
        if self.odom_type == 'lignav':
            odom_msg = self._lignav_to_world_odom(pose, stamp, nav_msg)
        else:
            odom_msg = Odometry()
            odom_msg.header.stamp = stamp
            odom_msg.header.frame_id = nav_msg.header.frame_id
            odom_msg.child_frame_id = nav_msg.child_frame_id
            odom_msg.pose.pose = g2r(pose)
            odom_msg.pose.covariance = nav_msg.pose.covariance
            odom_msg.twist.twist = nav_msg.twist.twist       # of the nearer sample
        if odom_msg is not None:
            self._frames_waiting_altitude.append((sonar_msg, odom_msg))
            self._release_paired_frames()

    def _release_paired_frames(self) -> None:
        """Paired frames -> the SLAM callback, in order, once their altitude is settled (sonar thread).

        A frame is projected with the altimeter sample at or before its stamp (_altitude_at).
        Navigation waits for the frame's stamp in the pairer, but the altimeter is a stream of its
        own and can be behind both: a frame chosen at once could take an older sample than one
        still on its way, and the choice would depend on thread timing again (a 1-CPU replay took a
        sample 0.5 s old — tracks/spread.md §4.9; a cut-off by the altimeter's usual lag plus its
        period, tried first, still let 0.46-2.27 s old samples in — §4.11). So a frame goes on only
        when _altitude_settled says no sample at or before its stamp can still arrive. A frame more
        than navigation's history ahead of navigation's newest stamp is from before time jumped
        back (NavInbox follows the jump): it is dropped, as the pairer drops the frames waiting then.
        """
        while self._frames_waiting_altitude:
            sonar_msg, odom_msg = self._frames_waiting_altitude[0]
            stamp_ns = _stamp_to_ns(sonar_msg.header.stamp)
            nav = self._nav_inbox.newest_ns
            if nav is not None and stamp_ns - nav > self.nav_pairer.horizon_ns:
                self._frames_waiting_altitude.popleft()
                self.altitude_wait_stats['dropped_timeback'] += 1
                continue
            if not self._altitude_settled(stamp_ns):
                return
            self._frames_waiting_altitude.popleft()
            self.slam_callback_integrated(sonar_msg, odom_msg)

    def _altitude_settled(self, stamp_ns: int) -> bool:
        """Can no altimeter sample stamped at or before `stamp_ns` still arrive?

        The altimeter's messages arrive in stamp order (reliable, one writer), valid or not, so the
        newest message stamp seen says how far its data has come — the way the pairer waits for
        navigation. Settled when
        - the newest message is at or after the stamp. An invalid one (no bottom lock: inf, 0)
          counts too: its value is dropped and the frame keeps the last valid one, but nothing at or
          before the stamp is still coming;
        - the altimeter has been silent for navigation's whole history (`nav_pairer.horizon_ns`, the
          30 s the pairer keeps) — since its last message, or since navigation's first sample when
          none has come (start-up, or time went back): the frame goes with the last valid sample,
          or none. When the altimeter speaks again after such a silence, its first sample trims
          the history to 30 s before it, so frames still waiting then may get none instead (how
          many depends on load: 0 light, up to 55 under heavy load in the closure-review probe;
          42d61eb did the same).
        Nothing else: no cut-off by how late the altimeter usually is, nor by its interval (the
        newest stamp plus the shortest interval seen, tried in 42d61eb, is no bound on the next
        stamp — jittered stamps let thread timing choose again, rev-spread probes p2 case 1, p3).
        A late message and a stopped altimeter look the same until one arrives.
        ponytail: the 30 s is navigation's history length, borrowed — it is not derived from how
        long altimeter outages last. A frame released by it goes with the sample at or before its
        stamp that has arrived by then, so when the altimeter speaks again around that moment the
        frames near it differ from run to run (as the moment depends on thread timing). Until then
        an altimeter that sends no message while it has no fix (driver down, or a driver that drops
        the topic on loss of bottom lock) holds every frame, and the corrections reach /slam/odom up
        to 30 s late (navigation-rate output itself is not held). The evaluation DVL-outage bags keep
        sending valid altitude; whether the vehicle's DVL driver sends invalid values during an
        outage is not checked (tracks/spread.md §4.12). Upgrade path, the operator's decision: a
        status signal from the driver (fix lost) or the dead-reckoning node's DVL validity, to
        settle frames at once during such an outage.
        """
        with self._altitude_lock:
            seen = self._altitude_clock.newest_ns
        if seen is not None and seen >= stamp_ns:
            return True
        nav = self._nav_inbox.newest_ns
        since = seen if seen is not None else self._nav_inbox.first_ns
        if nav is not None and nav - since > self.nav_pairer.horizon_ns:
            s = self.altitude_wait_stats
            s['stalled'] += 1
            s['stall_wait_max_s'] = max(s['stall_wait_max_s'], (nav - stamp_ns) * 1e-9)
            return True
        return False

    def _lignav_to_world_odom(self, local, stamp, nav_msg):
        """LIGnav pose (dead reckoning) -> Odometry.

        Without `lignav_gt_anchor_topic` (default) the pose stays in the LIGnav
        frame as it is and every frame is used. With it (privileged), the anchor
        T0 = W(t0) * L(t0)^-1 is fixed from ground truth interpolated at the
        first usable stamp t0; after that world = T0 * L(t), so relative
        DR motion is kept exactly (core/lignav.py).

        Args:
            local (gtsam.Pose3): the LIGnav pose at `stamp` (interpolated).
            stamp (builtin_interfaces.msg.Time): the sonar frame's stamp.
            nav_msg (nav_interfaces.msg.LIGnav): the LIGnav sample nearest to
                `stamp`; its header frame and velocity are used.

        Returns:
            Odometry stamped `stamp`, with the body-frame linear velocity of
            `nav_msg` (angular velocity stays zero: LIGnav has none, so the
            `keyframe_max_angular_vel` blur gate cannot act on this input), or
            None — anchor on only — while no ground truth brackets the stamp
            yet; the caller skips that frame.
        """
        if self.lignav_anchor is None:
            world = local
        else:
            anchored = self.lignav_anchor.T0 is not None
            world = self.lignav_anchor.to_world(local, _stamp_to_ns(stamp))
            if world is None:
                self.get_logger().warn(
                    "LIGnav: no ground truth around this stamp yet for the anchor — skipping frame",
                    throttle_duration_sec=5.0)
                return None
            if not anchored:
                r = self.lignav_anchor.residual
                self.get_logger().info(
                    "LIGnav anchor (world_ned) set from ground truth interpolated at the LIGnav "
                    f"stamp (bracket -{r['dt_prev_s']:.3f}/+{r['dt_next_s']:.3f} s). Residual vs "
                    f"nearest sample {r['nearest_trans_m']:.3f} m / {r['nearest_rot_deg']:.2f} deg, "
                    f"vs latest received {r['latest_trans_m']:.3f} m / {r['latest_rot_deg']:.2f} deg")
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = nav_msg.header.frame_id
        odom.pose.pose = g2r(world)
        odom.twist.twist.linear.x = float(nav_msg.velocity_vehicle.vx)
        odom.twist.twist.linear.y = float(nav_msg.velocity_vehicle.vy)
        odom.twist.twist.linear.z = float(nav_msg.velocity_vehicle.vz)
        return odom

    def slam_callback_integrated(self, sonar_msg, odom_msg: Odometry) -> None:
        """A paired sonar frame -> chosen as a keyframe or not (sonar callback, default group).

        Every frame the pairer emits comes here, in arrival order. The choice reads only the
        frame (stamp, dead reckoning, twist, image), the altimeter sample at its stamp and the
        last keyframe chosen — not the factor graph and not the time processing takes — so the
        same input gives the same keyframes run after run (tracks/spread.md). Features are
        extracted only for a frame the motion test picks; one without features is not a
        keyframe and the next frame is tried. A chosen keyframe is queued for
        _process_next_keyframe, which runs in the keyframe group.

        Args:
            sonar_msg (Image | CompressedImage): Sonar image message (polar
                coordinates); type follows the sonar_compressed parameter
            odom_msg (Odometry): Dead reckoning; odom_type 'lignav' arrives as an
                Odometry too, stamped like the sonar frame (see _paired).
        """
        self._note_sync_offset(sonar_msg.header.stamp, odom_msg.header.stamp)

        stamp = sonar_msg.header.stamp
        frame = Keyframe(False, stamp, r2g(odom_msg.pose.pose))
        # is_keyframe() 의 모션블러 조건이 twist 를 읽으므로 판정 **전에** 채운다.
        frame.twist = odom_msg.twist.twist
        # Navigation's own x, y position covariance (core/nav_covariance.py); all zeros = not
        # reported (e.g. /lig_nav), and the q random walk stands in.
        nav_cov = np.asarray(odom_msg.pose.covariance, dtype=float).reshape(6, 6)[:2, :2]
        frame.dr_cov = nav_cov if np.any(nav_cov != 0.0) else None
        # The source says which frames are keyframe candidates (core/keyframe_source.py): the own
        # rule answers for this frame at once; stamps from outside may decide earlier frames now.
        for chosen, (chosen_sonar, chosen_odom) in self.keyframe_source.offer(
                frame, (sonar_msg, odom_msg), self._last_chosen):
            self._take_keyframe(chosen, chosen_sonar, chosen_odom)

    def _keyframe_stamp_given(self, msg) -> None:
        """A keyframe chosen outside this node (keyframe_source_topic; default group, the sonar's).

        Only the header stamp is read: our frame of the sonar message it names is the keyframe.
        """
        for chosen, (chosen_sonar, chosen_odom) in self.keyframe_source.on_stamp(
                _stamp_to_ns(msg.header.stamp)):
            self._take_keyframe(chosen, chosen_sonar, chosen_odom)

    def _take_keyframe(self, frame, sonar_msg, odom_msg) -> None:
        """A keyframe candidate -> features -> the keyframe queue (or dropped: no features)."""
        stamp = sonar_msg.header.stamp
        self.altitude_m = self._altitude_at(_stamp_to_ns(stamp))
        # The points (feature extraction reads altitude_m) and the keyframe (frame.altitude: FFT seed,
        # loop footprint) take the sonar's own floor drop; the altimeter value where it finds none.
        drop = None
        if self.floor_drop is not None:
            altimeter = self.altitude_m
            drop = self._first_return_drop(sonar_msg, odom_msg)
            if drop[0] is not None:
                self.altitude_m = drop[0]
        try:
            if self.semantic_enable:
                points, peak_locs = \
                    self.feature_extractor.extract_features_with_pixels(sonar_msg)
            else:
                # Unchanged call on the off path — extract_features delegates,
                # so the baseline run executes exactly what it did before.
                points = self.feature_extractor.extract_features(sonar_msg)
                peak_locs = None
            # I8 — 특징을 뽑은 프레임(키프레임 후보) 수와 점 수 합.
            self.instr['feat_frames'] += 1
            self.instr['feat_points_sum'] += len(points)
        except Exception as e:
            self.get_logger().error(f"Feature extraction failed: {e}")
            return
        if len(points) == 0 or np.isnan(points[0, 0]):
            return                     # not a keyframe; the next frame is tested against the same one

        frame.status = True
        frame.altitude = self.altitude_m
        if drop is not None:
            frame.sonar_attitude = drop[2:]
            self.get_logger().info(
                f"[INSTR] drop t={_stamp_to_ns(stamp)} src={'edge' if drop[0] is not None else 'altimeter'} "
                f"h={frame.altitude if frame.altitude is not None else float('nan'):.3f} "
                f"altimeter={altimeter if altimeter is not None else float('nan'):.3f} beams={drop[1]} "
                f"roll={np.degrees(drop[2]):.2f} pitch={np.degrees(drop[3]):.2f}")
        frame.sync_line = self._sync_line()
        self._last_chosen = frame
        self._keyframes_waiting.append((frame, sonar_msg, points, peak_locs, time.monotonic()))
        self._keyframe_gc.trigger()

    def _process_next_keyframe(self) -> None:
        """Guard-condition callback (keyframe group): process the oldest waiting keyframe.

        One per call, then trigger again while keyframes wait: triggers that arrive while it
        runs fire it once, and one keyframe per call lets shutdown wait for at most one.
        """
        if not self._keyframes_waiting:
            return
        frame, sonar_msg, points, peak_locs, queued = self._keyframes_waiting.popleft()
        self._process_keyframe(frame, sonar_msg, points, peak_locs, time.monotonic() - queued)
        if self._keyframes_waiting:
            self._keyframe_gc.trigger()

    def _process_keyframe(self, frame: Keyframe, sonar_msg, points, peak_locs, waited: float) -> None:
        """One chosen keyframe through FFT, scan matching, the graph, loop closure and the maps.

        Runs in the keyframe group, in the order the keyframes were chosen. Reads the altitude the
        keyframe carries, not the live one.

        Args:
            frame (Keyframe): the chosen keyframe (status True, stamp, dead reckoning, altitude)
            sonar_msg (Image | CompressedImage): its sonar image
            points (np.ndarray): its features (sonar frame, metres)
            peak_locs (np.ndarray | None): their pixels (semantic labelling only)
            waited (float): seconds it waited in the queue (logged)
        """
        self.get_logger().info(
            f"{frame.sync_line} kf_wait={waited:.3f} kf_queue={len(self._keyframes_waiting)}")
        if self._input_topics is not None:                  # once, at the first keyframe
            self.get_logger().info("[INSTR] inputs " + publisher_counts(self, self._input_topics))
            self._input_topics = None
        self.keyframe_altitude = frame.altitude
        if self.localization is not None:
            self.localization.oculus.altitude_m = frame.altitude    # FFT reads it there

        # Convert sonar image for mapping and FFT localization
        sonar_image = None
        polar_sonar = None
        if self.enable_2d_mapping or self.enable_3d_mapping or self.fft_enable:
            try:
                if self.sonar_compressed:
                    sonar_image = self.bridge.compressed_imgmsg_to_cv2(
                        sonar_msg, desired_encoding="passthrough")
                    if sonar_image.ndim == 3:
                        import cv2 as _cv2
                        sonar_image = _cv2.cvtColor(sonar_image, _cv2.COLOR_BGR2GRAY)

                    # FFT localization reuses the decoded mono8 polar image
                    # (CompressedImage has no raw height/width buffer to reshape)
                    if self.fft_enable:
                        polar_sonar = sonar_image
                else:
                    sonar_image = self.bridge.imgmsg_to_cv2(sonar_msg, desired_encoding="mono8")

                    # FFT localization (polar sonar image 필요)
                    if self.fft_enable:
                        # Polar image는 sonar_msg.data를 직접 변환
                        polar_sonar = np.frombuffer(sonar_msg.data, dtype=np.uint8).reshape(
                            sonar_msg.height, sonar_msg.width
                        )

            except Exception as e:
                self.get_logger().error(f"Failed to convert sonar image: {e}")

        # The keyframe's pose: the latest processed keyframe moved by dead reckoning since it
        if self.fg.keyframes:
            dr_odom = self.fg.current_keyframe.dr_pose.between(frame.dr_pose)
            frame.update(self.fg.current_keyframe.pose.compose(dr_odom))

        # Add points
        frame.points = points
        # Keep the label array the same length as the points it indexes;
        # the Keyframe was constructed before the points were known.
        frame.labels = np.zeros(len(points), np.uint8)

        # Add sonar image to frame
        if sonar_image is not None:
            frame.image = sonar_image
            frame.sonar_time = sonar_msg.header.stamp

        # Pair this keyframe with its detection. The detection normally
        # arrives later (YOLO inference lag), so this only queues it; the
        # detection callback finishes the job when it lands.
        if self.semantic_enable:
            self._offer_keyframe_semantic(
                frame, peak_locs, _stamp_to_ns(sonar_msg.header.stamp))

        # FFT localization (only for keyframes)
        if self.fft_enable and self.prev_polar_sonar is not None and polar_sonar is not None:
            try:
                polar_prev = self.prev_polar_sonar.copy()
                polar_curr = polar_sonar.copy()

                # DR 회전 추출 (use_dr_rotation 설정 시)
                rotation_override = None
                if self.fft_use_dr_rotation and self.fg.keyframes:
                    dr_transform = self.fg.current_keyframe.dr_pose.between(frame.dr_pose)
                    rotation_override = np.degrees(dr_transform.theta())

                fft_result = self.fft_localizer.estimate_transform(
                    polar_prev, polar_curr,
                    rotation_override=rotation_override
                )

                if fft_result['success']:
                    # Validate with odometry if enabled
                    fft_valid = True
                    val_info = None

                    if self.fft_validate and self.fg.keyframes:
                        # Get DR transform between keyframes
                        dr_transform = self.fg.current_keyframe.dr_pose.between(frame.dr_pose)
                        dr_cov = self._navigation_increment_cov(frame)
                        dr_cov = (np.diag(np.square(self.odom_sigmas[:2])) if dr_cov is None
                                  else dr_cov[:2, :2])
                        fft_valid, val_info = self.validate_fft_with_odom(
                            fft_result, dr_transform, dr_cov)

                        # 게이트가 기각했다. DR 로 버리기 전에 역워프 1 패스를 준다 —
                        # 1 패스 추정을 되감아 두 영상을 겹친 뒤 남은 회전을 다시 풀고,
                        # 그 회전으로 원본에서 병진을 재추정한다. 오프라인 188 쌍에서
                        # 기각쌍의 38% 가 구제됐고 통과쌍은 건드리지 않는다(finding/023).
                        if not fft_valid and self.fft_warp_retry:
                            retried = self._fft_warp_retry(
                                polar_prev, polar_curr, fft_result)
                            if retried is not None:
                                ok2, info2 = self.validate_fft_with_odom(
                                    retried, dr_transform, dr_cov, count=False)
                                if ok2:
                                    fft_result, fft_valid, val_info = retried, True, info2
                                    self.instr['warp_rescued'] += 1

                    if fft_valid:
                        # FFT valid - use FFT result
                        frame.fft_transform = n2g(
                            (fft_result['translation'][0],
                             fft_result['translation'][1],
                             np.radians(fft_result['rotation'])),
                            "Pose2"
                        )
                        frame.fft_covariance = fft_result.get('covariance', None)
                        frame.fft_success = True
                        frame.fft_is_dr_fallback = False

                        # Log: USE FFT [DR_ROT] | FFT(...) DR(...) | Δ(...)
                        if val_info:
                            mode_str = "[DR_ROT]" if fft_result.get('rotation_override_used', False) else "[FFT_ROT]"
                            fft = val_info['fft']
                            dr = val_info['dr']
                            self.get_logger().info(
                                f"USE FFT {mode_str} | FFT({fft[0]:.2f},{fft[1]:.2f},{fft[2]:.1f}°) "
                                f"DR({dr[0]:.2f},{dr[1]:.2f},{dr[2]:.1f}°) | "
                                f"Δ({val_info['pos_err']:.2f}m,{val_info['rot_err_deg']:.1f}°)"
                            )
                    else:
                        # Log: USE DR | FFT(...) DR(...) | reason
                        fft = val_info['fft']
                        dr = val_info['dr']
                        reasons = []
                        if 'pos' in val_info['reasons']:
                            reasons.append(f"pos {val_info['pos_err']:.2f}m d2 {val_info['pos_d2']:.1f}"
                                           f">{val_info['pos_threshold']:.1f}")
                        if 'rot' in val_info['reasons']:
                            reasons.append(f"rot {val_info['rot_err_deg']:.1f}>{val_info['rot_threshold_deg']:.1f}°")
                        self.get_logger().warn(
                            f"USE DR  | FFT({fft[0]:.2f},{fft[1]:.2f},{fft[2]:.1f}°) "
                            f"DR({dr[0]:.2f},{dr[1]:.2f},{dr[2]:.1f}°) | "
                            f"{', '.join(reasons)}",
                            throttle_duration_sec=1.0
                        )
                        frame.fft_transform = dr_transform
                        frame.fft_covariance = None
                        frame.fft_success = True  # Still mark as success to use DR transform
                        frame.fft_is_dr_fallback = True  # Flag for DR fallback
                else:
                    self.get_logger().warn("FFT localization failed", throttle_duration_sec=2.0)
                    frame.fft_success = False

            except Exception as e:
                self.get_logger().error(f"FFT localization error: {e}")
                frame.fft_success = False

        # Update prev_polar_sonar for next keyframe (FFT only)
        if self.fft_enable and polar_sonar is not None:
            self.prev_polar_sonar = polar_sonar.copy()

        # Conditional localization processing
        if self.mode != 'mapping-only':
            self._localize_frame(frame)
        else:
            # mapping-only mode: use DR pose directly
            frame.pose = frame.dr_pose
            self.fg.keyframes.append(frame)
            self.get_logger().info(
                f"Keyframe added (mapping-only): #{len(self.fg.keyframes)}, "
                f"DR pose=({frame.dr_pose.x():.2f}, {frame.dr_pose.y():.2f}, {frame.dr_pose.theta():.3f}), "
                f"points={len(points)}, has_image={frame.image is not None}"
            )

        # 5. Update 2D/3D maps immediately (synchronous)
        if (self.enable_2d_mapping or self.enable_3d_mapping) and (len(self.fg.keyframes) - self.last_map_update_kf >= self.map_update_interval):
            new_keyframes = self.fg.keyframes[self.last_map_update_kf:]

            if new_keyframes:
                try:
                    # Update 2D map if enabled
                    if self.enable_2d_mapping and self.mapper:
                        source_frame = 'base_link_frd' if self.rov_id == "" else f"{self.rov_id}/base_link_frd"

                        self.mapper.update_global_map_from_slam(
                            new_keyframes,
                            tf2_buffer=None,
                            target_frame='world_ned',
                            source_frame=source_frame
                        )

                        map_image = self.mapper.get_map_image()
                        if map_image is not None and map_image.size > 0:
                            image_msg = self.bridge.cv2_to_imgmsg(map_image, encoding="mono8")
                            image_msg.header.stamp = self.get_clock().now().to_msg()
                            image_msg.header.frame_id = "world_ned"
                            self.map_2d_pub.publish(image_msg)
                            self.get_logger().info(
                                f"Published 2D map: {map_image.shape[1]}x{map_image.shape[0]} pixels, "
                                f"{len(new_keyframes)} new keyframes"
                            )

                    # Update 3D map if enabled
                    if self.enable_3d_mapping and self.mapper_3d:
                        # With the stereo depth worker on (depth_map.enable), the octree is shared with it:
                        # this block holds the map while it updates and reads it (core/depth_map_input.py).
                        if self.depth_map is not None:
                            self.depth_map.map_lock.acquire()
                        try:
                            self.mapper_3d.update_map_from_slam(
                                new_keyframes
                            )
                            if self.depth_map is not None:      # depth evidence worked since the last keyframe:
                                self.depth_map.join_ready()     # the map is written here only, before it is published

                            octomap_msg = self.mapper_3d.get_octomap_msg(
                                frame_id='world_ned',
                                stamp=self.get_clock().now().to_msg()
                            )

                            if len(octomap_msg.data) > 0:
                                self.map_3d_pub.publish(octomap_msg)
                                self.get_logger().info(
                                    f"Published 3D octomap: {len(octomap_msg.data)} bytes"
                                )

                            if self.semantic_enable and self.label_3d:
                                self._label_and_publish_cloud_3d()
                        except Exception as e:
                            import traceback
                            self.get_logger().error(f"3D mapping update failed: {e}\n{traceback.format_exc()}")
                        finally:
                            if self.depth_map is not None:
                                self.depth_map.map_lock.release()
                        if self.depth_map is not None:      # after the sonar image of each keyframe is in
                            for kf in new_keyframes:
                                self.depth_map.keyframe(kf)

                    # Update counter AFTER both 2D and 3D mapping
                    self.last_map_update_kf = len(self.fg.keyframes)

                except Exception as e:
                    import traceback
                    self.get_logger().error(f"Synchronous mapping failed: {e}\n{traceback.format_exc()}")

        # Track keyframe count
        self.mapping_stats['keyframes_total'] = len(self.fg.keyframes)

        if self.localization is not None:
            self.localization.current_frame = frame
        self.publish_all()

    def _localize_frame(self, frame):
        # Sequential scan matching
        if not self.fg.keyframes:
            self.fg.add_prior_factor(frame)
        else:
            self.add_sequential_scan_matching(frame)

        if self.camera_vo is not None:
            key = self.fg.current_key
            hb = self.fg.heading_bias   # with the state: translation only (HeadingBiasModel.translation_only)
            f, info = self.camera_vo.factor(frame.time.sec + frame.time.nanosec * 1e-9,
                                            key - 1 if self.fg.keyframes else None, key,
                                            hb.translation_only if hb is not None and hb.state else None)
            if f is not None:
                self.fg.graph.add(f)
            self.get_logger().info(f"[INSTR] camvo key={key} added={f is not None} " +
                                   ' '.join(f'{k}={v}' for k, v in info.items()))

        # Gyro compass swing: the filter's (B, C) increment on Theta, before this keyframe's loop try
        # (the offline replay's place too). The navigation's first stamp is where dead reckoning zeroes its heading.
        if self._gyro is not None and self._nav_inbox.first_ns is not None:
            line = self._gyro.add_keyframe(self.fg.graph, self.fg.current_key, frame.time.sec + frame.time.nanosec * 1e-9,
                                          self._nav_inbox.first_ns * 1e-9)
            if line is None:
                self.get_logger().warn(f"[GYRO] key={self.fg.current_key}: no gyro increment (IMU samples missing)")
            else:
                self.get_logger().info(line)

        # Update factor graph
        self.fg.update_graph(frame)

        # Loop closure: every keyframe is observed (eligibility), attempts every
        # loop.try_interval keyframes; the camera source takes the keyframe's image first.
        # Both get the altitude at the keyframe's stamp, the one its sonar features were
        # projected with (frame.altitude) — not the live altimeter value (tracks/spread.md).
        if self.camera_loop is not None:
            self.camera_loop.keyframe(self.fg.current_key - 1, frame.time.sec + frame.time.nanosec * 1e-9,
                                      frame.altitude, frame.dr_pose)
        if self.loop_closure is not None and self.loop_closure.on_keyframe(
                self.fg.current_key % self.loop_try_interval == 0, frame.altitude):
            self.fg.update_graph()
        if self.fg.heading_bias is not None and self.fg.heading_bias.state:   # off: no line
            self.get_logger().info(self.fg.heading_bias.log_line(self.fg.current_key - 1))

    def publish_all(self) -> None:
        """Publish to all ouput topics
            trajectory, contraints, point cloud and the full GTSAM instance
        """
        if not self.fg.keyframes:
            return

        self._set_output_reference()

        # Get current frame status
        if self.localization is not None:
            current_frame_status = self.localization.current_frame.status
        else:
            # mapping-only mode: use last keyframe status
            current_frame_status = self.fg.keyframes[-1].status if self.fg.keyframes else False

        if current_frame_status:
            self.publish_trajectory()
            self.publish_constraint()
            if self.get_parameter('publish_point_cloud').value:
                self.publish_point_cloud()

    def _set_output_reference(self) -> None:
        """The latest keyframe -> the reference the navigation-rate output composes on.

        Called after every processed keyframe; the reference moves only when a keyframe was
        added or an optimization moved it (core/nav_rate_output.py).
        """
        kf = self.fg.current_keyframe
        cov = 1e-4 * np.identity(6, np.float32)
        # FIXME Use cov in current_frame
        cov[np.ix_((0, 1, 5), (0, 1, 5))] = kf.transf_cov
        self.nav_output.set_reference(kf.pose, kf.dr_pose, cov.ravel().tolist())

    def publish_pose(self, stamp, pose3, covariance, twist) -> None:
        """Publish one SLAM pose on /slam/pose and /slam/odom (navigation-rate output).

        Args:
            stamp (builtin_interfaces.msg.Time): the navigation sample's stamp
            pose3 (gtsam.Pose3): the SLAM pose at it, world_ned
            covariance (list): 6x6 row-major pose covariance (`_set_output_reference`)
            twist (geometry_msgs.msg.Twist): the navigation sample's body-frame velocity
        """
        # define a pose with covariance message
        pose_msg = PoseWithCovarianceStamped()
        pose_msg.header.stamp = stamp
        # Stamp in the global frame so RViz (Fixed Frame world_ned) can render it.
        # The former {rov_id}_world_ned frame had no TF link to world_ned and no
        # consumer other than RViz, so visualization silently failed.
        pose_msg.header.frame_id = "world_ned"
        pose_msg.pose.pose = g2r(pose3)
        pose_msg.pose.covariance = covariance
        self.pose_pub.publish(pose_msg)

        # Note: TF broadcast removed (not used in SLAM calculations)
        # Simulator provides world_ned → base_link_frd directly
        # If navigation stack integration needed, re-add map → odom TF

        # Single-topic SLAM output:
        #   header.frame_id        : global frame  (world_ned)
        #   pose.pose              : position + orientation (global frame)
        #   pose.covariance        : 6x6 SLAM pose uncertainty
        #   child_frame_id         : vehicle frame ({rov_id}_base_link)
        #   twist.twist            : linear/angular velocity (vehicle frame)
        odom_msg = Odometry()
        odom_msg.header = pose_msg.header
        odom_msg.pose.pose = pose_msg.pose.pose
        odom_msg.pose.covariance = pose_msg.pose.covariance
        if self.rov_id == "":
            odom_msg.child_frame_id = "base_link"
        else:
            odom_msg.child_frame_id = self.rov_id + "_base_link"
        odom_msg.twist.twist = twist
        # Twist covariance: left as default zeros — SLAM does not estimate velocity uncertainty.
        self.odom_pub.publish(odom_msg)

    def publish_constraint(self) -> None:
        """Publish constraints between poses in the factor graph,
        either sequential or non-sequential.
        """

        # define a list of all the constraints
        links = []

        # iterate over all the keframes
        for x, kf in enumerate(self.fg.keyframes[1:], 1):

            # append each SSM factor in blue
            p1 = self.fg.keyframes[x - 1].pose3.x(), self.fg.keyframes[x - 1].pose3.y(), self.fg.keyframes[x - 1].dr_pose3.z()
            p2 = self.fg.keyframes[x].pose3.x(), self.fg.keyframes[x].pose3.y(), self.fg.keyframes[x].dr_pose3.z()
            links.append((p1, p2, "blue"))

            # loop over all loop closures in this keyframe and append them in red
            for k, _ in self.fg.keyframes[x].constraints:
                p0 = self.fg.keyframes[k].pose3.x(), self.fg.keyframes[k].pose3.y(), self.fg.keyframes[k].dr_pose3.z()
                links.append((p0, p2, "red"))

        # if nothing, do nothing
        if links:

            # conver this list to a series of multi-colored lines and publish
            link_msg = ros_constraints(links)
            link_msg.header.stamp = self.fg.current_keyframe.time
            # Global frame for RViz (see publish pose note). Previously only set
            # when rov_id != "" — left empty otherwise — so it never matched the
            # world_ned Fixed Frame.
            link_msg.header.frame_id = "world_ned"
            self.constraint_pub.publish(link_msg)

    def publish_trajectory(self) -> None:
        """Publish 3D trajectory as point cloud in [x, y, z, roll, pitch, yaw, index] format.
        """

        # get all the poses from each keyframe
        poses = np.array([g2n(kf.pose3) for kf in self.fg.keyframes])

        # convert to a ros color line
        traj_msg = ros_colorline_trajectory(poses)
        traj_msg.header.stamp = self.fg.current_keyframe.time
        # Global frame for RViz (see publish pose note).
        traj_msg.header.frame_id = "world_ned"
        self.traj_pub.publish(traj_msg)

    def publish_point_cloud(self) -> None:
        """Publish downsampled 3D point cloud with z = 0.
        The last column represents keyframe index at which the point is observed.
        """
        # 1. Collect point clouds from all keyframes
        all_points = [np.zeros((0, 2), np.float32)]

        # List of keyframe ids
        all_keys = []

        # Semantic labels, collected in lock-step with the keys (on only).
        all_labels = []

        # 2. Transform each keyframe's points to global coordinate system
        for key in range(len(self.fg.keyframes)):

            # get the registered point cloud
            transf_points = self.fg.keyframes[key].transf_points
            if transf_points is None:
                # mapping-only keyframes are appended but never registered
                # (no factor-graph update), so they carry no global-frame
                # points — publishing crashed on len(None) at the first one.
                continue

            # append
            all_points.append(transf_points)
            all_keys.append(key * np.ones((len(transf_points), 1)))
            if self.semantic_enable:
                all_labels.append(
                    aligned_labels(self.fg.keyframes[key].labels, len(transf_points))
                    .reshape(-1, 1).astype(np.float64))

        if not all_keys:
            return

        # 3. Merge point clouds
        all_points = np.concatenate(all_points)
        all_keys = np.concatenate(all_keys)

        # 4. Downsample point cloud using PCL
        if self.localization is not None:
            point_resolution = self.localization.point_resolution
        else:
            point_resolution = 0.5  # Default resolution for mapping-only mode
        if self.semantic_enable:
            # The label rides through the same descriptor channel as the
            # keyframe index. downsample() picks a medoid, not a centroid, so
            # an integer label survives as that integer (probe 2026-09-02).
            sampled_points, sampled_desc = pcl.downsample(
                all_points, np.c_[all_keys, np.concatenate(all_labels)],
                point_resolution
            )
            sampled_cloud = np.c_[
                sampled_points, np.zeros((len(sampled_points), 1)), sampled_desc]
            cloud_type = "PointCloudXYZIL"
        else:
            sampled_points, sampled_keys = pcl.downsample(
                all_points, all_keys, point_resolution
            )
            sampled_cloud = np.c_[
                sampled_points, np.zeros_like(sampled_keys), sampled_keys]
            cloud_type = "PointCloudXYZI"

        # 5. Convert to ROS message and publish
        # if there are no points return and do nothing
        if len(sampled_cloud) == 0:
            return

        # convert the point cloud to a ros message and publish
        cloud_msg = n2r(sampled_cloud, cloud_type)
        cloud_msg.header.stamp = self.fg.current_keyframe.time
        # Global frame for RViz (see publish pose note).
        cloud_msg.header.frame_id = "world_ned"
        self.cloud_pub.publish(cloud_msg)

    def add_sequential_scan_matching(self, keyframe: Keyframe) -> None:
        """Perform sequential scan matching and add to factor graph.

        Args:
            keyframe: Current keyframe to match
        """
        # Initialize SSM
        ret = self.localization.initialize_sequential_scan_matching(keyframe)

        # If initialization failed, add odometry factor only
        if not ret.status:
            # I3 — 이 경로는 ICP 에 **도달조차 못 한** odometry factor 다.
            # `ssm.enable: false` 면 매 키프레임 여기로 빠지므로, 여기서 요약을
            # 내지 않으면 I1(ssm_disabled_count)이 정확히 그 상황에서 침묵한다 —
            # 계측의 출발점이 자기가 답해야 할 질문에서만 안 보이는 셈이 된다.
            self.instr['ssm_init_failed'] += 1
            odom_model = self._odometry_noise_model(keyframe)
            self.fg.add_odometry_factor(keyframe, odom_model)
            self._add_heading_factor(keyframe, odom_model)
            self._log_instrumentation()
            return

        # Create ICP result
        ret2 = ICPResult(ret, self.localization.ssm_params.cov_samples > 0)

        # If FFT succeeded, seed ICP with the FFT transform as the initial guess.
        # ICP then refines both rotation and translation starting from that seed
        # (previously the FFT transform replaced ICP entirely and skipped the
        # SSM validation below; refining + always validating proved more robust).
        fft_seeded = False
        seed_is_dr = False
        if self.fft_enable \
                and hasattr(keyframe, 'fft_success') and keyframe.fft_success \
                and keyframe.fft_transform is not None:
            ret2.initial_transform = keyframe.fft_transform
            if ret2.initial_transforms is not None and len(ret2.initial_transforms) > 0:
                # Replace every sampled initial guess with the FFT seed
                ret2.initial_transforms = [keyframe.fft_transform for _ in ret2.initial_transforms]
            fft_seeded = True
            # I4 — `fft_is_dr_fallback` 은 여태 write-only 였다. 여기서 읽는 이 한 줄이
            # 관찰 가능성 자체를 만든다: 시드가 FFT 에서 왔는지 DR fallback 에서 왔는지
            # 구분되지 않으면 아래 태그가 거짓을 말한다(둘 다 [FFT_SEED] 로 찍혔다).
            seed_is_dr = bool(getattr(keyframe, 'fft_is_dr_fallback', False))
            if seed_is_dr:
                self.instr['seed_dr_fallback'] += 1
            else:
                self.instr['seed_fft'] += 1

        # Always compute ICP (both rotation and translation come from ICP,
        # seeded with FFT when available)
        with CodeTimer("SLAM - sequential scan matching - ICP"):
            self.instr['icp_attempted'] += 1   # I2 — 비율 보고의 분모
            if self.localization.ssm_params.initialization and self.localization.ssm_params.cov_samples > 0:
                message, odom, cov, sample_transforms = self.localization.compute_icp_with_cov(
                    ret2.source_points,
                    ret2.target_points,
                    ret2.initial_transforms[: self.localization.ssm_params.cov_samples],
                )

                if message != "success":
                    ret2.status = STATUS.NOT_CONVERGED
                    ret2.status.description = message
                else:
                    ret2.estimated_transform = odom
                    ret2.cov = cov
                    ret2.sample_transforms = sample_transforms
                    ret2.status.description = f"{len(ret2.sample_transforms)} samples"
            else:
                message, odom = self.localization.compute_icp(
                    ret2.source_points, ret2.target_points, ret2.initial_transform
                )

                if message != "success":
                    ret2.status = STATUS.NOT_CONVERGED
                    ret2.status.description = message
                else:
                    ret2.estimated_transform = odom
                    ret2.status.description = ""

        if ret2.status:
            self.instr['icp_converged'] += 1   # I2 — message == "success" 인 경우만 여기 온다
        icp_converged = bool(ret2.status)

        if ret2.status and fft_seeded:
            # I5 — 태그를 시드 출처로 분기한다. 종전에는 DR fallback 에도 [FFT_SEED]
            # 가 붙어 로그가 거짓이었다.
            desc = ret2.status.description or ""
            tag = "[DR_SEED]" if seed_is_dr else "[FFT_SEED]"
            ret2.status.description = (desc + " " + tag).strip()

        # I11 — tilt 스케일 편향의 결정 계측. ICP 가 시드 대비 병진을 얼마나
        # 늘리거나 줄였는지의 단일 스칼라다. 중앙값이 1 에서 유의하게 벗어나면
        # 점군 척도가 어긋나 있다는 뜻이다. 방향까지 예단하지 않고 값만 남긴다 —
        # 예측치는 LOC-3 교정에 따라 압축(<1)일 수도 팽창(>1)일 수도 있다.
        if ret2.status:
            init_norm = float(np.linalg.norm(ret2.initial_transform.translation()))
            est_norm = float(np.linalg.norm(ret2.estimated_transform.translation()))
            # I12 — ICP 가 시드에서 실제로 얼마나 움직였는가(m). 부정행위 감사용이다:
            # 대응 필터를 조이면 ICP 가 시드를 그대로 돌려주는 상태로 수렴할 수 있는데,
            # 시드의 대부분이 DR fallback 이라 그 상태의 궤적은 사실상 DR 궤적이다.
            # ratio 만 보면 1.0 에 가까워져 '좋아졌다'로 읽힌다.
            ret2.estimated_transform, move, rejected = self.localization.gate_icp_move(
                ret2.initial_transform, ret2.estimated_transform,
                self.localization.ssm_params.max_icp_move)
            if rejected:
                self.instr['icp_move_rejected'] += 1   # I14
                est_norm = init_norm
            if move < 0.01:
                self.instr['icp_inert'] += 1
            if init_norm > 1e-6:
                # 시드 출처는 세 가지다. `fft_seeded` 가드 없이 seed_is_dr 만 보면
                # FFT 를 아예 안 쓴 경우(`fft_localization.enable: false`, FFT 실패)
                # 까지 'fft' 로 찍혀 I5 에서 고친 것과 같은 종류의 거짓이 된다.
                if not fft_seeded:
                    seed_src = 'none'      # 순수 DR — FFT 가 시드를 주지 않았다
                elif seed_is_dr:
                    seed_src = 'dr'        # FFT 가 DR fallback 을 시드로 넘겼다
                else:
                    seed_src = 'fft'
                # I13 — 진실 대비 척도. 위의 ratio 는 ICP 를 **자기 시드와** 견주므로
                # 시드가 이미 짧으면 1.0 근처로 건강해 보인다(실제로 그랬다:
                # 중앙 0.9949 인데 종단 궤적은 GT 의 0.846). DR 포즈는 시뮬에서
                # 무노이즈 ground truth 이므로 그 상대병진이 진실 기준이다 —
                # 이 두 값이 어느 단계가 병진을 먹는지를 가른다.
                dr_t = ret.target_pose.between(ret.source_pose).translation()
                dr_norm = float(np.linalg.norm(dr_t))
                # I14 — 노름 비(seed_gt/icp_gt)는 방향을 지운다. 벡터 오차를 같이 남겨
                # ICP 가 시드보다 진실에 가까워졌는지를 스텝 단위로 판정할 수 있게 한다.
                seed_err = float(np.linalg.norm(dr_t - ret2.initial_transform.translation()))
                icp_err = float(np.linalg.norm(dr_t - ret2.estimated_transform.translation()))
                if dr_norm > 1e-6:
                    seed_gt = f"{init_norm / dr_norm:.4f}"
                    icp_gt = f"{est_norm / dr_norm:.4f}"
                else:
                    seed_gt = icp_gt = "nan"
                self.get_logger().info(
                    f"[INSTR] scale init={init_norm:.4f} est={est_norm:.4f} "
                    f"move={move:.4f} "
                    f"ratio={est_norm / init_norm:.4f} seed={seed_src} "
                    f"dr={dr_norm:.4f} seed_gt={seed_gt} icp_gt={icp_gt} "
                    f"seed_err={seed_err:.4f} icp_err={icp_err:.4f} rej={int(rejected)} "
                    f"ex={float(ret2.estimated_transform.translation()[0] - dr_t[0]):+.4f} "
                    f"ey={float(ret2.estimated_transform.translation()[1] - dr_t[1]):+.4f}"
                )

        # ICP validation — verify transform is reasonable
        if ret2.status:
            delta = ret2.initial_transform.between(ret2.estimated_transform)
            delta_translation = np.linalg.norm(delta.translation())
            delta_rotation = abs(delta.theta())
            if (
                delta_translation > self.localization.ssm_params.max_translation
                or delta_rotation > self.localization.ssm_params.max_rotation
            ):
                ret2.status = STATUS.LARGE_TRANSFORMATION
                ret2.status.description = f"trans {delta_translation:.2f} rot {delta_rotation:.2f}"

        # Check overlap
        if ret2.status:
            overlap = self.localization.get_overlap(
                ret2.source_points, ret2.target_points, ret2.estimated_transform
            )
            if overlap < self.localization.ssm_params.min_points:
                ret2.status = STATUS.NOT_ENOUGH_OVERLAP
                ret2.status.description = f"overlap {overlap}"

        # Uncertainty of the converged match (Gauss-Newton Hessian at the
        # solution, point-to-point and point-to-line). Always computed for the
        # [INSTR] kf record; the fused graph takes the point-to-line one (sonar_main: slam_icp_noise).
        hess = {'point_to_point': None, 'point_to_line': None}
        if icp_converged:
            est = ret2.estimated_transform
            args = (ret2.source_points, ret2.target_points, est.x(), est.y(), est.theta(),
                    *self.icp_outlier_params)
            hess['point_to_point'] = icp_hessian_covariance(*args)
            hess['point_to_line'] = icp_point_to_line_covariance(*args)
        odom_model = self._odometry_noise_model(keyframe)
        self._log_keyframe_record(keyframe, ret2, icp_converged, fft_seeded, seed_is_dr, hess)

        # Add to graph if successful
        if ret2.status and self.ssm_sequential == 'sonar_main':
            # The operator's sequential factor (09-11 slam.py): a match that passed the checks above
            # replaces navigation on this pair — the ICP factor alone, fixed slam_icp_noise (ret2.cov is
            # None: cov_samples is 0), and the new pose starts at the match (that factor's minimum).
            self.instr['icp_factor_added'] += 1   # I3 — factor graph 의 실제 구성비
            self.fg.add_icp_factor(
                ret2.source_key,
                ret2.target_key,
                ret2.estimated_transform,
                ret2.cov,
                insert_value=True,
            )
            ret2.inserted = True
        elif ret2.status:
            self.instr['icp_factor_added'] += 1   # I3 — factor graph 의 실제 구성비
            icp_cov = ret2.cov
            chosen = hess['point_to_line']
            if chosen is not None:
                icp_cov = self.ssm_icp_covariance_scale * chosen['cov']
            self.fg.add_icp_factor(
                ret2.source_key,
                ret2.target_key,
                ret2.estimated_transform,
                icp_cov,
                robust_c=self.ssm_icp_robust_c if self.ssm_icp_robust_c > 0.0 else None,
            )

            ret2.inserted = True
            # Navigation measured the same increment: it enters as a second
            # factor on the same pair, so the solution weighs the two by their
            # covariances instead of discarding navigation. The new pose starts
            # at the navigation prediction (keyframe.pose): ISAM2 linearizes
            # there and evaluates the ICP factor's robust kernel there. Starting
            # at the ICP result would put that factor's residual at zero, and a
            # wrong registration would keep full weight (ISAM2 relinearizes
            # only every relinearizeSkip updates).
            self.fg.add_odometry_factor(keyframe, odom_model, insert_value=True)
        else:
            # Fall back to odometry
            self.instr['odom_factor_fallback'] += 1   # I3
            self.get_logger().warn(
                f"[SSM] Localization failed ({ret2.status.description}), using odometry instead. "
                f"DR delta: tx={ret2.initial_transform.x():.2f}m, ty={ret2.initial_transform.y():.2f}m, rot={np.degrees(ret2.initial_transform.theta()):.1f}deg"
            )
            self.fg.add_odometry_factor(keyframe, odom_model)

        self._add_heading_factor(keyframe, odom_model)
        self._log_instrumentation()

    def _altitude_callback(self, msg: Range) -> None:
        """고도계 표본을 시각과 함께 쌓는다(항법 그룹). 프레임은 _altitude_at 으로 자기 stamp 의 값을 읽는다.

        유효하지 않은 값(무한 · 0 이하)은 버린다 — 그 사이 프레임은 앞의 유효 표본을 쓴다(전과 같음).
        시각이 앞 메시지보다 늦지 않은 메시지(중복 · 늦게 온 것)도 버린다. 시간이 거꾸로 뛰면(같은 bag 을
        다시 틂, 시뮬레이터 재시작 — StreamClock 이 가린다. 빈틈 없는 스트림에서는 PoseBuffer 와 같은 규칙이고,
        빈틈 뒤에는 둘의 기록 길이 정의가 달라 갈릴 수 있다) 쌓은 표본을
        비우고 새 시각부터 다시 쌓는다: 비우지 않으면 앞 판의 고도가 새 판 프레임에 들어간다(rev-spread
        탐침 2 의 5: 546/546). 항법 기록과 같은 30 s 만 둔다. 무효 메시지도 「이 stamp 까지는 더 올
        표본이 없다」 는 소식이라, 값은 버려도 본 stamp 는 갱신한다 — 프레임의 고도가 정해졌는지
        (_altitude_settled)를 그것으로 판단한다.
        ponytail: stamp 0 만 보내는 고도계(시각을 안 찍는 드라이버)는 첫 메시지 값에 고정된다 — 뒤
        메시지는 모두 「늦은 것」 으로 버려진다. StreamClock 이 경고를 한 번 남긴다. 올릴 길: 받은
        시각으로 찍는 중계 노드, 또는 드라이버 고침(운영자 판단).
        """
        stamp_ns = _stamp_to_ns(msg.header.stamp)
        with self._altitude_lock:
            kind = self._altitude_clock.advance(stamp_ns)
            h = self._altitude_history
            if kind == 'back':
                h.clear()
            if kind != 'late' and np.isfinite(msg.range) and msg.range > 0.0:
                h.append((stamp_ns, float(msg.range)))
                while h[0][0] < stamp_ns - self.nav_pairer.horizon_ns:
                    h.popleft()
        self._input_gc.trigger()                 # frames waiting for it are released (_input_arrived)

    def _altitude_at(self, stamp_ns: int):
        """The newest altimeter value stamped at or before `stamp_ns`, None when there is none."""
        with self._altitude_lock:
            for t, value in reversed(self._altitude_history):
                if t <= stamp_ns:
                    return value
        return None

    def _navigation_increment_cov(self, keyframe: Keyframe):
        """Covariance (x, y, theta) of the navigation increment previous keyframe -> `keyframe`,
        or None for an empty interval. Used by the graph's navigation
        factor and by the FFT gate, so both see the same uncertainty.

        ssm.sequential 'sonar_main': the fixed per-pair model diag(slam_odom_noise^2) — the
        navigation factor the operator's sequential matching (09-11 slam.py) put in when ICP failed.
        'fused': the navigation's reported covariance, else the q random walk over the interval."""
        if not self.fg.keyframes:
            return None
        if self.ssm_sequential == 'sonar_main':
            return np.diag(np.square(np.asarray(self.odom_sigmas, dtype=float)))
        dt = (_stamp_to_ns(keyframe.time) - _stamp_to_ns(self.fg.current_keyframe.time)) * 1e-9
        if dt <= 0.0:
            return None
        cov = random_walk_covariance(self.odom_noise_density, dt)
        # A navigation that reports its covariance gives the increment's position covariance
        # directly: P(t_j) - P(t_i) in the previous keyframe's frame. It grows over a DVL
        # dropout, so the graph stops trusting the held velocity there; q is the model for a
        # navigation that reports none.
        reported = increment_position_covariance(
            self.fg.current_keyframe.dr_cov, keyframe.dr_cov, self.fg.current_keyframe.dr_pose.theta())
        if reported is not None:
            cov[:2, :2] = reported
        return cov

    def _odometry_noise_model(self, keyframe: Keyframe):
        """Noise model of the navigation increment previous keyframe -> `keyframe`.

        Returns:
            None for an empty interval (the slam_odom_noise model is used),
            otherwise a Gaussian with _navigation_increment_cov (sonar_main: slam_odom_noise;
            fused: the random-walk covariance over the keyframe interval, core/scan_match_covariance.py),
            position only when the absolute-heading factor is on.
        """
        cov = self._navigation_increment_cov(keyframe)
        if cov is None:
            return None
        import gtsam
        if self.odom_heading_sigma > 0.0:
            # The heading of an absolute-heading navigation (AHRS, INS) enters once per
            # keyframe as a unary factor (_add_heading_factor); the increment's heading is
            # the difference of two of those and would count the same measurement twice.
            return gtsam.noiseModel.Diagonal.Precisions(position_only_precisions(cov))
        return gtsam.noiseModel.Gaussian.Covariance(cov)

    def _add_heading_factor(self, keyframe: Keyframe, odom_model=None) -> None:
        """Unary factor at the navigation's absolute heading, when odom_heading_sigma > 0.

        ``odom_model``: the increment factor's noise model just added (None = the fixed slam_odom_noise
        model) — the heading-bias state reads its position covariance (core/heading_bias.py, Sigma_odo).

        An AHRS or INS reports heading against a fixed reference with a bounded, white
        error, unlike the integrated position: the heading difference of two keyframes has
        a constant variance 2 sigma^2, not one growing with the interval. Modelling it as a
        random-walk increment lets scan-match errors accumulate into the heading where the
        sensor does not drift; one unary factor per keyframe keeps the estimate's heading
        error as bounded as the sensor's.
        """
        if self.odom_heading_sigma > 0.0:
            self.fg.add_heading_factor(keyframe, self.odom_heading_sigma, odom_model)

    def _log_keyframe_record(self, keyframe: Keyframe, ret2: ICPResult, icp_converged: bool,
                             fft_seeded: bool, seed_is_dr: bool, hess) -> None:
        """`[INSTR] kf` — one line per sequential scan match, for offline analysis.

        Carries what an offline re-solve of the graph needs: both keyframe
        stamps (ns, sonar header), the navigation increment, the ICP result and
        its seed (x m, y m, theta rad, target <- source), whether the match was
        accepted, and both Hessian covariances (xx, xy, xt, yy, yt, tt): ``h`` =
        point-to-point, ``l`` = point-to-line, with pair count and residual std.
        Log only.
        """
        tgt = self.fg.keyframes[ret2.target_key]
        nav = tgt.dr_pose.between(keyframe.dr_pose)
        icp = ret2.estimated_transform if icp_converged else None
        seed_src = 'none' if not fft_seeded else ('dr' if seed_is_dr else 'fft')

        def p2(p):
            return 'nan,nan,nan' if p is None else f"{p.x():.5f},{p.y():.5f},{p.theta():.6f}"

        def cov_fields(tag, h):
            if h is None:
                return f"{tag}cov={','.join(['nan'] * 6)} {tag}n=0 {tag}sig=nan"
            c = h['cov']
            vals = ','.join(f"{v:.4e}" for v in (c[0, 0], c[0, 1], c[0, 2], c[1, 1], c[1, 2], c[2, 2]))
            return f"{tag}cov={vals} {tag}n={h['n']} {tag}sig={h['sigma']:.4f}"

        self.get_logger().info(
            f"[INSTR] kf src={ret2.source_key} tgt={ret2.target_key} "
            f"t_src={_stamp_to_ns(keyframe.time)} t_tgt={_stamp_to_ns(tgt.time)} "
            f"nav={p2(nav)} icp={p2(icp)} seed={p2(ret2.initial_transform)} seed_src={seed_src} "
            f"accepted={int(bool(ret2.status))} status={ret2.status.name} "
            f"{cov_fields('h', hess['point_to_point'])} {cov_fields('l', hess['point_to_line'])}")

    def _log_instrumentation(self) -> None:
        """계측 카운터 한 줄 요약 (I1~I7).

        키프레임마다 나가므로 `grep '\\[INSTR\\] counters'` 로 시계열을 그대로 뽑을
        수 있다. `ssm_disabled` 는 `Localization` 이 세므로 여기서 읽어 온다 — 이
        값이 키프레임 총수와 같으면 "icp 0%" 의 원인이 알고리즘이 아니라
        `ssm.enable: false` 라는 **설정**임이 확정된다(I1).
        """
        i = self.instr
        attempted = i['icp_attempted']
        rate = (i['icp_converged'] / attempted) if attempted else float('nan')
        self.get_logger().info(
            f"[INSTR] counters ssm_disabled={getattr(self.localization, 'ssm_disabled_count', -1)} "
            f"icp_attempted={attempted} icp_converged={i['icp_converged']} "
            f"icp_rate={rate:.3f} "
            f"factor_icp={i['icp_factor_added']} factor_odom={i['odom_factor_fallback']} "
            f"ssm_init_failed={i['ssm_init_failed']} "
            f"seed_fft={i['seed_fft']} seed_dr={i['seed_dr_fallback']} "
            f"reject_pos={i['reject_pos']} reject_rot={i['reject_rot']} "
            f"warp={i['warp_rescued']}/{i['warp_attempted']} "
            f"pcm_accepted={getattr(self.fg, 'pcm_inserted_count', -1)} "
            f"feat_mean={(i['feat_points_sum'] / i['feat_frames']) if i['feat_frames'] else float('nan'):.1f} "
            f"feat_frames={i['feat_frames']} "
            f"proj={getattr(self.feature_extractor, 'projection', '?')} "
            f"alt={self.keyframe_altitude if self.keyframe_altitude is not None else float('nan'):.2f} "
            f"proj_drop={getattr(self.feature_extractor, 'proj_dropped', -1)} "
            f"alt_missing={getattr(self.feature_extractor, 'proj_alt_missing', -1)} "
            f"icp_inert={i['icp_inert']} icp_move_rej={i['icp_move_rejected']}"
        )
        if isinstance(self.keyframe_source, ExternalStamps):     # own rule: no line, as before
            self.get_logger().info(
                "[INSTR] keyframe_source " + " ".join(f"{k}={v}" for k, v in self.keyframe_source.stats.items()))
        if self.loop_closure is not None:
            self.get_logger().info(
                "[INSTR] loop " + " ".join(f"{k}={v}" for k, v in self.loop_closure.counters.items())
                + "".join(f" cam_input_{k}={v}" for k, v in (self.camera_loop.count if self.camera_loop else {}).items()))
        if self.semantic_enable:
            # A separate line: the counters line above is the A/B baseline's
            # format and must not move when semantic labelling is switched on.
            si = self.semantic_instr
            self.get_logger().info(
                "[INSTR] semantic " + " ".join(f"{k}={v}" for k, v in si.items())
                + f" pending={len(self.pending_semantic)}"
            )

    def destroy_node(self):
        """Cleanup when node is destroyed."""
        super().destroy_node()


def main(args=None, *, node_type=SLAMNode):
    """Main function for SLAM node"""
    rclpy.init(args=args)

    node = node_type()
    # One thread per callback group: the node's default group (sonar, pairing, keyframe
    # choice), the navigation group (navigation-rate output, altimeter), which keeps publishing
    # while a keyframe is processed, the keyframe group (processing), which never holds up the
    # choice of the next keyframes (_init_subscribers_and_publishers, tracks/spread.md), and the
    # camera loop source's images when it is on (core/camera_loop_input.py), which keep coming in
    # while a keyframe is chosen or processed.
    executor = MultiThreadedExecutor(num_threads=3 if node.camera_loop is None else 4)
    executor.add_node(node)

    try:
        executor.spin()
    except rclpy.executors.ExternalShutdownException:
        if rclpy.ok():
            raise
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()          # waits for callbacks still running (a keyframe; queued ones are dropped)
        if getattr(node, 'depth_map', None) is not None:
            node.depth_map.close()   # before anything reads the final map: the worker ends on the pair it is on
        node.destroy_node()
        rclpy.try_shutdown()

    return 0


if __name__ == "__main__":
    main()
