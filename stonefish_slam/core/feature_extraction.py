#!/usr/bin/env python3
import numpy as np
import cv2
import cv_bridge
import time

from stonefish_slam.core.cfar import CFAR


class FeatureExtraction:
    '''Feature extraction module using CFAR for sonar images.

    Designed as a composable module (not a Node).
    Instantiated by a parent node (e.g., SLAM node).
    '''

    def __init__(self, parent_node):
        """Initialize feature extraction module.

        Args:
            parent_node: Parent ROS2 node that provides logging and parameter access
        """
        self.node = parent_node
        self.node.get_logger().info("Feature extraction module initializing...")

        # Default parameters for CFAR
        self.Ntc = 20
        self.Ngc = 10
        self.Pfa = 1e-2
        self.rank = None
        self.alg = "SOCA"
        self.detector = None
        self.threshold = 0

        # Default parameters for point cloud
        self.resolution = 0.5
        self.outlier_filter_radius = 1.0
        self.outlier_filter_min_points = 5
        self.skip = 5

        # Stonefish FLS sonar parameters (loaded from YAML)
        self.horizontal_fov = None
        self.vertical_fov = None
        self.num_beams = None  # number of beams (columns)
        self.num_bins = None  # number of range bins (rows)
        self.range_min = None
        self.range_max = None
        self.sonar_tilt_deg = None
        self.sonar_tilt_rad = None

        # Frame counter for skip
        self.frame_count = 0

        # CV bridge
        self.BridgeInstance = cv_bridge.CvBridge()

        # Initialize parameters
        self.init_params()

    def configure(self):
        '''Calls the CFAR class constructor for the featureExtraction class
        '''
        self.detector = CFAR(self.Ntc, self.Ngc, self.Pfa, self.rank)

    def init_params(self):
        """Initialize parameters from parent node (parameters must be already declared by parent)"""

        # Get parameters (parent node MUST have declared these already)
        self.vehicle_name = self.node.get_parameter('vehicle_name').get_parameter_value().string_value

        # CFAR parameters
        self.Ntc = self.node.get_parameter('CFAR.Ntc').get_parameter_value().integer_value
        self.Ngc = self.node.get_parameter('CFAR.Ngc').get_parameter_value().integer_value
        self.Pfa = self.node.get_parameter('CFAR.Pfa').get_parameter_value().double_value
        self.rank = self.node.get_parameter('CFAR.rank').get_parameter_value().integer_value
        self.alg = self.node.get_parameter('CFAR.alg').get_parameter_value().string_value

        # Filter parameters
        self.threshold = self.node.get_parameter('filter.threshold').get_parameter_value().integer_value
        self.resolution = self.node.get_parameter('filter.resolution').get_parameter_value().double_value
        self.outlier_filter_radius = self.node.get_parameter('filter.radius').get_parameter_value().double_value
        self.outlier_filter_min_points = self.node.get_parameter('filter.min_points').get_parameter_value().integer_value
        self.skip = self.node.get_parameter('filter.skip').get_parameter_value().integer_value

        # Visualization parameters
        self.coordinates = self.node.get_parameter('visualization.coordinates').get_parameter_value().string_value
        self.radius = self.node.get_parameter('visualization.radius').get_parameter_value().double_value
        self.color = self.node.get_parameter('visualization.color').get_parameter_value().string_value

        # Sonar parameters (Stonefish FLS)
        self.horizontal_fov = self.node.get_parameter('sonar.horizontal_fov').get_parameter_value().double_value
        self.vertical_fov = self.node.get_parameter('sonar.vertical_fov').get_parameter_value().double_value
        self.num_beams = self.node.get_parameter('sonar.num_beams').get_parameter_value().integer_value
        self.num_bins = self.node.get_parameter('sonar.num_bins').get_parameter_value().integer_value
        self.range_min = self.node.get_parameter('sonar.range_min').get_parameter_value().double_value
        self.range_max = self.node.get_parameter('sonar.range_max').get_parameter_value().double_value
        self.sonar_tilt_deg = self.node.get_parameter('sonar.sonar_tilt_deg').get_parameter_value().double_value
        self.sonar_tilt_rad = np.radians(self.sonar_tilt_deg)

        # 경사거리 → 수평거리 투영 (sonar.projection). 아래 _project_range 참고.
        self.projection = (
            self.node.get_parameter('sonar.projection').get_parameter_value().string_value or 'legacy')
        cos_tilt = float(np.cos(self.sonar_tilt_rad))
        self._inv_cos_tilt = 1.0 / cos_tilt if cos_tilt > 1e-6 else 1.0
        self.proj_dropped = 0       # r <= h 라 수평 성분이 없어 버린 점
        self.proj_alt_missing = 0   # altitude 모드인데 고도계 값이 아직 없던 프레임

        self.node.get_logger().info(f'FLS Parameters: {self.num_bins}x{self.num_beams}, FOV={self.horizontal_fov}°, Range={self.range_min}-{self.range_max}m, Tilt={self.sonar_tilt_deg}°')

        # Configure CFAR
        self.configure()

        self.node.get_logger().info("Feature extraction module initialized")

    def extract_features(self, sonar_msg):
        '''Extract features from sonar image using CFAR.

        Args:
            sonar_msg: Image message in polar coordinates (range × bearing)

        Returns:
            numpy array: Nx2 array of [x, y] points in cartesian coordinates (meters)
                         Returns empty array (0, 2) if no features detected
        '''
        points, _peak_locs = self.extract_features_with_pixels(sonar_msg)
        return points

    def extract_features_with_pixels(self, sonar_msg):
        '''Same as `extract_features`, but also returns the source pixels.

        The pixel each point came from is what a detection bounding box is drawn
        in, so a consumer that wants to label points by detection needs it. The
        two arrays are index-aligned: `points[i]` is the cartesian position of
        the pixel `peak_locs[i]`.

        Args:
            sonar_msg: Image message in polar coordinates (range × bearing)

        Returns:
            tuple: `(points, peak_locs)` — points is the Nx2 float array
            `extract_features` returns; peak_locs is the Nx2 int array of
            `[row, col]` (`np.argwhere` order). Both are empty on a skipped or
            featureless frame.
        '''
        empty = (np.zeros((0, 2), dtype=np.float32), np.zeros((0, 2), dtype=np.int64))

        # Skip frames
        self.frame_count += 1
        if self.frame_count % self.skip != 0:
            return empty

        # Decode the image (supports both Image and CompressedImage; sensor_msgs
        # is imported lazily to keep this module path-loadable without ROS)
        from sensor_msgs.msg import CompressedImage as _CompressedImage
        if isinstance(sonar_msg, _CompressedImage):
            polar_img = self.BridgeInstance.compressed_imgmsg_to_cv2(sonar_msg, desired_encoding="passthrough")
        else:
            polar_img = self.BridgeInstance.imgmsg_to_cv2(sonar_msg, desired_encoding="passthrough")

        # Ensure grayscale
        if len(polar_img.shape) == 3:
            polar_img = cv2.cvtColor(polar_img, cv2.COLOR_BGR2GRAY)

        # Effective range (sonar.effective_range_max): when the SLAM node shrank
        # num_bins it keeps the row count on itself; drop the far rows so the image
        # matches. Read off the node like altitude_m, so the standalone node is
        # unaffected; imported here so this module stays path-loadable in tests.
        crop_bins = getattr(self.node, 'sonar_crop_num_bins', None)
        if crop_bins is not None:
            from stonefish_slam.utils.sonar import crop_far_rows
            polar_img = crop_far_rows(polar_img, crop_bins)

        # Detect targets using CFAR (in polar coordinates)
        start_time = time.time()
        peaks_cfar = self.detector.detect(polar_img, self.alg)

        # Apply threshold for feature extraction (point cloud)
        peaks = peaks_cfar.copy()
        if self.threshold > 0:
            peaks &= polar_img > self.threshold

        end_time = time.time()
        self.node.get_logger().debug(f"CFAR elapsed time: {end_time - start_time:.4f}s")

        # Extract peak locations in polar image (row, col)
        peak_locs = np.argwhere(peaks)  # Returns [[row, col], ...]

        if len(peak_locs) == 0:
            self.node.get_logger().debug("No features detected")
            return empty

        # Convert polar coordinates to cartesian, all peaks at once
        # (vectorised in 김민종's colcon_ws2, 08-26~27 work, received 2026-12-07).
        # peak_locs: [[row, col], ...] where row=range_bin, col=beam
        # FLS coordinate system (following ROS REP-103):
        #   X: forward (range direction)
        #   Y: lateral (left-right direction)
        #   bearing: angle from X-axis, negative=left, positive=right
        rows = peak_locs[:, 0].astype(np.float64)
        cols = peak_locs[:, 1].astype(np.float64)

        # Row to range (meters)
        # STONEFISH: row=0 → FAR (range_max), row=num_bins-1 → NEAR (range_min)
        range_m = self.range_max - (rows / (self.num_bins - 1)) * (self.range_max - self.range_min)

        # Col to bearing angle (radians)
        # col=0 → -FOV/2 (left edge), col=num_beams-1 → +FOV/2 (right edge)
        bearing_rad = np.radians(-self.horizontal_fov / 2.0 +
                                 (cols / (self.num_beams - 1)) * self.horizontal_fov)

        # Polar to Cartesian conversion
        # Based on: bearing = arctan2(y, x) where x=forward, y=lateral
        # Therefore: x = r*cos(bearing), y = r*sin(bearing)
        # 경사거리를 수평거리로 투영한 뒤에 극→직교 변환한다. Bruce SLAM 은
        # 소나가 수평 장착이라 이 단계가 없었다(φ=0 가정) — 하향 틸트로 바닥을
        # 보면 그 가정이 깨지고 ICP 병진이 체계적으로 축소된다.
        # Dropped points (r <= h) leave `points`; `peak_locs` keeps every peak, as before.
        proj_m, keep = self._project_ranges(range_m)
        azimuth_rad = self._beam_azimuths(bearing_rad[keep], proj_m)
        points = np.stack([proj_m * np.cos(azimuth_rad),    # forward component
                           proj_m * np.sin(azimuth_rad)],   # lateral component
                          axis=1)

        self.node.get_logger().debug(f"Extracted {len(points)} feature points")

        return points, peak_locs

    def _beam_azimuth(self, bearing_rad, proj_m):
        '''Scalar `_beam_azimuths` — one beam. Returns 수평면 방위(rad).'''
        return float(self._beam_azimuths(np.array([bearing_rad], dtype=np.float64),
                                         np.array([proj_m], dtype=np.float64))[0])

    def _project_range(self, range_m):
        '''Scalar `_project_ranges` — 투영된 거리(m), 수평 성분이 없는 점(r <= h)이면 None.'''
        proj_m, keep = self._project_ranges(np.array([range_m], dtype=np.float64))
        return float(proj_m[0]) if keep[0] else None

    def _beam_azimuths(self, bearing_rad, proj_m):
        '''빔 방위 beta 를 수평면 방위 phi 로 되돌린다 (점 배열 단위).

        빔은 소나 자신의 기울어진 프레임에서 정의된다. 하향 틸트 tau 에서 바닥의
        점 (X, Y, h) 은 센서 프레임에서 X_s = X*cos(tau) + h*sin(tau) 이므로
        beta = atan2(Y, X_s) 이지 atan2(Y, X) 가 아니다. beta 를 그대로 수평 방위로
        쓰면 방위가 거리 의존적으로 어긋나 ICP 병진이 체계적으로 축소된다.

        X = rho*cos(phi), Y = rho*sin(phi) 를 넣고 정리하면

            sin(phi) - tan(beta)*cos(tau)*cos(phi) = tan(beta)*h*sin(tau)/rho

        이고, a*sin(phi) + b*cos(phi) = c 를 모으면 phi = asin(c/hypot(1,b)) + atan(b).
        고도를 모르거나 altitude 투영이 아니면 rho 가 참 수평거리가 아니므로 보정하지
        않고 beta 를 그대로 돌려준다. rho <= 0 인 점도 그대로다.

        Args:
            bearing_rad (np.ndarray): (N,) 빔 방위(rad).
            proj_m (np.ndarray): (N,) `_project_ranges` 가 낸 수평거리(m).

        Returns:
            np.ndarray: (N,) 수평면 방위(rad).
        '''
        if self.projection != 'altitude':
            return bearing_rad
        h = getattr(self.node, 'altitude_m', None)
        if not h or h <= 0.0:
            return bearing_rad
        t = np.tan(bearing_rad)
        b = t * np.cos(self.sonar_tilt_rad)
        with np.errstate(divide='ignore', invalid='ignore'):
            c = t * float(h) * np.sin(self.sonar_tilt_rad) / proj_m
            phi = np.arcsin(np.clip(c / np.hypot(1.0, b), -1.0, 1.0)) + np.arctan(b)
        return np.where(proj_m > 0.0, phi, bearing_rad)

    def _project_ranges(self, range_m):
        '''경사거리 r 을 수평 평면 좌표로 투영한다 (점 배열 단위).

        바닥의 한 점은 고도 h·수평거리 rho 에 대해 r = sqrt(rho^2 + h^2) 로 재진다.
        따라서 전진 d 에 대한 r 의 변화는 d·cos(theta) 로 d 보다 작고, r 을 그대로
        쓰면 ICP 가 병진을 그만큼 적게 본다. theta 는 고도각이며 틸트 tau 근처다.

        - ``legacy``       : r 그대로. Bruce SLAM 원본(수평 장착 가정).
        - ``inv_cos_tilt`` : r / cos(tau). dC/drho = cos(theta)/cos(tau) 로 상수 근사.
        - ``altitude``     : sqrt(r^2 - h^2). 평평한 바닥 가정에서 정확하다. 고도계 값이
          아직 없으면 r / cos(tau) 로 물러나고 점마다 `proj_alt_missing` 을 센다.

        Args:
            range_m (np.ndarray): (N,) 경사거리(m).

        Returns:
            tuple: ``(proj_m, keep)`` — keep 은 (N,) bool, proj_m 은 남은 점들의
            수평거리(m). 수평 성분이 없는 점(r <= h)은 버리고 `proj_dropped` 를 센다.
        '''
        range_m = np.asarray(range_m, dtype=np.float64)
        keep = np.ones(range_m.shape, dtype=bool)
        if self.projection == 'altitude':
            h = getattr(self.node, 'altitude_m', None)
            if h is None or h <= 0.0:
                self.proj_alt_missing += int(range_m.size)
                return range_m * self._inv_cos_tilt, keep
            keep = range_m > h
            self.proj_dropped += int(range_m.size - np.count_nonzero(keep))
            kept = range_m[keep]
            return np.sqrt(kept * kept - h * h), keep
        if self.projection == 'inv_cos_tilt':
            return range_m * self._inv_cos_tilt, keep
        return range_m, keep
