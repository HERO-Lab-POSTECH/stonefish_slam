# python imports
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
import gtsam
import numpy as np
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped

# ros2-python imports
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import PointCloud2, Imu, FluidPressure
from stonefish_msgs.msg import DVL
import geometry_msgs.msg

# stonefish_slam imports
from stonefish_slam.core.depth import P_ATM_PA, dvl_body_rotation, pressure_to_depth
from stonefish_slam.core.lignav import SonarNavPairer
from stonefish_slam.core.nav_covariance import DeadReckoningCovariance, step_displacement, velocity_cov_body
from stonefish_slam.utils.conversions import g2n, g2r, n2g, r2g
from stonefish_slam.utils.topics import publisher_counts
from stonefish_slam.utils.visualization import ros_colorline_trajectory


# IMU history kept for the attitude interpolation (s): PoseBuffer's default.
IMU_BUFFER_S = 30.0


def _stamp_ns(stamp) -> int:
    """builtin_interfaces/Time -> integer ns."""
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


class DeadReckoningNode(Node):
    '''A class to support dead reckoning using DVL and IMU readings
    '''
    def __init__(self):
        super().__init__('dead_reckoning_node')
        self.get_logger().info("Dead reckoning node initializing...")

        self.pose = None  # vehicle pose
        self.prev_time = None  # previous reading time
        self.prev_vel = None  # previous reading velocity
        self.keyframes = []  # keyframe list

        # Force yaw at origin to be aligned with x axis
        self.imu_yaw0 = None
        self.imu_pose = [0, 0, 0, 0, 0, 0]  # x,y,z,roll,pitch,yaw
        self.imu_rot = None
        self.dvl_max_velocity = 0.3

        # Create a new key pose when
        # - |ti - tj| > min_duration and
        # - |xi - xj| > max_translation or
        # - |ri - rj| > max_rotation
        self.keyframe_duration = None
        self.keyframe_translation = None
        self.keyframe_rotation = None
        self.dvl_error_timer = 0.0

        # Latest pressure message
        self.latest_pressure_msg = None

        # Initialize node
        self.init_node_params()


    def init_node_params(self):
        """Initialize ROS2 parameters and create publishers/subscribers"""

        # Declare parameters with default values
        self.declare_parameter('vehicle_name', 'bluerov2')
        self.declare_parameter('imu_pose', [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('dvl_max_velocity', 0.3)
        self.declare_parameter('keyframe_duration', 1.0)
        self.declare_parameter('keyframe_translation', 1.0)
        self.declare_parameter('keyframe_rotation', 0.1)
        # Ground-truth Odometry topic for the periodic error log. '' (default) = no
        # ground-truth subscription at all: this node is the SLAM input on the
        # default simulator launch, and tank / sea runs have no ground truth.
        # Evaluation reads ground truth from the recorded bag instead.
        self.declare_parameter('gt_compare_topic', '')
        # DVL mounting: rotation base_link <- DVL sensor frame as [roll, pitch, yaw] (rad),
        # composed Rz(yaw) Ry(pitch) Rx(roll) like the simulator's <origin rpy>. The DVL
        # reports velocity in its own frame; the dead-reckoning step needs it in the body
        # frame. config/dead_reckoning.yaml carries the simulator's mounting (bluerov2.scn)
        # and a test holds the two together; a real vehicle sets its own.
        self.declare_parameter('dvl_mount_rpy', [0.0, 0.0, 0.0])
        # What the pressure sensor reads at the surface (sensor datasheet / simulator model):
        # 'absolute' = the atmosphere (the FluidPressure message definition), 'gauge' = 0.
        self.declare_parameter('pressure_reference', 'absolute')
        # Horizontal position covariance, propagated per step (core/nav_covariance.py) and
        # published in pose.covariance (x, y block; yaw = imu_heading_sigma^2; the other entries
        # are not estimated and stay 0). The SLAM fusion path takes the keyframe increment's
        # covariance from it, so a DVL dropout (held velocity) shows up as growing uncertainty.
        #   dvl_velocity_spec [scale, offset m/s]: sigma = scale |v| + offset per axis, used only
        #       when the DVL message carries no covariance (all zeros = unknown, msg convention)
        #   dvl_hold_acceleration_density (m^2/s^3): random walk of the true velocity away from
        #       the held one while the DVL is invalid
        #   imu_heading_sigma (rad): white error of the absolute heading
        self.declare_parameter('dvl_velocity_spec', [0.0, 0.0])
        self.declare_parameter('dvl_hold_acceleration_density', 0.0)
        self.declare_parameter('imu_heading_sigma', 0.0)

        # Get parameters
        self.vehicle_name = self.get_parameter('vehicle_name').get_parameter_value().string_value
        imu_pose_list = self.get_parameter('imu_pose').get_parameter_value().double_array_value
        self.imu_pose = n2g(imu_pose_list, "Pose3")
        self.imu_rot = self.imu_pose.rotation()
        self.dvl_max_velocity = self.get_parameter('dvl_max_velocity').get_parameter_value().double_value
        self.keyframe_duration = self.get_parameter('keyframe_duration').get_parameter_value().double_value
        self.keyframe_translation = self.get_parameter('keyframe_translation').get_parameter_value().double_value
        self.keyframe_rotation = self.get_parameter('keyframe_rotation').get_parameter_value().double_value
        mount = list(self.get_parameter('dvl_mount_rpy').get_parameter_value().double_array_value)
        if len(mount) != 3:
            raise ValueError(f"dvl_mount_rpy needs [roll, pitch, yaw], got {mount}")
        self.dvl_rot = dvl_body_rotation(*mount)
        reference = self.get_parameter('pressure_reference').get_parameter_value().string_value
        if reference not in ('absolute', 'gauge'):
            raise ValueError(f"pressure_reference={reference!r}: expected absolute | gauge")
        self.pressure_reference_pa = P_ATM_PA if reference == 'absolute' else 0.0
        spec = list(self.get_parameter('dvl_velocity_spec').get_parameter_value().double_array_value)
        if len(spec) != 2 or min(spec) < 0.0:
            raise ValueError(f"dvl_velocity_spec needs [scale >= 0, offset >= 0], got {spec}")
        self.dvl_velocity_spec = spec
        self.nav_cov = DeadReckoningCovariance(
            self.get_parameter('dvl_hold_acceleration_density').get_parameter_value().double_value,
            self.get_parameter('imu_heading_sigma').get_parameter_value().double_value)
        self.dvl_velocity_cov = None   # body x, y covariance of the DVL sample in use

        # QoS profile
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # Build topic names with vehicle_name
        dvl_topic = f'/{self.vehicle_name}/dvl'
        imu_topic = f'/{self.vehicle_name}/imu'
        pressure_topic = f'/{self.vehicle_name}/pressure'
        odometry_gt_topic = self.get_parameter('gt_compare_topic').get_parameter_value().string_value

        self.get_logger().info(f'Subscribing to topics for vehicle: {self.vehicle_name}')
        self.get_logger().info(f'  DVL: {dvl_topic}')
        self.get_logger().info(f'  IMU: {imu_topic}')
        self.get_logger().info(f'  Pressure: {pressure_topic}')
        self.get_logger().info(f'  Ground-truth error log: {odometry_gt_topic or "off"}')

        # IMU attitude at the DVL stamp. IMU samples go into the pairer SLAM uses for sonar +
        # odometry (core/lignav.py SonarNavPairer: rotation slerp between the two samples around a
        # stamp); each DVL sample waits there until the IMU reaches its stamp and gets the attitude
        # interpolated at it. The ApproximateTimeSynchronizer this replaces (slop 0.1 s) paired a DVL
        # sample with an IMU sample up to 0.1 s away, and the dead-reckoning heading lagged in turns:
        # heading error against yaw rate fits a 36-50 ms delay on the three 2026-12-08 eval
        # recordings (correlation -0.76 to -0.92).
        #   - a DVL sample older than the oldest buffered IMU sample is dropped (stats dropped_old);
        #     one newer than the newest waits until newer DVL stamps span the IMU history
        #     (IMU_BUFFER_S; stats dropped_overflow) — a stamp rule, not a count (tracks/spread.md)
        #   - an IMU gap never drops a DVL sample (max_gap_s = the buffer, which no bracket can
        #     exceed): dropping it would hand its interval to the next step, which rotates all of it
        #     with one attitude; slerp across the gap is the better of the two
        # DVL and IMU keep every message (KEEP_ALL) and are delivered reliably (RELIABLE): the messages
        # are small and the pairer keeps only its window, so a burst must not throw away samples, and a
        # sample lost in transport changes the dead reckoning — and with it SLAM's navigation input
        # and keyframes — from run to run (tracks/spread.md: same-run DR mean 0.262 m at load 4, 0.249
        # with one CPU on the same bag). The simulator and the evaluation bags offer RELIABLE on both
        # topics; a BEST_EFFORT source does not connect (ROS 2 warns of incompatible QoS).
        self.imu_pairer = SonarNavPairer(self._dvl_with_attitude, max_gap_s=IMU_BUFFER_S,
                                         buffer_s=IMU_BUFFER_S)
        inputs_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_ALL)
        self.dvl_sub = self.create_subscription(DVL, dvl_topic, self.dvl_callback, inputs_qos)
        self.imu_sub = self.create_subscription(Imu, imu_topic, self.imu_callback, inputs_qos)

        # Pressure subscriber (simple subscription for caching)
        self.pressure_sub = self.create_subscription(
            FluidPressure,
            pressure_topic,
            self.pressure_callback,
            qos
        )

        # Publishers and connectable publishers per input, logged once at the first DVL step
        # (`[INSTR] inputs`, utils/topics.py; the bag players start after the node).
        self._input_topics = [('imu', imu_topic, inputs_qos), ('dvl', dvl_topic, inputs_qos),
                              ('pressure', pressure_topic, qos)]

        # Ground truth odometry subscriber for comparison — opt-in, log only
        self.latest_odometry_gt = None
        self.odometry_gt_sub = None
        if odometry_gt_topic:
            self.odometry_gt_sub = self.create_subscription(
                Odometry,
                odometry_gt_topic,
                self.odometry_gt_callback,
                qos
            )

        # Publishers - simplified topic names
        self.traj_pub = self.create_publisher(
            PointCloud2, '/dead_reck/key_traj', 10)

        self.odom_pub = self.create_publisher(
            Odometry, '/dead_reck/odom', 10)

        self.path_pub = self.create_publisher(
            Path, '/dead_reck/path', 10)

        self.path_msg = Path()
        self.path_msg.header.frame_id = "odom"

        # TF broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)

        self.get_logger().info("Dead reckoning node initialized")

    def pressure_callback(self, msg):
        """Cache the latest pressure message"""
        self.latest_pressure_msg = msg

    def odometry_gt_callback(self, msg):
        """Cache the latest ground truth odometry message"""
        self.latest_odometry_gt = msg

    def imu_callback(self, imu_msg: Imu) -> None:
        """IMU sample (attitude, world <- IMU) -> the pairer, which emits every DVL sample it completes."""
        self.imu_pairer.add_nav(_stamp_ns(imu_msg.header.stamp),
                                gtsam.Pose3(r2g(imu_msg.orientation), gtsam.Point3(0.0, 0.0, 0.0)), imu_msg)

    def dvl_callback(self, dvl_msg: DVL) -> None:
        """DVL sample -> the pairer (waits there until the IMU reaches its stamp)."""
        self.imu_pairer.add_sonar(_stamp_ns(dvl_msg.header.stamp), dvl_msg)

    def _dvl_with_attitude(self, dvl_msg: DVL, imu_pose: gtsam.Pose3, _nearest_imu: Imu) -> None:
        """The pairer's output: a DVL sample and the IMU attitude interpolated at its stamp."""
        if self._input_topics is not None:                  # once, at the first step
            self.get_logger().info("[INSTR] inputs " + publisher_counts(self, self._input_topics))
            self._input_topics = None
        self.callback(imu_pose.rotation(), dvl_msg)

    def callback(self, imu_attitude: gtsam.Rot3, dvl_msg: DVL) -> None:
        """Handle the dead reckoning using the IMU and DVL only. Fuse and publish an odometry message.

        Args:
            imu_attitude (gtsam.Rot3): the IMU attitude (world <- IMU) at the DVL stamp
            dvl_msg (DVL): the message from the DVL
        """
        # get the previous pressure msg
        pressure_msg = self.latest_pressure_msg
        # if there is no depth msg, then skip this time step
        if pressure_msg is None:
            return

        # Pressure (Pa) -> depth (m), positive-down (NED); surface reading per pressure_reference.
        curr_depth = pressure_to_depth(pressure_msg.fluid_pressure, self.pressure_reference_pa)

        # Calculate time difference
        dvl_time_sec = dvl_msg.header.stamp.sec + dvl_msg.header.stamp.nanosec / 1e9
        pressure_time_sec = pressure_msg.header.stamp.sec + pressure_msg.header.stamp.nanosec / 1e9
        pd_delay = pressure_time_sec - dvl_time_sec

        if abs(pd_delay) > 1.0:
            self.get_logger().debug(f"Missing pressure msg for {pd_delay}")

        # IMU attitude (world <- IMU) -> body attitude: world <- body = (world <- IMU)(IMU <- body),
        # IMU <- body being the inverse of the imu_pose mounting (body <- IMU). This replaces a
        # hard-coded +90 deg on roll that compensated one particular mounting.
        rot = imu_attitude.compose(self.imu_rot.inverse())

        # if we have no yaw yet, set this one as zero
        if self.imu_yaw0 is None:
            self.imu_yaw0 = rot.yaw()

        # Get a rotation matrix
        rot = gtsam.Rot3.Ypr(rot.yaw()-self.imu_yaw0, rot.pitch(), rot.roll())

        # DVL velocity, sensor frame -> body frame (dvl_mount_rpy)
        vel = self.dvl_rot @ np.array([dvl_msg.velocity.x, dvl_msg.velocity.y, dvl_msg.velocity.z])

        # package the odom message and publish it
        self.send_odometry(vel, rot, dvl_msg.header.stamp, curr_depth, dvl_msg.velocity_covariance)


    def send_odometry(self, vel: np.array, rot: gtsam.Rot3, dvl_time, depth: float,
                      dvl_covariance=None) -> None:
        """Package the odometry given all the DVL, rotation matrix, and depth

        Args:
            vel (np.array): a numpy array (1D) of the DVL velocities
            rot (gtsam.Rot3): the rotation matrix of the vehicle
            dvl_time: the time stamp for the DVL message (builtin_interfaces.msg.Time)
            depth (float): vehicle depth
            dvl_covariance: the DVL message's velocity_covariance (sensor frame, row major);
                None or zeros = unknown, -1 = invalid measurement
        """

        # Convert ROS2 time to seconds
        current_time_sec = dvl_time.sec + dvl_time.nanosec / 1e9

        sample_cov, valid = velocity_cov_body(
            np.zeros(9) if dvl_covariance is None else dvl_covariance, self.dvl_rot, vel,
            *self.dvl_velocity_spec)
        # an invalid DVL sample (msg covariance -1, non-finite) or one above the max velocity:
        # keep the last valid velocity
        if not valid or np.any(np.abs(vel) > self.dvl_max_velocity):
            valid = False
            if self.pose:
                if self.prev_time is not None:
                    prev_time_sec = self.prev_time.sec + self.prev_time.nanosec / 1e9
                    self.dvl_error_timer += (current_time_sec - prev_time_sec)

                if self.dvl_error_timer > 5.0:
                    self.get_logger().warning(
                        f"DVL velocity ({vel[0]:.1f}, {vel[1]:.1f}, {vel[2]:.1f}) "
                        f"exceeds max velocity {self.dvl_max_velocity:.1f} for {self.dvl_error_timer:.1f} secs."
                    )
                vel = self.prev_vel
            else:
                return
        else:
            self.dvl_error_timer = 0.0
            self.dvl_velocity_cov = sample_cov

        if self.pose:
            # figure out how far we moved in the body frame using the DVL message
            prev_time_sec = self.prev_time.sec + self.prev_time.nanosec / 1e9
            dt = current_time_sec - prev_time_sec
            dv = (vel + self.prev_vel) * 0.5
            trans = dv * dt

            # get a rotation matrix with only roll and pitch
            rotation_flat = gtsam.Rot3.Ypr(0, rot.pitch(), rot.roll())

            # the step's displacement in the world, rotated with the heading halfway through the step
            # (step_displacement: second order, like the trapezoid on the velocity above). The
            # step-start heading it replaces turned the direction dt/2 late in turns (0.1 s at 5 Hz).
            disp, yaw_mid = step_displacement(self.pose.rotation().yaw(), rot.yaw(), trans)
            self.nav_cov.step(dt, yaw_mid, disp, self.dvl_velocity_cov,
                              valid and self.dvl_velocity_cov is not None)

            self.pose = gtsam.Pose3(
                rot, gtsam.Point3(self.pose.x() + disp[0], self.pose.y() + disp[1], depth)
            )

        else:
            # init the pose
            self.pose = gtsam.Pose3(rot, gtsam.Point3(0, 0, depth))

        # log this timestep's messages for next time
        self.prev_time = dvl_time
        self.prev_vel = vel

        # Check for new keyframe
        new_keyframe = False
        if not self.keyframes:
            new_keyframe = True
        else:
            prev_kf_time_sec = self.keyframes[-1][0]
            duration = current_time_sec - prev_kf_time_sec
            if duration > self.keyframe_duration:
                odom = self.keyframes[-1][1].between(self.pose)
                odom = g2n(odom)
                translation = np.linalg.norm(odom[:3])
                rotation = abs(odom[-1])

                if (translation > self.keyframe_translation or
                    rotation > self.keyframe_rotation):
                    new_keyframe = True

        if new_keyframe:
            self.keyframes.append((current_time_sec, self.pose))

        self.publish_pose(new_keyframe)

        # send path topic
        pose_stamped = geometry_msgs.msg.PoseStamped()
        pose_stamped.header.stamp = self.prev_time
        pose_stamped.header.frame_id = "odom"
        pose_stamped.pose = g2r(self.pose)
        self.path_msg.poses.append(pose_stamped)

        self.path_msg.header.stamp = self.prev_time
        self.path_pub.publish(self.path_msg)


    def publish_pose(self, publish_traj: bool = False) -> None:
        """Publish the pose

        Args:
            publish_traj (bool, optional): Are we publishing the whole set of keyframes?. Defaults to False.
        """
        if self.pose is None:
            return

        # Create header
        odom_msg = Odometry()
        odom_msg.header.stamp = self.prev_time
        odom_msg.header.frame_id = "odom"

        # pose in odom frame
        odom_msg.pose.pose = g2r(self.pose)
        cov = np.zeros((6, 6))
        cov[:2, :2] = self.nav_cov.position_covariance()
        cov[5, 5] = self.nav_cov.sigma_psi ** 2
        odom_msg.pose.covariance = cov.ravel().tolist()

        # twist in local frame
        odom_msg.child_frame_id = "base_link"
        odom_msg.twist.twist.linear.x = 0.0
        odom_msg.twist.twist.linear.y = 0.0
        odom_msg.twist.twist.linear.z = 0.0
        odom_msg.twist.twist.angular.x = 0.0
        odom_msg.twist.twist.angular.y = 0.0
        odom_msg.twist.twist.angular.z = 0.0

        self.odom_pub.publish(odom_msg)

        # Broadcast TF
        t = TransformStamped()
        t.header.stamp = self.prev_time
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'

        p = odom_msg.pose.pose.position
        q = odom_msg.pose.pose.orientation

        t.transform.translation.x = p.x
        t.transform.translation.y = p.y
        t.transform.translation.z = p.z
        t.transform.rotation.x = q.x
        t.transform.rotation.y = q.y
        t.transform.rotation.z = q.z
        t.transform.rotation.w = q.w

        self.tf_broadcaster.sendTransform(t)

        # Compare with ground truth if available
        if self.latest_odometry_gt is not None:
            gt_pos = self.latest_odometry_gt.pose.pose.position
            dr_pos = odom_msg.pose.pose.position

            # Calculate position error
            error_x = dr_pos.x - gt_pos.x
            error_y = dr_pos.y - gt_pos.y
            error_z = dr_pos.z - gt_pos.z
            error_2d = np.sqrt(error_x**2 + error_y**2)
            error_3d = np.sqrt(error_x**2 + error_y**2 + error_z**2)

            # Log error periodically (every 50 updates to avoid spam)
            if not hasattr(self, 'error_log_counter'):
                self.error_log_counter = 0

            self.error_log_counter += 1
            if self.error_log_counter >= 50:
                self.get_logger().info(
                    f'Dead Reckoning Error - 2D: {error_2d:.3f}m, 3D: {error_3d:.3f}m '
                    f'(X: {error_x:.3f}, Y: {error_y:.3f}, Z: {error_z:.3f})'
                )
                self.error_log_counter = 0

        if publish_traj:
            traj = np.array([g2n(pose) for _, pose in self.keyframes])
            traj_msg = ros_colorline_trajectory(traj)
            traj_msg.header.stamp = self.prev_time
            traj_msg.header.frame_id = "odom"
            self.traj_pub.publish(traj_msg)


def main(args=None):
    rclpy.init(args=args)
    node = DeadReckoningNode()

    try:
        rclpy.spin(node)
    except rclpy.executors.ExternalShutdownException:
        if rclpy.ok():
            raise
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
