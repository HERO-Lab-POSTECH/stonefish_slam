"""
Topics for the stonefish_slam project (ROS2)
"""

# Stonefish simulator topics
IMU_TOPIC = "/bluerov2/imu"
DVL_TOPIC = "/bluerov2/dvl_sim"
DEPTH_TOPIC = "/bluerov2/pressure"
SONAR_TOPIC = "/bluerov2/sonar"  # To be confirmed
GYRO_TOPIC = "/bluerov2/gyro"

# SLAM namespace
SLAM_NS = "/stonefish_slam/"

# SLAM-related topics
GYRO_INTEGRATION_TOPIC = SLAM_NS + "gyro_integrated"
SONAR_FUSION_TOPIC = SLAM_NS + "sonar_fusion"
# Use simulator's odometry directly instead of dead_reckoning/kalman output
LOCALIZATION_ODOM_TOPIC = "/bluerov2/odometry"  # Changed from SLAM_NS + "localization/odom"
LOCALIZATION_TRAJ_TOPIC = SLAM_NS + "localization/traj"
SLAM_POSE_TOPIC = SLAM_NS + "slam/pose"
SLAM_ODOM_TOPIC = SLAM_NS + "slam/odom"
SLAM_TRAJ_TOPIC = SLAM_NS + "slam/traj"
SLAM_CLOUD_TOPIC = SLAM_NS + "slam/cloud"
SLAM_CONSTRAINT_TOPIC = SLAM_NS + "slam/constraint"
SLAM_ISAM2_TOPIC = SLAM_NS + "slam/isam2"
SLAM_PREDICT_SLAM_UPDATE_SERVICE = SLAM_NS + "slam/predict_slam_update"

# Mapping topics
MAPPING_INTENSITY_TOPIC = SLAM_NS + "mapping/intensity"
MAPPING_OCCUPANCY_TOPIC = SLAM_NS + "mapping/occupancy"
MAPPING_GET_MAP_SERVICE = SLAM_NS + "mapping/get_map"

# Feature extraction topics
SONAR_FEATURE_TOPIC = SLAM_NS + "feature_extraction/feature"
SONAR_FEATURE_IMG_TOPIC = SLAM_NS + "feature_extraction/feature_img"


def publisher_counts(node, inputs) -> str:
    """'<label>=<topic> pubs=<n> matched=<m>' for each (label, topic, reader QoS profile).

    pubs: the publishers the ROS graph shows on the topic; matched: those that offer what the
    reader requests, for the two request-offered policies the readers here set (a RELIABLE reader
    takes only a RELIABLE writer, a TRANSIENT_LOCAL one only a TRANSIENT_LOCAL writer). A source
    that cannot connect shows as pubs > matched — nothing else says so but a QoS warning.
    Reliability is a parameter nowhere; whether to make it one is the operator's decision.
    """
    parts = []
    for label, topic, qos in inputs:
        infos = node.get_publishers_info_by_topic(topic)
        matched = sum(1 for info in infos if _offers(info.qos_profile, qos))
        parts.append(f"{label}={topic} pubs={len(infos)} matched={matched}")
    return " ".join(parts)


def _offers(offered, requested) -> bool:
    return ((requested.reliability.name != 'RELIABLE' or offered.reliability.name == 'RELIABLE')
            and (requested.durability.name != 'TRANSIENT_LOCAL'
                 or offered.durability.name == 'TRANSIENT_LOCAL'))


__all__ = [
    'publisher_counts',
    'IMU_TOPIC',
    'DVL_TOPIC',
    'DEPTH_TOPIC',
    'SONAR_TOPIC',
    'GYRO_TOPIC',
    'SLAM_NS',
    'GYRO_INTEGRATION_TOPIC',
    'SONAR_FUSION_TOPIC',
    'LOCALIZATION_ODOM_TOPIC',
    'LOCALIZATION_TRAJ_TOPIC',
    'SLAM_POSE_TOPIC',
    'SLAM_ODOM_TOPIC',
    'SLAM_TRAJ_TOPIC',
    'SLAM_CLOUD_TOPIC',
    'SLAM_CONSTRAINT_TOPIC',
    'SLAM_ISAM2_TOPIC',
    'SLAM_PREDICT_SLAM_UPDATE_SERVICE',
    'MAPPING_INTENSITY_TOPIC',
    'MAPPING_OCCUPANCY_TOPIC',
    'MAPPING_GET_MAP_SERVICE',
    'SONAR_FEATURE_TOPIC',
    'SONAR_FEATURE_IMG_TOPIC',
]
