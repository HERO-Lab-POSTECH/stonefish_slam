#!/usr/bin/env python3
"""The entry the three-institute integration calls (trajectory_integration/scripts/run_pass_b.sh):

    ros2 launch stonefish_slam localization.launch.py vehicle_name:=bluerov2 use_sim_time:=true rviz:=false

It is slam.launch.py with mode:=localization (scan matching on; loop closure and maps off) and the
integration scenario's data profile — nothing of its own. The output is /stonefish_slam/slam/odom
(nav_msgs/Odometry, header.frame_id world_ned), the topic trajectory_integration reads.

No ground truth is read: the first keyframe is NOT anchored to /vehicle_synced/dynamics/odometry,
unlike the August node this launch name comes from and unlike the KNU / KMU nodes, so the output
is in /lig_nav's own frame (world_ned axes, origin off by the drift before the first frame). To
anchor it as the integration convention does, add a profile that sets lignav_gt_anchor_topic to
override_config — that puts ground truth in the estimation path, the operator's decision.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

PKG_SHARE = get_package_share_directory('stonefish_slam')
# The v2.7 integration bags: compressed FLS + /lig_nav (real_bag) and the LIGnav type, tilt (v2_7).
INTEGRATION_PROFILE = ','.join(os.path.join(PKG_SHARE, 'config', name) for name in (
    'real_bag_overrides.yaml', 'v2_7_scenario_overrides.yaml'))


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('vehicle_name', default_value='bluerov2'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument(
            'override_config', default_value=INTEGRATION_PROFILE,
            description='yaml profile(s) over config/slam.yaml, comma-separated, later wins'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(PKG_SHARE, 'launch', 'slam.launch.py')),
            launch_arguments={
                'mode': 'localization',
                'vehicle_name': LaunchConfiguration('vehicle_name'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'rviz': LaunchConfiguration('rviz'),
                'override_config': LaunchConfiguration('override_config'),
                'icp_config_file': 'icp_real_bag.yaml',
                'evaluate': 'false',     # the observers read ground truth; the integration scores apart
            }.items()),
    ])
