#!/usr/bin/env python3
"""Launch the sonar object detector (KNU fan image -> vision_msgs/Detection2DArray).

The KNU node itself (`realtime_slam_cpp`) is started separately; this only consumes its image.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument('weights_path', default_value='',
                              description='v2 best.pt (required, the node refuses to start without it)'),
        DeclareLaunchArgument('image_topic', default_value='/knu/image/fls2_fan_denoised'),
        DeclareLaunchArgument('device', default_value='cpu'),
        DeclareLaunchArgument('debug_image_topic', default_value='',
                              description="overlay image topic, '' = off"),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
    ]
    node = Node(
        package='stonefish_slam',
        executable='sonar_object_detector',
        name='sonar_object_detector',
        parameters=[
            os.path.join(get_package_share_directory('stonefish_slam'),
                         'config', 'sonar_object_detector.yaml'),
            {
                'weights_path': LaunchConfiguration('weights_path'),
                'image_topic': LaunchConfiguration('image_topic'),
                'device': LaunchConfiguration('device'),
                'debug_image_topic': LaunchConfiguration('debug_image_topic'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            },
        ],
        output='screen',
    )
    return LaunchDescription(args + [node])
