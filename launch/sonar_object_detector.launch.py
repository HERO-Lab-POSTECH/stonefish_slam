#!/usr/bin/env python3
"""Launch the sonar object detector (KNU fan image -> vision_msgs/Detection2DArray).

The KNU node itself (`realtime_slam_cpp`) is started separately; this only consumes its image.
Pass `knu_params_file:=<KNU yaml>` to take the four `fan_*` geometry values from the very
file the KNU node runs with (otherwise `config/sonar_object_detector.yaml` defaults apply).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from stonefish_slam.core.sonar_detection import fan_params_from_knu_yaml


def build_node_parameters(context):
    """Parameter dict of the node. String arguments are typed explicitly: a launch argument
    such as `device:=0` would otherwise be parsed as an integer and the node would not start."""
    def text(name):
        return ParameterValue(LaunchConfiguration(name), value_type=str)

    params = {
        'weights_path': text('weights_path'),
        'image_topic': text('image_topic'),
        'device': text('device'),
        'debug_image_topic': text('debug_image_topic'),
        'output_frame_id': text('output_frame_id'),
        'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
    }
    knu_yaml = LaunchConfiguration('knu_params_file').perform(context)
    if knu_yaml:
        params.update(fan_params_from_knu_yaml(knu_yaml))
    return params


def _launch_node(context):
    return [Node(
        package='stonefish_slam',
        executable='sonar_object_detector',
        name='sonar_object_detector',
        parameters=[
            os.path.join(get_package_share_directory('stonefish_slam'),
                         'config', 'sonar_object_detector.yaml'),
            build_node_parameters(context),
        ],
        output='screen',
    )]


def generate_launch_description():
    args = [
        DeclareLaunchArgument('weights_path', default_value='',
                              description='v2 best.pt (required, the node refuses to start without it)'),
        DeclareLaunchArgument('image_topic', default_value='/knu/image/fls2_fan_denoised'),
        DeclareLaunchArgument('device', default_value='cpu', description="'cpu' or a CUDA index"),
        DeclareLaunchArgument('debug_image_topic', default_value='',
                              description="overlay image topic, '' = off"),
        DeclareLaunchArgument('output_frame_id', default_value='',
                              description="'' = copy the image header's frame_id"),
        DeclareLaunchArgument('knu_params_file', default_value='',
                              description="KNU yaml to read fan_* geometry from, '' = yaml defaults"),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=_launch_node)])
