#!/usr/bin/env python3
"""Launch the sonar object detector (KNU fan image -> vision_msgs/Detection2DArray).

The KNU node itself (`realtime_slam_cpp`) is started separately; this only consumes its image.
Pass `knu_params_file:=<KNU yaml>` to take the four `fan_*` geometry values from the very
file the KNU node runs with (otherwise `config/sonar_object_detector.yaml` defaults apply).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# the four KNU parameters that fix the fan image geometry (same names as in the KNU yaml)
FAN_PARAM_NAMES = ('fan_rmax_m', 'fan_rmin_m', 'fan_half_fov_deg', 'fan_out_width_px')


def fan_params_from_knu_yaml(path):
    """The four fan parameters from a KNU params file.

    Args:
        path: The yaml `realtime_slam_cpp` is started with; its top-level key must be
            `knu` (the KNU node name) with `ros__parameters` below it.

    Returns:
        dict: `FAN_PARAM_NAMES` -> value (floats, `fan_out_width_px` int).

    Raises:
        KeyError: When the `knu` section or any of the four is missing (no silent default).
    """
    import yaml
    with open(path) as fh:
        section = yaml.safe_load(fh)['knu']['ros__parameters']
    out = {k: float(section[k]) for k in FAN_PARAM_NAMES}
    out['fan_out_width_px'] = int(out['fan_out_width_px'])
    return out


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
    actions = []
    if not LaunchConfiguration('knu_params_file').perform(context):
        actions.append(LogInfo(msg='WARNING sonar_object_detector: knu_params_file not given, '
                                   'fan geometry = defaults of config/sonar_object_detector.yaml '
                                   '(KNU yaml not read); they must equal the KNU node\'s fan_* values'))
    return actions + [Node(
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
