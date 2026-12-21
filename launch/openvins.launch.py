"""Launch OpenVINS with a vehicle namespace and native estimator configuration."""

import os
from pathlib import Path
import re
import tempfile
import json

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

def _launch_ov_msckf(context):
    parameters = {
        'config_path': ParameterValue(LaunchConfiguration('config_path'), value_type=str),
        'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
    }

    log_dir = LaunchConfiguration('state_log_dir').perform(context)
    if log_dir:
        parameters.update({
            'save_total_state': True,
            'filepath_est': str(Path(log_dir) / 'ov_est.txt'),
            'filepath_std': str(Path(log_dir) / 'ov_std.txt'),
        })

    ov_msckf_node = Node(
        package='ov_msckf',
        executable='run_subscribe_msckf',
        name='openvins',
        namespace=LaunchConfiguration('namespace'),
        output='screen',
        parameters=[parameters],
    )
    return [ov_msckf_node]


# The global frame has arbitrary yaw at initialization. This TF only aligns the display.
def _launch_tf(context):
    namespace = LaunchConfiguration('namespace').perform(context)

    static_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_global_tf',  # Equivalent to -r __node:=map_global_tf
        arguments=[
            '--frame-id', f'{namespace}/map',
            '--child-frame-id', 'global',
            '--x', '0',
            '--y', '0',
            '--z', '0',
            '--roll', '0',
            '--pitch', '0',
            '--yaw', LaunchConfiguration('global_yaw'),
        ],
        parameters=[{
            'use_sim_time': ParameterValue(
                LaunchConfiguration('use_sim_time'), value_type=bool,
            ),
        }],
        output='screen',
    )

    return [static_tf_node]


def generate_launch_description():
    """Declare CLI arguments and start OpenVINS with optional RViz."""
    default_ov_config = PathJoinSubstitution([
        FindPackageShare('as2_open_vins_isaac_sim'),
        'config',
        'quad-iris-stereo',
        'estimator_config_px4.yaml',
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'autopilot',
            default_value='px4',
            description='Autopilot type',
            choices=['px4', 'ardupilot']
        ),

        DeclareLaunchArgument(
            'namespace',
            default_value='drone0',
            description='Vehicle namespace matching the relative image and IMU topics.',
        ),
        DeclareLaunchArgument(
            'global_yaw',
            default_value='0.0',
            #default_value='3.6651914',  # 210 degrees for drone0 in custom_world.yaml
            description='Yaw of the OpenVINS global frame in the vehicle map frame, in radians.',
        ),
        DeclareLaunchArgument(
            'state_log_dir',
            default_value='',
            description='If set, replace ov_est.txt and ov_std.txt in this directory.',
        ),
        DeclareLaunchArgument(
            'config_path',
            default_value=default_ov_config,
            description='Path to the main OpenVINS estimator_config_px4.yaml file.',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use the simulator /clock for the ROS node clock.',
        ),

        # ----------------------------------------------------------------- #
        OpaqueFunction(
            function=_launch_ov_msckf,
        ),
        OpaqueFunction(
            function=_launch_tf,
        ),
    ])
