"""Launch OpenVINS with a vehicle namespace and native estimator configuration."""

import os
from pathlib import Path
import re
import tempfile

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

def replace_variable(match):
    name = match.group(1) or match.group(2)
    if name not in os.environ:
        raise RuntimeError(f'RViz config requires environment variable {name}')
    return os.environ[name]

def _prepare_rviz_file(config_path, namespace):
    config_text = Path(config_path).read_text(encoding='utf-8')

    config_text = re.sub(
        r'\$(?:\{([A-Za-z_][A-Za-z0-9_]*)\}|([A-Za-z_][A-Za-z0-9_]*))',
        replace_variable,
        config_text,
    )

    config_text = config_text.replace('{{NAMESPACE}}', namespace)

    with tempfile.NamedTemporaryFile(
        mode='w', encoding='utf-8', prefix='openvins-rviz-', suffix='.rviz',
        dir='/tmp', delete=False,
    ) as tmp_config_file:
        tmp_path = Path(tmp_config_file.name)
        try:
            tmp_config_file.write(config_text)

            return tmp_config_file
        except Exception:
            tmp_path.unlink(missing_ok=True)
            raise

def _launch_rviz(context):
    """Expand environment placeholders and launch RViz with a temporary config."""
    config_path = LaunchConfiguration('rviz_config').perform(context)
    namespace = LaunchConfiguration('namespace').perform(context)

    marker_namespace = namespace.strip('/')
    marker_topic = f'/{marker_namespace}/marker' if marker_namespace else '/marker'

    # Keep publishing so late subscribers and restarted RViz receive the marker.
    # Leave the timestamp at zero to use the latest TF; frame_locked follows imu.
    marker_publisher = ExecuteProcess(
        cmd=[
            'ros2', 'topic', 'pub', '--rate', '1', '--print', '0',
            '--wait-matching-subscriptions', '0',
            '--qos-reliability', 'reliable',
            '--qos-durability', 'transient_local',
            '--qos-depth', '1',
            marker_topic, 'visualization_msgs/msg/Marker',
            '{header: {frame_id: imu}, ns: "' + marker_namespace + '", id: 0, type: 1, action: 0, '
            'pose: {orientation: {w: 1.0}}, '
            'scale: {x: 0.5, y: 0.5, z: 0.2}, '
            'color: {r: 0.1, g: 0.9, b: 0.2, a: 1.0}, frame_locked: true}',
        ],
        output='screen',
    )

    temporary_config = _prepare_rviz_file(config_path, namespace)
    rviz_tmp_config_path = Path(temporary_config.name)
    # ls -la /tmp/openvins-rviz*.rviz

    def cleanup_config(_context):
        rviz_tmp_config_path.unlink(missing_ok=True)
        return []

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        namespace=LaunchConfiguration('namespace'),
        output='screen',
        arguments=['-d', str(rviz_tmp_config_path)],
        parameters=[{
            'use_sim_time': ParameterValue(
                LaunchConfiguration('use_sim_time'), value_type=bool,
            ),
        }],
    )
    return [
        RegisterEventHandler(OnShutdown(
            on_shutdown=[OpaqueFunction(function=cleanup_config)],
        )),
        RegisterEventHandler(OnProcessExit(
            target_action=rviz_node,
            on_exit=[OpaqueFunction(function=cleanup_config)],
        )),
        rviz_node,
        marker_publisher,
    ]


def generate_launch_description():
    """Declare CLI arguments and start OpenVINS with optional RViz."""
    default_ov_config = PathJoinSubstitution([
        FindPackageShare('as2_open_vins_isaac_sim'),
        'config',
        'quad-iris',
        'estimator_config.yaml',
    ])

    default_rviz_config = PathJoinSubstitution([
        FindPackageShare('as2_open_vins_isaac_sim'),
        'config',
        'rviz',
        'default.rviz',
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace',
            default_value='drone0',
            description='Vehicle namespace matching the relative image and IMU topics.',
        ),
        DeclareLaunchArgument(
            'config_path',
            default_value=default_ov_config,
            description='Path to the main OpenVINS estimator_config.yaml file.',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use the simulator /clock for the ROS node clock.',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='false',
            description='Launch RViz with the packaged default configuration.',
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=default_rviz_config,
            description='RViz config whose environment variables are expanded into /tmp.',
        ),
        Node(
            package='ov_msckf',
            executable='run_subscribe_msckf',
            name='openvins',
            namespace=LaunchConfiguration('namespace'),
            output='screen',
            # OpenVINS reads its own OpenCV YAML through config_path. It is not
            # a ROS parameter-file YAML; camera count and stereo mode stay in it.
            parameters=[{
                'config_path': ParameterValue(
                    LaunchConfiguration('config_path'), value_type=str,
                ),
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool,
                ),
            }],
        ),
        OpaqueFunction(
            function=_launch_rviz,
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
