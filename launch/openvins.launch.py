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

# https://github.com/ethz-asl/rotors_simulator/tree/master/rotors_description/meshes
QUAD_MESH_RESOURCE = 'package://as2_open_vins_isaac_sim/meshes/iris.dae'

# Alternatively:
# QUAD_MESH_RESOURCE = 'file:///absolute/path/to/iris.dae'

def replace_variable(match):
    name = match.group(1) or match.group(2)
    if name not in os.environ:
        raise RuntimeError(f'RViz config requires environment variable {name}')
    return os.environ[name]


def _prepare_tmp_config_file(filename, context):
    namespace = LaunchConfiguration('namespace').perform(context)
    autopilot = LaunchConfiguration('autopilot').perform(context)
    dirname = os.path.dirname(filename)

    contents = Path(filename).read_text(encoding='utf-8')

    contents = re.sub(
        r'\$(?:\{([A-Za-z_][A-Za-z0-9_]*)\}|([A-Za-z_][A-Za-z0-9_]*))',
        replace_variable,
        contents,
    )

    contents = contents.replace('{{NAMESPACE}}', namespace)
    contents = contents.replace('{{AUTOPILOT}}', autopilot)
    contents = contents.replace('{{DIR}}', dirname)

    with tempfile.NamedTemporaryFile(
        mode='w', encoding='utf-8', prefix='openvins-', suffix='.rviz',
        dir='/tmp', delete=False,
    ) as tmp_file:
        tmp_path = Path(tmp_file.name)
        try:
            tmp_file.write(contents)

            return tmp_file
        except Exception:
            tmp_path.unlink(missing_ok=True)
            raise


def _prepare_rviz_node(config_path):
    return Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        namespace=LaunchConfiguration('namespace'),
        output='screen',
        arguments=['-d', str(config_path)],
        parameters=[{
            'use_sim_time': ParameterValue(
                LaunchConfiguration('use_sim_time'), value_type=bool,
            ),
        }],
    )


def _prepare_marker_publisher(namespace, name, frame_id):
    marker_namespace = namespace.strip('/')
    marker_topic = f'/{marker_namespace}/{name}' if marker_namespace else f'/{name}'

    marker_message = {
        'header': {
            'frame_id': frame_id,
            'stamp': {'sec': 0, 'nanosec': 0},
        },
        'ns': marker_namespace,
        'id': 0,
        'type': 10,  # Marker.MESH_RESOURCE
        'action': 0,  # Marker.ADD
        'mesh_resource': QUAD_MESH_RESOURCE,
        'mesh_use_embedded_materials': True,
        'pose': {
            'position': {'x': 0.0, 'y': 0.0, 'z': 0.0},
            'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0},
        },
        # Multipliers: preserve the dimensions defined in the mesh.
        'scale': {'x': 1.0, 'y': 1.0, 'z': 1.0},
        'color': {'r': 1.0, 'g': 1.0, 'b': 1.0, 'a': 1.0},
        'frame_locked': True,
        'lifetime': {'sec': 0, 'nanosec': 0},
    }

    # Publish repeatedly so late subscribers and restarted RViz receive the mesh.
    # A zero timestamp uses the latest TF; frame_locked follows the imu frame.
    return ExecuteProcess(
        cmd=[
            'ros2', 'topic', 'pub', '--rate', '1', '--print', '0',
            '--wait-matching-subscriptions', '0',
            '--qos-reliability', 'reliable',
            '--qos-durability', 'transient_local',
            '--qos-depth', '1',
            marker_topic,
            'visualization_msgs/msg/Marker',
            json.dumps(marker_message),
        ],
        output='screen',
    )


def _launch_rviz(context):
    """Expand environment placeholders and launch RViz with a temporary config."""
    config_path = LaunchConfiguration('rviz_config').perform(context)
    namespace = LaunchConfiguration('namespace').perform(context)

    temporary_config = _prepare_tmp_config_file(config_path, context)

    # ls -la /tmp/openvins-*.rviz
    rviz_tmp_config_path = Path(temporary_config.name)

    def cleanup_config(_context):
        rviz_tmp_config_path.unlink(missing_ok=True)
        return []

    rviz_node = _prepare_rviz_node(rviz_tmp_config_path)
    marker_odom_publisher = _prepare_marker_publisher(namespace, 'marker_odom', 'imu')

    gps_frame_id = f"{namespace.strip('/')}/gps_link".lstrip('/')
    marker_gps_publisher = _prepare_marker_publisher(namespace, 'marker_gps', gps_frame_id)

    return [
        RegisterEventHandler(OnShutdown(
            on_shutdown=[OpaqueFunction(function=cleanup_config)],
        )),
        RegisterEventHandler(OnProcessExit(
            target_action=rviz_node,
            on_exit=[OpaqueFunction(function=cleanup_config)],
        )),

        rviz_node,

        marker_odom_publisher,
        marker_gps_publisher,
    ]


def _launch_ov_msckf(context):
    config_path = LaunchConfiguration('config_path').perform(context)

    # temporary_ov_msckf_config = _prepare_tmp_config_file(config_path, context)
    #
    # # ls -la /tmp/openvins-*.rviz
    # ov_msckf_config_path = Path(temporary_ov_msckf_config.name)
    #
    # def cleanup_ov_msckf_config(_context):
    #     ov_msckf_config_path.unlink(missing_ok=True)
    #     return []

    ov_msckf_node = Node(
        package='ov_msckf',
        executable='run_subscribe_msckf',
        name='openvins',
        namespace=LaunchConfiguration('namespace'),
        output='screen',
        # OpenVINS reads its own OpenCV YAML through config_path. It is not
        # a ROS parameter-file YAML; camera count and stereo mode stay in it.
        parameters=[{
            #'config_path': ParameterValue(str(ov_msckf_config_path)),
            'config_path': ParameterValue(
                LaunchConfiguration('config_path'), value_type=str,
            ),
            'use_sim_time': ParameterValue(
                LaunchConfiguration('use_sim_time'), value_type=bool,
            ),
        }],
    )

    return [
        # RegisterEventHandler(OnShutdown(
        #     on_shutdown=[OpaqueFunction(function=cleanup_ov_msckf_config)],
        # )),
        # RegisterEventHandler(OnProcessExit(
        #     target_action=ov_msckf_node,
        #     on_exit=[OpaqueFunction(function=cleanup_ov_msckf_config)],
        # )),

        ov_msckf_node,
    ]

# Hot-Fix for AS2 + OpenVins -> RVIZ and /drone0/pathimu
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
            '--yaw', '3.141592653589793',  # radians: 180°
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
    default_rviz_config = PathJoinSubstitution([
        FindPackageShare('as2_open_vins_isaac_sim'),
        'config',
        'rviz',
        'default.rviz',
    ])

    """Declare CLI arguments and start OpenVINS with optional RViz."""
    default_ov_config = PathJoinSubstitution([
        FindPackageShare('as2_open_vins_isaac_sim'),
        'config',
        'quad-iris',
        'stereo',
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
            'config_path',
            default_value=default_ov_config,
            description='Path to the main OpenVINS estimator_config.yaml file.',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use the simulator /clock for the ROS node clock.',
        ),

        # ----------------------------------------------------------------- #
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

        # ----------------------------------------------------------------- #
        # DeclareLaunchArgument(
        #     'gps',
        #     default_value='false',
        #     description='Publish GPS ENU TF and path_gps from sensors/gps.',
        # ),
        # Node(
        #     package='as2_open_vins_isaac_sim',
        #     executable='gps_to_tf',
        #     name='gps_to_tf',
        #     namespace=LaunchConfiguration('namespace'),
        #     condition=IfCondition(LaunchConfiguration('gps')),
        #     output='screen',
        #     parameters=[{
        #         'use_sim_time': ParameterValue(
        #             LaunchConfiguration('use_sim_time'), value_type=bool,
        #         ),
        #     }],
        # ),

        # ----------------------------------------------------------------- #
        OpaqueFunction(
            function=_launch_ov_msckf,
        ),
        OpaqueFunction(
            function=_launch_tf,
        ),
        OpaqueFunction(
            function=_launch_rviz,
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
