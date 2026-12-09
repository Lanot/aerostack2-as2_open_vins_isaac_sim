"""Launch OpenVINS with a vehicle namespace and native estimator configuration."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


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
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            namespace=LaunchConfiguration('namespace'),
            output='screen',
            arguments=['-d', default_rviz_config],
            parameters=[{
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool,
                ),
            }],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
