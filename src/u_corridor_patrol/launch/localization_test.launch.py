from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('u_corridor_patrol'))
    robot_description = (
        share / 'urdf' / 'four_wheel_diff_bs_robot.urdf'
    ).read_text(encoding='utf-8')

    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            default_value=(
                '/workspace/5floor_newproject/u-corridor-slam/'
                'map_20261210_065459.yaml'
            ),
            description='Absolute path to a saved occupancy map YAML',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': False,
            }],
        ),
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[{
                'yaml_filename': LaunchConfiguration('map'),
                'use_sim_time': False,
            }],
        ),
        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            parameters=[str(share / 'config' / 'amcl_localization.yaml')],
        ),
    ])
