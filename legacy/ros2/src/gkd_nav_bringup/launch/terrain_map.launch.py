"""MID-360, native Point-LIO and terrain visualization in RViz."""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution


def generate_launch_description():
    share = get_package_share_directory('gkd_nav_bringup')
    defaults = {
        'start_driver': 'true', 'rviz': 'true',
        'lidar_topic': '/livox/lidar', 'imu_topic': '/livox/imu',
        'config': PathJoinSubstitution([share, 'config', 'MID360_config.json']),
        'params': PathJoinSubstitution([share, 'config', 'point_lio.yaml']),
        'terrain_params': PathJoinSubstitution([share, 'config', 'terrain_map.yaml']),
    }
    arguments = {name: LaunchConfiguration(name) for name in defaults}
    arguments.update(terrain='true', rviz_config=PathJoinSubstitution([share, 'config', 'terrain_map.rviz']))
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()],
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([share, 'launch', 'point_lio.launch.py'])),
            launch_arguments=arguments.items()),
    ])
