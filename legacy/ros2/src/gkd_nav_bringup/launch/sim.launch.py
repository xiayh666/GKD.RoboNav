"""Webots sensors -> real /livox topics -> native Point-LIO (and optionally terrain_map).

Start Webots on the host first (world with the <extern> robot "ROBO").
"""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('gkd_nav_bringup')

    def cfg(name):
        return PathJoinSubstitution([share, 'config', name])

    return LaunchDescription([
        DeclareLaunchArgument('webots_url', default_value='tcp://localhost:1234/ROBO'),
        DeclareLaunchArgument('terrain', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('rviz_config', default_value=cfg('terrain_map.rviz')),
        DeclareLaunchArgument('scan_span', default_value='0.001'),
        # Simulated LiDAR noise, off by default. 0.02 / 0.003 are estimates, not datasheet values.
        DeclareLaunchArgument('lidar_range_noise', default_value='0.0'),
        DeclareLaunchArgument('lidar_outlier_ratio', default_value='0.0'),
        Node(package='gkd_nav_bringup', executable='webots_sensor_bridge.py',
             name='webots_sensor_bridge', output='screen',
             respawn=True, respawn_delay=2.0,  # reconnect after "Reload World"
             parameters=[{'webots_url': LaunchConfiguration('webots_url'),
                          'scan_span': ParameterValue(LaunchConfiguration('scan_span'), value_type=float),
                          'lidar_range_noise': ParameterValue(LaunchConfiguration('lidar_range_noise'), value_type=float),
                          'lidar_outlier_ratio': ParameterValue(LaunchConfiguration('lidar_outlier_ratio'), value_type=float)}]),
        Node(package='point_lio_ros', executable='point_lio_node',
             name='point_lio', output='screen',
             parameters=[cfg('point_lio.yaml'), cfg('terrain_map.yaml'), cfg('point_lio_sim.yaml'),
                         {'terrain.enabled': ParameterValue(LaunchConfiguration('terrain'), value_type=bool)}]),
        Node(package='rviz2', executable='rviz2', output='screen',
             condition=IfCondition(LaunchConfiguration('rviz')),
             parameters=[{'use_sim_time': True}],
             arguments=['-d', LaunchConfiguration('rviz_config')]),
    ])
