"""Existing ROS sensor topics -> Point-LIO and terrain; no driver or actuator owner.

Use with Arena or a recorded ROS source. Installation-specific overrides are explicit.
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
    config = lambda name: PathJoinSubstitution([share, 'config', name])
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('terrain', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('lidar_topic', default_value='/livox/lidar'),
        DeclareLaunchArgument('imu_topic', default_value='/livox/imu'),
        # Reapplying the base file by default introduces no example mount override.
        DeclareLaunchArgument('robot_params', default_value=config('point_lio.yaml')),
        Node(package='point_lio_ros', executable='point_lio_node',
             name='point_lio', output='screen',
             parameters=[config('point_lio.yaml'), config('terrain_map.yaml'),
                         LaunchConfiguration('robot_params'),
                         {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                          'terrain.enabled': ParameterValue(LaunchConfiguration('terrain'), value_type=bool)}],
             remappings=[('livox/lidar', LaunchConfiguration('lidar_topic')),
                         ('livox/imu', LaunchConfiguration('imu_topic'))]),
        Node(package='rviz2', executable='rviz2', output='screen',
             condition=IfCondition(LaunchConfiguration('rviz')),
             parameters=[{'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}],
             arguments=['-d', config('terrain_map.rviz')]),
    ])
