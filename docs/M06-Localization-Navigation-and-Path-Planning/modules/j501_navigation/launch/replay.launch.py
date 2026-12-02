"""Recompute EKF, LiDAR processing and optionally SLAM from bag sensor inputs.

The player must publish only the input allowlist in ROSBAG.md. No simulator,
driver, navigation controller or recorded dynamic TF is started here.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    share = Path(get_package_share_directory('j501_navigation'))
    mode = LaunchConfiguration('mode').perform(context)
    lidar = LaunchConfiguration('lidar').perform(context)
    if mode not in ('mapping', 'perception') or lidar not in ('2d', '3d'):
        raise ValueError('Choose mode:=mapping|perception and lidar:=2d|3d')
    actions = [Node(
        package='robot_localization', executable='ekf_node', name='ekf_filter_node',
        parameters=[LaunchConfiguration('ekf_params'), {'use_sim_time': True}],
        remappings=[('odometry/filtered', '/odom')], output='screen')]
    if lidar == '3d':
        actions.append(Node(
            package='j501_navigation', executable='lidar_perception',
            parameters=[LaunchConfiguration('perception_params'), {'use_sim_time': True}],
            output='screen'))
    if mode == 'mapping':
        actions.append(Node(
            package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
            parameters=[LaunchConfiguration('slam_params'), {'use_sim_time': True}],
            output='screen'))
    return actions


def generate_launch_description():
    share = Path(get_package_share_directory('j501_navigation'))
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mapping'),
        DeclareLaunchArgument('lidar', default_value='3d'),
        DeclareLaunchArgument('ekf_params', default_value=str(share / 'config/ekf.yaml')),
        DeclareLaunchArgument('perception_params', default_value=str(share / 'config/lidar_perception.yaml')),
        DeclareLaunchArgument('slam_params', default_value=str(share / 'config/slam.yaml')),
        OpaqueFunction(function=start),
    ])
