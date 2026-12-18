from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default = Path(get_package_share_directory("automatic_parking")) / "config" / "jetson.yaml"
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=str(default)),
        *[Node(package="automatic_parking", executable=name, namespace="automatic_parking",
               parameters=[LaunchConfiguration("config")], output="screen")
          for name in ("bev_adapter", "slot_detector", "parking_pose", "parking_supervisor")],
    ])
