"""
ftg_node.launch.py — Follow-the-Gap reactive planner

Usage examples:
  # Default (loads param/ftg.yaml, opens rqt_reconfigure)
  ros2 launch follow_the_gap_node ftg_node.launch.py

  # Headless, faster speed
  ros2 launch follow_the_gap_node ftg_node.launch.py gui:=false speed_max:=5.0

  # Tighter bubble, narrower FOV
  ros2 launch follow_the_gap_node ftg_node.launch.py bubble_radius:=0.4 fov_front_deg:=160.0
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("follow_the_gap_node")
    param_file = os.path.join(pkg_share, "param", "ftg.yaml")

    args = [
        DeclareLaunchArgument("gui", default_value="true",
                              description="Open rqt_reconfigure for live parameter tuning"),
        DeclareLaunchArgument("speed_max",          default_value="3.0",
                              description="[m/s] max speed on straights"),
        DeclareLaunchArgument("speed_min",          default_value="0.5",
                              description="[m/s] min speed while cornering"),
        DeclareLaunchArgument("bubble_radius",      default_value="0.30",
                              description="[m] safety bubble radius around closest obstacle"),
        DeclareLaunchArgument("fov_front_deg",      default_value="180.0",
                              description="[deg] symmetric forward FOV considered by FTG"),
        DeclareLaunchArgument("steering_limit_deg", default_value="25.0",
                              description="[deg] hard steering clamp"),
        DeclareLaunchArgument("steering_gain",      default_value="1.0",
                              description="Proportional gain on target beam angle"),
    ]

    ftg_node = Node(
        package="follow_the_gap_node",
        executable="ftg_node",
        name="ftg_node",
        output="screen",
        parameters=[
            param_file,
            {
                "speed_max":          LaunchConfiguration("speed_max"),
                "speed_min":          LaunchConfiguration("speed_min"),
                "bubble_radius":      LaunchConfiguration("bubble_radius"),
                "fov_front_deg":      LaunchConfiguration("fov_front_deg"),
                "steering_limit_deg": LaunchConfiguration("steering_limit_deg"),
                "steering_gain":      LaunchConfiguration("steering_gain"),
            },
        ],
    )

    rqt_node = ExecuteProcess(
        cmd=["rqt", "--standalone", "rqt_reconfigure"],
        condition=IfCondition(LaunchConfiguration("gui")),
        output="screen",
    )

    return LaunchDescription(args + [ftg_node, rqt_node])
