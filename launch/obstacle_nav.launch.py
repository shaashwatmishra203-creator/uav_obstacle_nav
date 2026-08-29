"""Bring up the lidar bridge and the offboard navigator.

Assumes PX4 SITL, Gazebo, and MicroXRCEAgent are already running.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument("goal_x", default_value="18.0",
                              description="Goal north position (NED, metres)"),
        DeclareLaunchArgument("goal_y", default_value="0.0",
                              description="Goal east position (NED, metres)"),
        DeclareLaunchArgument("cruise_altitude", default_value="3.0"),
        DeclareLaunchArgument("v_max", default_value="2.0"),
        DeclareLaunchArgument("safety_margin", default_value="0.45"),
        DeclareLaunchArgument("gz_topic", default_value="",
                              description="Gazebo lidar topic; empty = autodiscover"),
    ]

    bridge = Node(
        package="uav_obstacle_nav",
        executable="gz_lidar_bridge",
        name="gz_lidar_bridge",
        output="screen",
        parameters=[{
            "gz_topic": LaunchConfiguration("gz_topic"),
            "ros_topic": "/uav/scan",
            "frame_id": "lidar_link",
            "publish_rate": 30.0,
        }],
    )

    navigator = Node(
        package="uav_obstacle_nav",
        executable="offboard_navigator",
        name="offboard_navigator",
        output="screen",
        parameters=[{
            "goal_x": LaunchConfiguration("goal_x"),
            "goal_y": LaunchConfiguration("goal_y"),
            "cruise_altitude": LaunchConfiguration("cruise_altitude"),
            "v_max": LaunchConfiguration("v_max"),
            "safety_margin": LaunchConfiguration("safety_margin"),
        }],
    )

    return LaunchDescription(args + [bridge, navigator])
