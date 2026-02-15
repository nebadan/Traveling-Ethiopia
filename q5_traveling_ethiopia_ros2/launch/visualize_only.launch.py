"""
Launch file: Search visualization only (no Gazebo, lightweight).

Launches just the search visualizer + RViz2 for demonstrating
the path search without the full simulation.
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_share = get_package_share_directory("traveling_ethiopia")
    rviz_config = os.path.join(pkg_share, "rviz", "visualizer.rviz")

    # Launch arguments
    initial_state_arg = DeclareLaunchArgument(
        "initial_state", default_value="Addis Ababa",
        description="Starting city"
    )
    goal_state_arg = DeclareLaunchArgument(
        "goal_state", default_value="Harar",
        description="Goal city"
    )

    # Search Visualizer
    search_visualizer = Node(
        package="traveling_ethiopia",
        executable="search_visualizer.py",
        name="search_visualizer",
        parameters=[{
            "initial_state": LaunchConfiguration("initial_state"),
            "goal_state": LaunchConfiguration("goal_state"),
        }],
        output="screen",
    )

    # RViz2
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_config],
        output="screen",
    )

    return LaunchDescription([
        initial_state_arg,
        goal_state_arg,
        search_visualizer,
        rviz,
    ])
