"""
Launch file: Full simulation with Nav2 autonomous navigation.

Launches:
  1. Gazebo Sim with ethiopia.world
  2. Robot State Publisher
  3. Gazebo-ROS bridge (cmd_vel, odom, scan, imu, camera, clock)
  4. Robot spawn via /robot_description topic
  5. Static map→odom TF
  6. Nav2 bringup
  7. City Navigator node (interactive: click start/goal in RViz)
  8. RViz2
"""

import os
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_share = get_package_share_directory("traveling_ethiopia")

    # Paths
    urdf_file = os.path.join(pkg_share, "urdf", "robot.urdf")
    world_file = os.path.join(pkg_share, "worlds", "ethiopia.sdf")
    rviz_config = os.path.join(pkg_share, "rviz", "visualizer.rviz")
    nav2_params = os.path.join(pkg_share, "config", "nav2_params.yaml")

    # Read URDF
    with open(urdf_file, "r") as f:
        robot_description = f.read()

    # ── Robot State Publisher (must start first so /robot_description is available) ──
    robot_state_pub = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{
            "robot_description": robot_description,
            "use_sim_time": True,
        }],
        output="screen",
    )

    # ── Gazebo Sim ──
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("ros_gz_sim"),
                "launch", "gz_sim.launch.py"
            )
        ),
        launch_arguments={"gz_args": f"-r {world_file}"}.items(),
    )

    # ── Spawn robot from /robot_description topic ──
    # Using -topic instead of -file ensures Gazebo reads the full URDF
    spawn_robot = TimerAction(
        period=3.0,
        actions=[
            Node(
                package="ros_gz_sim",
                executable="create",
                arguments=[
                    "-name", "ethiopia_explorer",
                    "-topic", "/robot_description",
                    "-x", "0.0", "-y", "0.0", "-z", "0.5",
                ],
                output="screen",
            ),
        ],
    )

    # ── Gazebo-ROS bridge ──
    gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist",
            "/odom@nav_msgs/msg/Odometry@gz.msgs.Odometry",
            "/scan@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan",
            "/imu@sensor_msgs/msg/Imu@gz.msgs.IMU",
            "/camera/image_raw@sensor_msgs/msg/Image@gz.msgs.Image",
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
        ],
        output="screen",
    )

    # ── Static TF: map → odom ──
    static_tf_map_odom = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=["0", "0", "0", "0", "0", "0", "map", "odom"],
        parameters=[{"use_sim_time": True}],
        output="screen",
    )

    # ── Nav2 Bringup ──
    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("nav2_bringup"),
                "launch", "navigation_launch.py"
            )
        ),
        launch_arguments={
            "params_file": nav2_params,
            "use_sim_time": "true",
        }.items(),
    )

    # ── City Navigator (delayed for Nav2 startup) ──
    # Uses RViz interactive mode: click "2D Pose Estimate" for start,
    # click "Nav2 Goal" for goal city. The node finds the nearest city.
    city_navigator = TimerAction(
        period=8.0,
        actions=[
            Node(
                package="traveling_ethiopia",
                executable="city_navigator.py",
                name="city_navigator",
                parameters=[{"use_sim_time": True}],
                output="screen",
            ),
        ],
    )

    # ── RViz2 ──
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": True}],
        output="screen",
    )

    return LaunchDescription([
        robot_state_pub,
        gazebo,
        spawn_robot,
        gz_bridge,
        static_tf_map_odom,
        nav2_bringup,
        city_navigator,
        rviz,
    ])
