#!/usr/bin/env python3
"""Static transforms for the AirMouse sensor rig.

* ``base_link`` -> ``laser_frame`` : 2D LiDAR mount on the airframe
* ``base_link`` -> ``oakd_frame``  : OAK-D Lite (RGB/stereo/IMU) mount; the
  ``oakd_frame`` convention is ROS body FLU (x forward, y left, z up).

Frames are identical in ``hw`` and ``sitl`` mode so the autonomy stack is
byte-for-byte the same in simulation and on the real drone.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        # base_link -> laser_frame (RPLIDAR A1 on the top LiDAR deck, Z=+122 mm)
        DeclareLaunchArgument('laser_x', default_value='0.0'),
        DeclareLaunchArgument('laser_y', default_value='0.0'),
        DeclareLaunchArgument('laser_z', default_value='0.122'),
        DeclareLaunchArgument('laser_yaw', default_value='0.0'),
        # base_link -> oakd_frame (OAK-D Lite nose mount, FLU;
        # 15 deg down tilt per NIDAR Drone V.6 CAD spec)
        DeclareLaunchArgument('oakd_x', default_value='0.062'),
        DeclareLaunchArgument('oakd_y', default_value='0.0'),
        DeclareLaunchArgument('oakd_z', default_value='0.055'),
        DeclareLaunchArgument('oakd_pitch', default_value='-0.2618'),
        DeclareLaunchArgument('oakd_yaw', default_value='0.0'),
    ]

    laser_tf = Node(
        package='tf2_ros', executable='static_transform_publisher', name='tf_base_to_laser',
        arguments=[
            '--x', LaunchConfiguration('laser_x'),
            '--y', LaunchConfiguration('laser_y'),
            '--z', LaunchConfiguration('laser_z'),
            '--roll', '0.0', '--pitch', '0.0', '--yaw', LaunchConfiguration('laser_yaw'),
            '--frame-id', 'base_link', '--child-frame-id', 'laser_frame',
        ],
    )
    oakd_tf = Node(
        package='tf2_ros', executable='static_transform_publisher', name='tf_base_to_oakd',
        arguments=[
            '--x', LaunchConfiguration('oakd_x'),
            '--y', LaunchConfiguration('oakd_y'),
            '--z', LaunchConfiguration('oakd_z'),
            '--roll', '0.0', '--pitch', LaunchConfiguration('oakd_pitch'),
            '--yaw', LaunchConfiguration('oakd_yaw'),
            '--frame-id', 'base_link', '--child-frame-id', 'oakd_frame',
        ],
    )

    return LaunchDescription(args + [laser_tf, oakd_tf])
