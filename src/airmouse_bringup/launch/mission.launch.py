#!/usr/bin/env python3
"""Master mission launch for the AirMouse drone (NIDAR / Team Roxx Air Vehicles).

Supports two modes:

* ``mode:=hw``   — live flight: Zerodrag Strix H7 over UART (/dev/ttyHS1 @
  921600), real OAK-D Lite (DepthAI) + 2D LiDAR, Basalt VIO, slam_toolbox 2D
  SLAM, Wavefront Frontier Detection + A* exploration, ROXX GCS streaming.
* ``mode:=sitl`` — full software simulation: ArduPilot SITL + simulated
  15 m x 15 m wooden-partition maze (survivors S1-S6), mock LiDAR / VIO /
  Spatial-YOLO from ``airmouse_sim``, same autonomy stack and GCS streams.

Usage::

    ros2 launch airmouse_bringup mission.launch.py mode:=sitl
    ros2 launch airmouse_bringup mission.launch.py mode:=hw use_slam:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _bool(value: str) -> bool:
    return str(value).lower() in ('1', 'true', 'yes', 'on')


def launch_setup(context, *args, **kwargs):
    """Build the node graph for the selected mode (resolved at launch time)."""
    mode = LaunchConfiguration('mode').perform(context).strip().lower()
    if mode not in ('hw', 'sitl'):
        raise RuntimeError(f"mission.launch.py: invalid mode '{mode}' (expected 'hw' or 'sitl')")
    use_slam = _bool(LaunchConfiguration('use_slam').perform(context))

    bringup_share = get_package_share_directory('airmouse_bringup')
    params_file = os.path.join(bringup_share, 'config',
                               'sitl.yaml' if mode == 'sitl' else 'hardware.yaml')
    slam_params_file = os.path.join(bringup_share, 'config', 'slam_toolbox.yaml')

    # ---- static transforms: base_link -> laser_frame / oakd_frame ------------
    actions = [
        IncludeLaunchDescription(
            _launch_source(os.path.join(bringup_share, 'launch', 'static_tf.launch.py')),
            launch_arguments={'use_sim_time': 'false'}.items(),
        )
    ]

    # ---- 2D SLAM (slam_toolbox): /scan + odom -> /map ------------------------
    if use_slam:
        try:
            slam_share = get_package_share_directory('slam_toolbox')
            actions.append(
                IncludeLaunchDescription(
                    _launch_source(os.path.join(slam_share, 'launch',
                                                'online_async_launch.py')),
                    launch_arguments={
                        'use_sim_time': 'false',
                        'slam_params_file': slam_params_file,
                    }.items(),
                )
            )
        except Exception as exc:  # package missing -> keep the rest of the stack alive
            print(f'[airmouse_bringup] WARNING: slam_toolbox unavailable ({exc}); '
                  f'running without 2D SLAM (/map will not be published)')

    common = [params_file, {'mode': mode}]

    # ---- perception ----------------------------------------------------------
    actions.append(Node(
        package='airmouse_perception', executable='oakd_bridge_node',
        name='oakd_bridge', output='screen', parameters=common,
    ))
    actions.append(Node(
        package='airmouse_perception', executable='basalt_wrapper_node',
        name='basalt_wrapper', output='screen', parameters=common,
    ))

    # ---- flight-controller bridge + GCS relay --------------------------------
    actions.append(Node(
        package='airmouse_fc_bridge', executable='mavlink_bridge_node',
        name='mavlink_bridge', output='screen', parameters=common,
    ))
    actions.append(Node(
        package='airmouse_fc_bridge', executable='gcs_telemetry_relay',
        name='gcs_telemetry_relay', output='screen', parameters=common,
    ))

    # ---- navigation + mission ------------------------------------------------
    actions.append(Node(
        package='airmouse_navigation', executable='wfd_astar_planner',
        name='wfd_astar_planner', output='screen', parameters=common,
    ))
    actions.append(Node(
        package='airmouse_navigation', executable='path_follower_node',
        name='path_follower', output='screen', parameters=common,
    ))
    actions.append(Node(
        package='airmouse_navigation', executable='mission_manager',
        name='mission_manager', output='screen', parameters=common,
    ))

    # ---- simulation harness (sitl only) --------------------------------------
    if mode == 'sitl':
        actions.append(Node(
            package='airmouse_sim', executable='sim_maze_harness',
            name='sim_maze_harness', output='screen', parameters=common,
        ))

    return actions


def _launch_source(path):
    """Return a PythonLaunchDescriptionSource without importing it at module load."""
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    return PythonLaunchDescriptionSource(path)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'mode', default_value='sitl',
            description="Mission mode: 'hw' (real drone) or 'sitl' (full simulation)"),
        DeclareLaunchArgument(
            'use_slam', default_value='true',
            description='Launch slam_toolbox 2D SLAM (requires ros-<distro>-slam-toolbox)'),
        OpaqueFunction(function=launch_setup),
    ])
