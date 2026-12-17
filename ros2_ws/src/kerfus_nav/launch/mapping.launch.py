"""Launch SLAM mapping and autonomous frontier exploration for Kerfus.

How this script works:
  Orchestrates the robot base, ``slam_toolbox`` online mapping, Nav2 path
  planning, optional ``frontier_explorer`` autonomy, and RViz2 in a staged
  startup sequence:
    - t = 0.0 s: Robot base — switches between Gazebo (``sim.launch.py`` when
      ``use_sim:=true``) and real RPi4 drivers (``hardware.launch.py`` when
      ``use_sim:=false``) — plus RViz2 if ``rviz:=true``.
    - t = 3.0 s: ``slam_toolbox`` (waits for ``odom -> base_footprint -> laser_frame``
      TFs and ``/scan`` to become active).
    - t = 5.0 s: Nav2 navigation stack (waits for SLAM to start publishing
      ``/map`` and the ``map -> odom`` transform).
    - t = 9.0 s: ``frontier_explorer`` (waits for Nav2 lifecycle nodes and
      action servers to finish activating before sending exploration goals).

  In hardware mode (``use_sim:=false``), ``use_lidar_odom`` and
  ``lidar_odom_freq`` are forwarded to ``hardware.launch.py`` to choose between
  ``rf2o_laser_odometry`` (laser scan matching) and wheel odometry.

Launch arguments:
  use_sim           Use Gazebo simulation (``true``) or real RPi4 hardware (``false``).
  use_lidar_odom    Use ``rf2o_laser_odometry`` on ``/scan`` in hardware mode (default: ``true``).
  lidar_odom_freq   ``rf2o_laser_odometry`` update rate in Hz (default: ``10.0``).
  cad_file          Optional .FCStd or .step assembly to import before launching.
  headless          Run Gazebo without GUI (default: ``false``).
  rviz              Launch RViz2 visualization (default: ``true``).
  auto_explore      Run ``frontier_explorer`` to map unknown space automatically (default: ``true``).
  save_map_path     Optional file prefix to auto-save the map when exploration completes.
  world             Gazebo world file path (simulation mode).
  nav2_params_file  Nav2 parameters YAML path.
  slam_params_file  ``slam_toolbox`` parameters YAML path.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from kerfus_nav.gl_compat import gl_fallback_launch_actions


def generate_launch_description():
    """Build the SLAM mapping and autonomous exploration launch description."""
    # --- Package Paths and Launch Configurations ---
    pkg_share = get_package_share_directory('kerfus_nav')
    slam_share = get_package_share_directory('slam_toolbox')
    nav2_share = get_package_share_directory('nav2_bringup')

    default_world = os.path.join(pkg_share, 'worlds', 'kerfus_arena.world')
    default_nav2_params = os.path.join(pkg_share, 'config', 'nav2_params.yaml')
    default_slam_params = os.path.join(pkg_share, 'config', 'mapper_params_online_async.yaml')
    rviz_config = os.path.join(pkg_share, 'rviz', 'kerfus_nav.rviz')

    use_sim = LaunchConfiguration('use_sim')
    use_lidar_odom = LaunchConfiguration('use_lidar_odom')
    lidar_odom_freq = LaunchConfiguration('lidar_odom_freq')
    cad_file = LaunchConfiguration('cad_file')
    headless = LaunchConfiguration('headless')
    rviz = LaunchConfiguration('rviz')
    auto_explore = LaunchConfiguration('auto_explore')
    save_map_path = LaunchConfiguration('save_map_path')
    world = LaunchConfiguration('world')
    nav2_params = LaunchConfiguration('nav2_params_file')
    slam_params = LaunchConfiguration('slam_params_file')

    # --- Robot Base (Simulation vs. Hardware) ---
    # Exactly one of sim_launch or hw_launch runs based on use_sim.
    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'sim.launch.py')),
        condition=IfCondition(use_sim),
        launch_arguments={
            'world': world,
            'headless': headless,
            'cad_file': cad_file,
        }.items(),
    )

    hw_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'hardware.launch.py')),
        condition=UnlessCondition(use_sim),
        launch_arguments={
            'cad_file': cad_file,
            'use_lidar_odom': use_lidar_odom,
            'lidar_odom_freq': lidar_odom_freq,
        }.items(),
    )

    # --- Staged SLAM, Nav2, and Autonomous Exploration ---
    # Wait 3.0 s so simulation/hardware publishes TFs and /scan before SLAM starts.
    slam_launch = TimerAction(
        period=3.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(slam_share, 'launch', 'online_async_launch.py')
                ),
                launch_arguments={
                    'slam_params_file': slam_params,
                    'use_sim_time': use_sim,
                }.items(),
            )
        ],
    )

    # Wait 5.0 s so slam_toolbox is publishing /map and map->odom before Nav2 starts.
    nav2_launch = TimerAction(
        period=5.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav2_share, 'launch', 'navigation_launch.py')
                ),
                launch_arguments={
                    'params_file': nav2_params,
                    'use_sim_time': use_sim,
                    'autostart': 'true',
                }.items(),
            )
        ],
    )

    # Wait 9.0 s so Nav2 lifecycle nodes and action servers are active before
    # frontier_explorer begins sending NavigateToPose goals.
    explorer_node = TimerAction(
        period=9.0,
        actions=[
            Node(
                package='kerfus_nav',
                executable='frontier_explorer',
                name='frontier_explorer',
                output='screen',
                condition=IfCondition(auto_explore),
                parameters=[{
                    'use_sim_time': ParameterValue(use_sim, value_type=bool),
                    'auto_save_map_path': ParameterValue(save_map_path, value_type=str),
                }],
            )
        ],
    )

    # --- Visualization ---
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': ParameterValue(use_sim, value_type=bool)}],
        condition=IfCondition(rviz),
        output='screen',
    )

    # --- Launch Arguments and Action List ---
    return LaunchDescription([
        *gl_fallback_launch_actions(),
        DeclareLaunchArgument('use_sim', default_value='true', description='Use Gazebo simulation (false for real RPi4)'),
        DeclareLaunchArgument('use_lidar_odom', default_value='true', description='Use rf2o_laser_odometry on /scan instead of wheel odometry (hardware mode)'),
        DeclareLaunchArgument('lidar_odom_freq', default_value='10.0', description='rf2o_laser_odometry update frequency in Hz (match /scan rate)'),
        DeclareLaunchArgument('cad_file', default_value='', description='Optional FreeCAD (.FCStd) or .step assembly to import before launching'),
        DeclareLaunchArgument('headless', default_value='false', description='Run Gazebo without GUI'),
        DeclareLaunchArgument('rviz', default_value='true', description='Launch RViz2 visualization'),
        DeclareLaunchArgument('auto_explore', default_value='true', description='Autonomously explore and map unknown areas'),
        DeclareLaunchArgument('save_map_path', default_value='', description='Optional map path prefix to auto-save when exploration finishes'),
        DeclareLaunchArgument('world', default_value=default_world, description='Gazebo world file'),
        DeclareLaunchArgument('nav2_params_file', default_value=default_nav2_params, description='Nav2 parameters YAML'),
        DeclareLaunchArgument('slam_params_file', default_value=default_slam_params, description='slam_toolbox parameters YAML'),
        sim_launch,
        hw_launch,
        slam_launch,
        nav2_launch,
        explorer_node,
        rviz_node,
    ])
