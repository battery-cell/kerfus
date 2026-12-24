"""Launch SLAM mapping and autonomous frontier exploration for Kerfus.

Supports interchangeable Xbox 360 Kinect v1 and RPLIDAR A1M8 sensors:
  - ``sensor_type:=auto`` (default) auto-detects the plugged-in USB sensor in
    hardware mode (or reads ``cad_metadata.yaml`` in simulation).
  - When ``nav2_params_file`` or ``slam_params_file`` is left blank, the exact
    matching per-sensor config (``*_kinect.yaml`` or ``*_lidar.yaml``) is
    automatically selected!
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from kerfus_nav.gl_compat import gl_fallback_launch_actions
from kerfus_nav.sensor_detect import resolve_sensor_config_paths, resolve_sensor_type


def _setup_mapping(context, *args, **kwargs):
    pkg_share = get_package_share_directory('kerfus_nav')
    slam_share = get_package_share_directory('slam_toolbox')
    nav2_share = get_package_share_directory('nav2_bringup')
    rviz_config = os.path.join(pkg_share, 'rviz', 'kerfus_nav.rviz')

    use_sim_str = LaunchConfiguration('use_sim').perform(context).strip().lower()
    use_sim_bool = use_sim_str in ('true', '1', 'yes')
    req_sensor = LaunchConfiguration('sensor_type').perform(context)
    sensor_type = resolve_sensor_type(pkg_share, req_sensor, probe_usb=(not use_sim_bool))

    auto_nav2, auto_slam = resolve_sensor_config_paths(pkg_share, sensor_type)
    nav2_params = LaunchConfiguration('nav2_params_file').perform(context).strip() or auto_nav2
    slam_params = LaunchConfiguration('slam_params_file').perform(context).strip() or auto_slam

    use_sim = LaunchConfiguration('use_sim')
    use_lidar_odom = LaunchConfiguration('use_lidar_odom')
    lidar_odom_freq = LaunchConfiguration('lidar_odom_freq')
    kinect_flip_180 = LaunchConfiguration('kinect_flip_180')
    cad_file = LaunchConfiguration('cad_file')
    headless = LaunchConfiguration('headless')
    rviz = LaunchConfiguration('rviz')
    auto_explore = LaunchConfiguration('auto_explore')
    save_map_path = LaunchConfiguration('save_map_path')
    world = LaunchConfiguration('world')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')
    z_pose = LaunchConfiguration('z_pose')
    yaw_pose = LaunchConfiguration('yaw_pose')
    spawn_timeout = LaunchConfiguration('spawn_timeout')

    actions = []

    if use_sim_bool:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'sim.launch.py')),
                launch_arguments={
                    'world': world,
                    'headless': headless,
                    'cad_file': cad_file,
                    'sensor_type': sensor_type,
                    'x_pose': x_pose,
                    'y_pose': y_pose,
                    'z_pose': z_pose,
                    'yaw_pose': yaw_pose,
                    'spawn_timeout': spawn_timeout,
                }.items(),
            )
        )
    else:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'hardware.launch.py')),
                launch_arguments={
                    'cad_file': cad_file,
                    'sensor_type': sensor_type,
                    'kinect_flip_180': kinect_flip_180,
                    'use_lidar_odom': use_lidar_odom,
                    'lidar_odom_freq': lidar_odom_freq,
                }.items(),
            )
        )

    actions.append(
        TimerAction(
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
    )

    actions.append(
        TimerAction(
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
    )

    explorer_clearance = 0.30 if sensor_type == 'kinect' else 0.25
    initial_spin_speed = 0.32 if sensor_type == 'kinect' else 0.0
    actions.append(
        TimerAction(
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
                        'clearance_m': explorer_clearance,
                        'initial_spin_speed': initial_spin_speed,
                        'initial_spin_duration_sec': 21.0,
                    }],
                )
            ],
        )
    )

    actions.append(
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': ParameterValue(use_sim, value_type=bool)}],
            condition=IfCondition(rviz),
            output='screen',
        )
    )

    return actions


def generate_launch_description():
    """Build the SLAM mapping and autonomous exploration launch description."""
    pkg_share = get_package_share_directory('kerfus_nav')
    default_world = os.path.join(pkg_share, 'worlds', 'kerfus_arena.world')

    return LaunchDescription([
        *gl_fallback_launch_actions(),
        DeclareLaunchArgument('use_sim', default_value='true', description='Use Gazebo simulation (false for real RPi4)'),
        DeclareLaunchArgument('sensor_type', default_value='auto', description='Primary sensor: auto (USB detect on HW / CAD metadata in sim), kinect, or lidar'),
        DeclareLaunchArgument('kinect_flip_180', default_value='true', description='Rotate Kinect RGB & depth images 180° for upside-down sensor mounting (hardware mode)'),
        DeclareLaunchArgument('use_lidar_odom', default_value='true', description='Use rf2o_laser_odometry on /scan instead of wheel odometry (hardware mode)'),
        DeclareLaunchArgument('lidar_odom_freq', default_value='10.0', description='rf2o_laser_odometry update frequency in Hz (match /scan rate)'),
        DeclareLaunchArgument('cad_file', default_value='', description='Optional FreeCAD (.FCStd) or .step assembly to import before launching'),
        DeclareLaunchArgument('headless', default_value='false', description='Run Gazebo without GUI'),
        DeclareLaunchArgument('rviz', default_value='true', description='Launch RViz2 visualization'),
        DeclareLaunchArgument('auto_explore', default_value='true', description='Autonomously explore and map unknown areas'),
        DeclareLaunchArgument('save_map_path', default_value='', description='Optional map path prefix to auto-save when exploration finishes'),
        DeclareLaunchArgument('world', default_value=default_world, description='Gazebo world / SDF / 3D mesh file'),
        DeclareLaunchArgument('x_pose', default_value='0.0', description='Initial X spawn pose in Gazebo (m)'),
        DeclareLaunchArgument('y_pose', default_value='0.0', description='Initial Y spawn pose in Gazebo (m)'),
        DeclareLaunchArgument('z_pose', default_value='0.01', description='Initial Z spawn pose in Gazebo (m)'),
        DeclareLaunchArgument('yaw_pose', default_value='0.0', description='Initial yaw spawn pose in Gazebo (rad)'),
        DeclareLaunchArgument('spawn_timeout', default_value='300.0', description='Seconds to wait for Gazebo /spawn_entity'),
        DeclareLaunchArgument('nav2_params_file', default_value='', description='Optional Nav2 YAML override (blank = auto-select kinect or lidar profile)'),
        DeclareLaunchArgument('slam_params_file', default_value='', description='Optional slam_toolbox YAML override (blank = auto-select kinect or lidar profile)'),
        OpaqueFunction(function=_setup_mapping),
    ])
