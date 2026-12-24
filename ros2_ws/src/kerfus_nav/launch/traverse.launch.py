"""Launch localized navigation, autonomous patrol, and voice control on a saved map.

Supports interchangeable Xbox 360 Kinect v1 and RPLIDAR A1M8 sensors:
  - ``sensor_type:=auto`` (default) auto-detects the plugged-in USB sensor in
    hardware mode (or reads ``cad_metadata.yaml`` in simulation).
  - When ``nav2_params_file`` is left blank, automatically picks the matching
    ``nav2_params_kinect.yaml`` or ``nav2_params_lidar.yaml`` profile (correct
    footprint width and AMCL/costmap sensor range limits!).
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


def _setup_traverse(context, *args, **kwargs):
    pkg_share = get_package_share_directory('kerfus_nav')
    nav2_share = get_package_share_directory('nav2_bringup')
    rviz_config = os.path.join(pkg_share, 'rviz', 'kerfus_nav.rviz')

    use_sim_str = LaunchConfiguration('use_sim').perform(context).strip().lower()
    use_sim_bool = use_sim_str in ('true', '1', 'yes')
    req_sensor = LaunchConfiguration('sensor_type').perform(context)
    sensor_type = resolve_sensor_type(pkg_share, req_sensor, probe_usb=(not use_sim_bool))

    auto_nav2, _ = resolve_sensor_config_paths(pkg_share, sensor_type)
    nav2_params = LaunchConfiguration('nav2_params_file').perform(context).strip() or auto_nav2

    use_sim = LaunchConfiguration('use_sim')
    use_lidar_odom = LaunchConfiguration('use_lidar_odom')
    lidar_odom_freq = LaunchConfiguration('lidar_odom_freq')
    kinect_flip_180 = LaunchConfiguration('kinect_flip_180')
    cad_file = LaunchConfiguration('cad_file')
    headless = LaunchConfiguration('headless')
    rviz = LaunchConfiguration('rviz')
    map_yaml = LaunchConfiguration('map')
    zones_file = LaunchConfiguration('zones_file')
    auto_patrol = LaunchConfiguration('auto_patrol')
    loop_patrol = LaunchConfiguration('loop_patrol')
    waypoints_file = LaunchConfiguration('waypoints_file')
    waypoint_spacing = LaunchConfiguration('waypoint_spacing_m')
    voice_control = LaunchConfiguration('voice_control')
    voice_backend = LaunchConfiguration('voice_backend')
    vosk_model_path = LaunchConfiguration('vosk_model_path')
    whisper_model = LaunchConfiguration('whisper_model')
    wake_word = LaunchConfiguration('wake_word')
    enable_microphone = LaunchConfiguration('enable_microphone')
    enable_tts = LaunchConfiguration('enable_tts')
    map_editor = LaunchConfiguration('map_editor')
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
            period=4.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(nav2_share, 'launch', 'bringup_launch.py')
                    ),
                    launch_arguments={
                        'slam': 'False',
                        'map': map_yaml,
                        'use_sim_time': use_sim,
                        'params_file': nav2_params,
                        'autostart': 'true',
                    }.items(),
                )
            ],
        )
    )

    traverser_clearance = 0.55 if sensor_type == 'kinect' else 0.42
    actions.append(
        TimerAction(
            period=10.0,
            actions=[
                Node(
                    package='kerfus_nav',
                    executable='area_traverser',
                    name='area_traverser',
                    output='screen',
                    condition=IfCondition(auto_patrol),
                    parameters=[{
                        'use_sim_time': ParameterValue(use_sim, value_type=bool),
                        'waypoints_file': ParameterValue(waypoints_file, value_type=str),
                        'zones_file': ParameterValue(zones_file, value_type=str),
                        'map_file': ParameterValue(map_yaml, value_type=str),
                        'waypoint_spacing_m': ParameterValue(waypoint_spacing, value_type=float),
                        'clearance_m': traverser_clearance,
                        'loop_patrol': ParameterValue(loop_patrol, value_type=bool),
                    }],
                )
            ],
        )
    )

    actions.append(
        TimerAction(
            period=8.0,
            actions=[
                Node(
                    package='kerfus_nav',
                    executable='voice_navigator',
                    name='voice_navigator',
                    output='screen',
                    condition=IfCondition(voice_control),
                    parameters=[{
                        'use_sim_time': ParameterValue(use_sim, value_type=bool),
                        'zones_file': ParameterValue(zones_file, value_type=str),
                        'map_file': ParameterValue(map_yaml, value_type=str),
                        'voice_backend': ParameterValue(voice_backend, value_type=str),
                        'vosk_model_path': ParameterValue(vosk_model_path, value_type=str),
                        'whisper_model': ParameterValue(whisper_model, value_type=str),
                        'wake_word': ParameterValue(wake_word, value_type=str),
                        'enable_microphone': ParameterValue(enable_microphone, value_type=bool),
                        'enable_tts': ParameterValue(enable_tts, value_type=bool),
                    }],
                )
            ],
        )
    )

    actions.append(
        Node(
            package='kerfus_nav',
            executable='map_editor',
            name='map_editor',
            arguments=[map_yaml],
            condition=IfCondition(map_editor),
            output='screen',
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
    """Build the localized traversal and voice-navigation launch description."""
    pkg_share = get_package_share_directory('kerfus_nav')
    default_world = os.path.join(pkg_share, 'worlds', 'kerfus_arena.world')

    return LaunchDescription([
        *gl_fallback_launch_actions(),
        DeclareLaunchArgument('map', description='Full path to saved map .yaml file'),
        DeclareLaunchArgument('zones_file', default_value='', description='Optional semantic areas .zones.yaml (blank = auto-detect <map>.zones.yaml)'),
        DeclareLaunchArgument('use_sim', default_value='true', description='Use Gazebo simulation (false for real RPi4)'),
        DeclareLaunchArgument('sensor_type', default_value='auto', description='Primary sensor: auto (USB detect on HW / CAD metadata in sim), kinect, or lidar'),
        DeclareLaunchArgument('kinect_flip_180', default_value='true', description='Rotate Kinect RGB & depth images 180° for upside-down sensor mounting (hardware mode)'),
        DeclareLaunchArgument('use_lidar_odom', default_value='true', description='Use rf2o_laser_odometry on /scan instead of wheel odometry (hardware mode)'),
        DeclareLaunchArgument('lidar_odom_freq', default_value='10.0', description='rf2o_laser_odometry update frequency in Hz (match /scan rate)'),
        DeclareLaunchArgument('cad_file', default_value='', description='Optional FreeCAD (.FCStd) or .step assembly to import before launching'),
        DeclareLaunchArgument('headless', default_value='false', description='Run Gazebo without GUI'),
        DeclareLaunchArgument('rviz', default_value='true', description='Launch RViz2 visualization'),
        DeclareLaunchArgument('auto_patrol', default_value='true', description='Autonomously traverse the mapped area'),
        DeclareLaunchArgument('loop_patrol', default_value='true', description='Continuously loop the traversal tour'),
        DeclareLaunchArgument('waypoints_file', default_value='', description='Optional custom waypoints YAML (blank = auto coverage tour)'),
        DeclareLaunchArgument('waypoint_spacing_m', default_value='1.6', description='Spacing between auto-generated coverage waypoints (m)'),
        DeclareLaunchArgument('voice_control', default_value='true', description='Launch voice & semantic area navigator node'),
        DeclareLaunchArgument('voice_backend', default_value='auto', description='STT backend: auto, vosk, faster_whisper, whisper, google, sphinx, none'),
        DeclareLaunchArgument('vosk_model_path', default_value='', description='Optional path to unpacked Vosk model directory'),
        DeclareLaunchArgument('whisper_model', default_value='tiny.en', description='Whisper model size (tiny.en, base.en, small.en, ...)'),
        DeclareLaunchArgument('wake_word', default_value='', description='Optional wake word (e.g. kerfus) before spoken commands'),
        DeclareLaunchArgument('enable_microphone', default_value='true', description='Enable live microphone voice recognition'),
        DeclareLaunchArgument('enable_tts', default_value='true', description='Enable spoken confirmation feedback'),
        DeclareLaunchArgument('map_editor', default_value='false', description='Also launch the interactive PyQt5 semantic map editor'),
        DeclareLaunchArgument('world', default_value=default_world, description='Gazebo world / SDF / 3D mesh file'),
        DeclareLaunchArgument('x_pose', default_value='0.0', description='Initial X spawn pose in Gazebo (m)'),
        DeclareLaunchArgument('y_pose', default_value='0.0', description='Initial Y spawn pose in Gazebo (m)'),
        DeclareLaunchArgument('z_pose', default_value='0.01', description='Initial Z spawn pose in Gazebo (m)'),
        DeclareLaunchArgument('yaw_pose', default_value='0.0', description='Initial yaw spawn pose in Gazebo (rad)'),
        DeclareLaunchArgument('spawn_timeout', default_value='300.0', description='Seconds to wait for Gazebo /spawn_entity'),
        DeclareLaunchArgument('nav2_params_file', default_value='', description='Optional Nav2 YAML override (blank = auto-select kinect or lidar profile)'),
        OpaqueFunction(function=_setup_traverse),
    ])
