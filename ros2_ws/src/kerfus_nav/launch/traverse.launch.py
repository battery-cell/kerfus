"""Launch localized navigation, autonomous patrol, and voice control on a saved map.

How this script works:
  Loads an existing 2D occupancy map (required ``map`` argument) and brings up
  the robot base, Nav2 localization/navigation, optional voice-controlled room
  navigation, autonomous area patrol, and optional GUIs in a staged sequence:
    - t = 0.0 s: Robot base — switches between Gazebo (``sim.launch.py`` when
      ``use_sim:=true``) and real RPi4 drivers (``hardware.launch.py`` when
      ``use_sim:=false``) — plus ``map_editor`` (if enabled) and RViz2.
    - t = 4.0 s: Nav2 ``bringup_launch.py`` with ``slam:=False`` (AMCL
      localization + map server + planners/controllers), waiting for robot TFs
      and ``/scan`` to come online.
    - t = 8.0 s: ``voice_navigator`` (if ``voice_control:=true``), waiting for
      Nav2 action servers and costmaps to finish activating.
    - t = 10.0 s: ``area_traverser`` (if ``auto_patrol:=true``), starting last
      so AMCL, Nav2, and voice control are ready before patrol waypoints begin.

  In hardware mode (``use_sim:=false``), ``use_lidar_odom`` and
  ``lidar_odom_freq`` are forwarded to ``hardware.launch.py`` to choose between
  ``rf2o_laser_odometry`` and wheel odometry.

Launch arguments:
  map                 (Required) Full path to the saved map ``.yaml`` file.
  zones_file          Optional semantic zones ``.zones.yaml`` (blank auto-detects ``<map>.zones.yaml``).
  use_sim             Use Gazebo simulation (``true``) or real RPi4 hardware (``false``).
  use_lidar_odom      Use ``rf2o_laser_odometry`` on ``/scan`` in hardware mode (default: ``true``).
  lidar_odom_freq     ``rf2o_laser_odometry`` update rate in Hz (default: ``10.0``).
  cad_file            Optional .FCStd or .step assembly to import before launching.
  headless            Run Gazebo without GUI (default: ``false``).
  rviz                Launch RViz2 visualization (default: ``true``).
  auto_patrol         Autonomously traverse coverage/custom waypoints (default: ``true``).
  loop_patrol         Continuously loop the traversal tour (default: ``true``).
  waypoints_file      Optional custom waypoints YAML (blank generates an auto coverage tour).
  waypoint_spacing_m  Spacing between auto-generated coverage waypoints in meters (default: ``1.6``).
  voice_control       Launch ``voice_navigator`` for spoken/semantic room goals (default: ``true``).
  voice_backend       Speech-to-text backend (``auto``, ``vosk``, ``faster_whisper``, ``whisper``, ``google``, ``sphinx``, ``none``).
  vosk_model_path     Optional path to an unpacked Vosk model directory.
  whisper_model       Whisper model size (default: ``tiny.en``).
  wake_word           Optional wake word required before spoken commands.
  enable_microphone   Enable live microphone capture (default: ``true``).
  enable_tts          Enable spoken confirmation feedback (default: ``true``).
  map_editor          Also launch the interactive PyQt5 semantic map editor (default: ``false``).
  world               Gazebo world file path (simulation mode).
  nav2_params_file    Nav2 parameters YAML path.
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
    """Build the localized traversal and voice-navigation launch description."""
    # --- Package Paths and Launch Configurations ---
    pkg_share = get_package_share_directory('kerfus_nav')
    nav2_share = get_package_share_directory('nav2_bringup')

    default_world = os.path.join(pkg_share, 'worlds', 'kerfus_arena.world')
    default_nav2_params = os.path.join(pkg_share, 'config', 'nav2_params.yaml')
    rviz_config = os.path.join(pkg_share, 'rviz', 'kerfus_nav.rviz')

    use_sim = LaunchConfiguration('use_sim')
    use_lidar_odom = LaunchConfiguration('use_lidar_odom')
    lidar_odom_freq = LaunchConfiguration('lidar_odom_freq')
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
    nav2_params = LaunchConfiguration('nav2_params_file')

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

    # --- Staged Nav2 Localization, Voice Control, and Patrol ---
    # Wait 4.0 s so Gazebo/hardware TFs and /scan are ready before AMCL & Nav2 start.
    nav2_bringup = TimerAction(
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

    # Wait 10.0 s so Nav2, AMCL, and voice_navigator are fully active before patrol begins.
    traverser_node = TimerAction(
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
                    'loop_patrol': ParameterValue(loop_patrol, value_type=bool),
                }],
            )
        ],
    )

    # Wait 8.0 s so Nav2 action servers are available when voice_navigator starts listening.
    voice_nav_node = TimerAction(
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

    # --- Optional GUIs (Map Editor and RViz2) ---
    map_editor_node = Node(
        package='kerfus_nav',
        executable='map_editor',
        name='map_editor',
        arguments=[map_yaml],
        condition=IfCondition(map_editor),
        output='screen',
    )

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
        DeclareLaunchArgument('map', description='Full path to saved map .yaml file'),
        DeclareLaunchArgument('zones_file', default_value='', description='Optional semantic areas .zones.yaml (blank = auto-detect <map>.zones.yaml)'),
        DeclareLaunchArgument('use_sim', default_value='true', description='Use Gazebo simulation (false for real RPi4)'),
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
        DeclareLaunchArgument('world', default_value=default_world, description='Gazebo world file'),
        DeclareLaunchArgument('nav2_params_file', default_value=default_nav2_params, description='Nav2 parameters YAML'),
        sim_launch,
        hw_launch,
        nav2_bringup,
        traverser_node,
        voice_nav_node,
        map_editor_node,
        rviz_node,
    ])
