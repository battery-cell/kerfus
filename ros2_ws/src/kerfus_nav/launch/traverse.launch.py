import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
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

    return LaunchDescription([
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
