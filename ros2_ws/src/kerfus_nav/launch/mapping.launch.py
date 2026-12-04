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
