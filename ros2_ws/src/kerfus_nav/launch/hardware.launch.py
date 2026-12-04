import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _setup_hardware_nodes(context, *args, **kwargs):
    pkg_share = get_package_share_directory('kerfus_nav')
    cad_file = LaunchConfiguration('cad_file').perform(context).strip()
    if cad_file:
        from kerfus_nav.import_cad import import_assembly
        import_assembly(cad_file)

    wheel_radius = 0.022
    wheel_separation = 0.300
    meta_path = os.path.join(pkg_share, 'config', 'cad_metadata.yaml')
    if os.path.isfile(meta_path):
        try:
            with open(meta_path, 'r', encoding='utf-8') as f:
                meta = yaml.safe_load(f) or {}
            wheel_radius = float(meta.get('wheels', {}).get('radius_m', wheel_radius))
            wheel_separation = float(meta.get('wheels', {}).get('separation_m', wheel_separation))
        except Exception:
            pass

    xacro_file = os.path.join(pkg_share, 'urdf', 'kerfus.urdf.xacro')
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' use_sim:=false']),
        value_type=str,
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': False,
        }],
    )

    use_lidar_odom = (
        LaunchConfiguration('use_lidar_odom').perform(context).strip().lower()
        in ('true', '1', 'yes')
    )
    lidar_odom_freq = float(LaunchConfiguration('lidar_odom_freq').perform(context))

    diff_drive_node = Node(
        package='kerfus_nav',
        executable='serial_diff_drive',
        name='serial_diff_drive',
        output='screen',
        parameters=[{
            'serial_port': ParameterValue(LaunchConfiguration('serial_port'), value_type=str),
            'baud_rate': ParameterValue(LaunchConfiguration('baud_rate'), value_type=int),
            'wheel_radius': wheel_radius,
            'wheel_separation': wheel_separation,
            'dry_run': ParameterValue(LaunchConfiguration('dry_run'), value_type=bool),
            'publish_odom': not use_lidar_odom,
            'publish_tf': not use_lidar_odom,
            'use_sim_time': False,
        }],
    )

    rplidar_node = Node(
        package='rplidar_ros',
        executable='rplidar_composition',
        name='rplidar_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('launch_lidar')),
        parameters=[{
            'serial_port': ParameterValue(LaunchConfiguration('lidar_port'), value_type=str),
            'serial_baudrate': ParameterValue(LaunchConfiguration('lidar_baudrate'), value_type=int),
            'frame_id': 'laser_frame',
            'inverted': False,
            'angle_compensate': True,
        }],
    )

    nodes = [robot_state_publisher, diff_drive_node, rplidar_node]

    if use_lidar_odom:
        rf2o_node = TimerAction(
            period=2.0,
            actions=[
                Node(
                    package='rf2o_laser_odometry',
                    executable='rf2o_laser_odometry_node',
                    name='rf2o_laser_odometry',
                    output='screen',
                    parameters=[{
                        'laser_scan_topic': '/scan',
                        'odom_topic': '/odom',
                        'publish_tf': True,
                        'base_frame_id': 'base_footprint',
                        'odom_frame_id': 'odom',
                        'init_pose_from_topic': '',
                        'freq': lidar_odom_freq,
                        'use_sim_time': False,
                    }],
                )
            ],
        )
        nodes.append(rf2o_node)

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('cad_file', default_value='', description='Optional FreeCAD (.FCStd) or .step assembly to import before launching'),
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyACM0', description='Motor MCU serial port'),
        DeclareLaunchArgument('baud_rate', default_value='115200', description='Motor MCU baud rate'),
        DeclareLaunchArgument('dry_run', default_value='false', description='Run open-loop without MCU'),
        DeclareLaunchArgument('launch_lidar', default_value='true', description='Launch rplidar_ros node'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0', description='RPLIDAR USB port'),
        DeclareLaunchArgument('lidar_baudrate', default_value='115200', description='RPLIDAR baud rate (115200 A1/A2, 256000 A3/S1)'),
        DeclareLaunchArgument('use_lidar_odom', default_value='true', description='Use rf2o_laser_odometry on /scan instead of wheel odometry'),
        DeclareLaunchArgument('lidar_odom_freq', default_value='10.0', description='rf2o_laser_odometry update frequency in Hz (match /scan rate)'),
        OpaqueFunction(function=_setup_hardware_nodes),
    ])
