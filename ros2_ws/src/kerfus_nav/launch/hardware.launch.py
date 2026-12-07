"""Launch Kerfus hardware drivers on the real robot (Raspberry Pi 4).

How this script works:
  1. Optionally runs ``import_assembly()`` if ``cad_file`` is specified, then
     loads measured wheel radius and wheel separation from
     ``config/cad_metadata.yaml`` for accurate differential-drive kinematics.
  2. Starts ``robot_state_publisher`` with ``use_sim:=false`` (real URDF TFs,
     no Gazebo plugins, wall-clock time).
  3. Starts ``serial_diff_drive`` (serial bridge to the motor microcontroller)
     and, if ``launch_lidar:=true``, the ``rplidar_ros`` 2D laser driver.
  4. Handles odometry ownership via ``use_lidar_odom``:
     - When ``true`` (default): ``rf2o_laser_odometry`` starts after a 2.0 s
       delay (giving the RPLIDAR time to spin up and publish ``/scan``) and
       publishes ``/odom`` + the ``odom -> base_footprint`` TF. Meanwhile,
       ``serial_diff_drive`` disables its own odometry/TF publishing to avoid
       conflicting TF broadcasters.
     - When ``false``: ``serial_diff_drive`` publishes wheel odometry and the
       ``odom -> base_footprint`` TF directly.

Launch arguments:
  cad_file         Optional .FCStd or .step assembly to import before launching.
  serial_port      Motor MCU serial device (default: ``/dev/ttyACM0``).
  baud_rate        Motor MCU serial baud rate (default: ``115200``).
  dry_run          Run motor driver open-loop without a physical MCU (default: ``false``).
  launch_lidar     Start the ``rplidar_ros`` driver node (default: ``true``).
  lidar_port       RPLIDAR USB serial device (default: ``/dev/ttyUSB0``).
  lidar_baudrate   RPLIDAR baud rate: 115200 for A1/A2, 256000 for A3/S1.
  use_lidar_odom   Use ``rf2o_laser_odometry`` on ``/scan`` instead of wheel odom (default: ``true``).
  lidar_odom_freq  ``rf2o_laser_odometry`` update rate in Hz (default: ``10.0``).
"""

import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# --- Hardware Node Setup (Evaluated at Launch Time) ---


def _setup_hardware_nodes(context, *args, **kwargs):
    """Resolve runtime arguments, read CAD wheel metadata, and build hardware nodes.

    Implemented as an ``OpaqueFunction`` so CAD import runs first, updated wheel
    dimensions can be loaded from ``config/cad_metadata.yaml``, and
    ``use_lidar_odom`` can toggle odometry ownership between ``rf2o`` and
    ``serial_diff_drive``.
    """
    # --- Optional Pre-Launch CAD Import & Wheel Metadata ---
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

    # --- Robot Description & TF Publisher ---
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

    # --- Motor Controller & LiDAR Drivers ---
    use_lidar_odom = (
        LaunchConfiguration('use_lidar_odom').perform(context).strip().lower()
        in ('true', '1', 'yes')
    )
    lidar_odom_freq = float(LaunchConfiguration('lidar_odom_freq').perform(context))

    # When use_lidar_odom is True, rf2o owns /odom and the odom->base_footprint TF,
    # so serial_diff_drive disables publish_odom and publish_tf to prevent duplicate TFs.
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

    # --- Optional Laser-Scan Odometry (rf2o) ---
    if use_lidar_odom:
        # Delay 2.0 s so rplidar_node opens USB serial and begins publishing /scan
        # before rf2o_laser_odometry subscribes and initializes scan matching.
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


# --- Launch Description ---


def generate_launch_description():
    """Declare hardware launch arguments and register ``_setup_hardware_nodes``."""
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
