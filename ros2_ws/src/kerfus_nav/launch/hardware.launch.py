"""Launch Kerfus hardware drivers on the real robot (Raspberry Pi 4).

How this script works:
  1. Optionally runs ``import_assembly()`` if ``cad_file`` is specified, then
     loads measured wheel radius, wheel separation, and ``sensor_type`` from
     ``config/cad_metadata.yaml``.
  2. Starts ``robot_state_publisher`` with ``use_sim:=false`` (real URDF TFs,
     no Gazebo plugins, wall-clock time).
  3. Starts ``serial_diff_drive`` (USB serial bridge to the ESP32 FreeRTOS
     motor controller).
  4. Starts the primary range sensor based on ``sensor_type`` (``auto`` reads
     ``cad_metadata.yaml``, defaulting to ``kinect``):
     - **``kinect`` (Default — Xbox 360 Kinect v1):** Launches
       ``kerfus_nav/kinect_driver`` (``libfreenect_sync`` -> ``/camera/depth/image_raw``
       + optional ``/camera/image_raw``) and ``depthimage_to_laserscan``
       (projecting depth to ``/scan`` in ``camera_depth_frame``). Set
       ``kinect_use_builtin_scan:=true`` to use the driver's built-in NumPy
       projection if ``ros-humble-depthimage-to-laserscan`` is not installed.
     - **``lidar`` (Legacy RPLIDAR):** Launches ``rplidar_ros`` publishing
       ``/scan`` in ``laser_frame``.
  5. Handles odometry ownership via ``use_lidar_odom``:
     - When ``true`` (default): ``rf2o_laser_odometry`` starts after a 2.5 s
       delay and publishes ``/odom`` + ``odom -> base_footprint`` TF from
       ``/scan`` while ``serial_diff_drive`` disables duplicate TF publishing.
     - When ``false``: ``serial_diff_drive`` publishes wheel/encoder odometry
       and the ``odom -> base_footprint`` TF directly.

Launch arguments:
  cad_file                 Optional .FCStd or .step assembly to import before launching.
  sensor_type              Primary sensor: ``auto`` (CAD metadata), ``kinect``, or ``lidar``.
  serial_port              Motor MCU serial device (default: ``/dev/kerfus_mcu``).
  baud_rate                Motor MCU serial baud rate (default: ``115200``).
  dry_run                  Run motor driver open-loop without a physical MCU (default: ``false``).
  launch_kinect            Start Xbox 360 Kinect driver + depth-to-scan pipeline (default: ``true``).
  kinect_backend           Kinect backend: ``auto``, ``freenect_sync``, or ``python_freenect``.
  kinect_fps               Kinect capture rate in Hz (default: ``15.0``).
  kinect_publish_rgb       Also publish 640x480 RGB on ``/camera/image_raw`` (default: ``true``).
  kinect_use_builtin_scan  Use kinect_driver's built-in NumPy ``/scan`` publisher instead of
                           ``depthimage_to_laserscan`` (default: ``false``).
  scan_height              Depth image rows projected into ``/scan`` (default: ``20``).
  range_min                Minimum valid Kinect range in meters (default: ``0.45``).
  range_max                Maximum valid Kinect range in meters (default: ``4.5``).
  launch_lidar             (Legacy lidar mode) Start ``rplidar_ros`` (default: ``true``).
  lidar_port               (Legacy lidar mode) RPLIDAR USB port (default: ``/dev/ttyUSB0``).
  lidar_baudrate           (Legacy lidar mode) RPLIDAR baud rate (default: ``115200``).
  use_lidar_odom           Use ``rf2o_laser_odometry`` on ``/scan`` (default: ``true``).
  lidar_odom_freq          ``rf2o_laser_odometry`` update rate in Hz (default: ``10.0``).
"""

import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, TimerAction
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from kerfus_nav.sensor_detect import resolve_sensor_type


def _as_bool(value: str) -> bool:
    return (value or '').strip().lower() in ('true', '1', 'yes', 'on')


def _setup_hardware_nodes(context, *args, **kwargs):
    """Resolve runtime arguments, read CAD metadata, and build hardware driver nodes."""
    pkg_share = get_package_share_directory('kerfus_nav')
    cad_file = LaunchConfiguration('cad_file').perform(context).strip()
    if cad_file:
        from kerfus_nav.import_cad import import_assembly
        import_assembly(cad_file)

    wheel_radius = 0.0385
    wheel_separation = 0.164
    meta_path = os.path.join(pkg_share, 'config', 'cad_metadata.yaml')
    if os.path.isfile(meta_path):
        try:
            with open(meta_path, 'r', encoding='utf-8') as f:
                meta = yaml.safe_load(f) or {}
            wheel_radius = float(meta.get('wheels', {}).get('radius_m', wheel_radius))
            wheel_separation = float(meta.get('wheels', {}).get('separation_m', wheel_separation))
        except Exception:
            pass

    req_sensor = LaunchConfiguration('sensor_type').perform(context).strip().lower()
    sensor_type = resolve_sensor_type(pkg_share, req_sensor, probe_usb=True)

    # --- Robot Description & TF Publisher ---
    flip_180 = _as_bool(LaunchConfiguration('kinect_flip_180').perform(context))
    xacro_file = os.path.join(pkg_share, 'urdf', 'kerfus.urdf.xacro')
    robot_description = ParameterValue(
        Command([
            'xacro ', xacro_file,
            ' use_sim:=false sensor_type:=', sensor_type,
            ' kinect_upside_down:=', 'true' if flip_180 else 'false',
        ]),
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

    # --- Motor Controller Bridge ---
    use_lidar_odom = _as_bool(LaunchConfiguration('use_lidar_odom').perform(context))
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

    nodes = [
        LogInfo(msg=f'[kerfus_nav] Active hardware sensor: {sensor_type} (requested: {req_sensor or "auto"})'),
        robot_state_publisher,
        diff_drive_node,
    ]

    # --- Primary Range Sensor: Xbox 360 Kinect v1 (default) OR Legacy RPLIDAR ---
    if sensor_type == 'kinect':
        launch_kinect = _as_bool(LaunchConfiguration('launch_kinect').perform(context))
        if launch_kinect:
            kinect_fps = float(LaunchConfiguration('kinect_fps').perform(context))
            publish_rgb = _as_bool(LaunchConfiguration('kinect_publish_rgb').perform(context))
            use_builtin_scan = _as_bool(
                LaunchConfiguration('kinect_use_builtin_scan').perform(context)
            )
            scan_height = int(LaunchConfiguration('scan_height').perform(context))
            range_min = float(LaunchConfiguration('range_min').perform(context))
            range_max = float(LaunchConfiguration('range_max').perform(context))

            kinect_node = Node(
                package='kerfus_nav',
                executable='kinect_driver',
                name='kinect_driver',
                output='screen',
                parameters=[{
                    'backend': ParameterValue(LaunchConfiguration('kinect_backend'), value_type=str),
                    'frame_rate_hz': kinect_fps,
                    'flip_180': flip_180,
                    'publish_rgb': publish_rgb,
                    'publish_scan': use_builtin_scan,
                    'scan_height': scan_height,
                    'range_min': range_min,
                    'range_max': range_max,
                    'depth_frame_id': 'camera_depth_optical_frame',
                    'rgb_frame_id': 'camera_rgb_optical_frame',
                    'scan_frame_id': 'camera_depth_frame',
                    'use_sim_time': False,
                }],
            )
            nodes.append(kinect_node)

            if not use_builtin_scan:
                depth_to_scan_node = Node(
                    package='depthimage_to_laserscan',
                    executable='depthimage_to_laserscan_node',
                    name='depthimage_to_laserscan',
                    output='screen',
                    parameters=[{
                        'scan_height': scan_height,
                        'scan_time': 1.0 / max(1.0, kinect_fps),
                        'range_min': range_min,
                        'range_max': range_max,
                        'output_frame': 'camera_depth_frame',
                        'use_sim_time': False,
                    }],
                    remappings=[
                        ('depth', '/camera/depth/image_raw'),
                        ('depth_camera_info', '/camera/depth/camera_info'),
                        ('scan', '/scan'),
                    ],
                )
                nodes.append(depth_to_scan_node)
    else:
        launch_lidar = _as_bool(LaunchConfiguration('launch_lidar').perform(context))
        if launch_lidar:
            rplidar_node = Node(
                package='rplidar_ros',
                executable='rplidar_composition',
                name='rplidar_node',
                output='screen',
                parameters=[{
                    'serial_port': ParameterValue(LaunchConfiguration('lidar_port'), value_type=str),
                    'serial_baudrate': ParameterValue(LaunchConfiguration('lidar_baudrate'), value_type=int),
                    'frame_id': 'laser_frame',
                    'inverted': False,
                    'angle_compensate': True,
                }],
            )
            nodes.append(rplidar_node)

    # --- Optional Scan-Matching Odometry (rf2o on /scan) ---
    if use_lidar_odom:
        rf2o_node = TimerAction(
            period=2.5,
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
    """Declare hardware launch arguments and register ``_setup_hardware_nodes``."""
    return LaunchDescription([
        DeclareLaunchArgument('cad_file', default_value='', description='Optional FreeCAD (.FCStd) or .step assembly to import before launching'),
        DeclareLaunchArgument('sensor_type', default_value='auto', description='Primary sensor: auto (from CAD metadata), kinect, or lidar'),
        DeclareLaunchArgument('serial_port', default_value='/dev/kerfus_mcu', description='Motor MCU serial port (e.g. /dev/kerfus_mcu or /dev/ttyUSB0)'),
        DeclareLaunchArgument('baud_rate', default_value='115200', description='Motor MCU serial baud rate'),
        DeclareLaunchArgument('dry_run', default_value='false', description='Run open-loop without MCU'),
        DeclareLaunchArgument('launch_kinect', default_value='true', description='Launch Xbox 360 Kinect driver + depth-to-scan pipeline'),
        DeclareLaunchArgument('kinect_backend', default_value='auto', description='Kinect capture backend: auto, freenect_sync, or python_freenect'),
        DeclareLaunchArgument('kinect_fps', default_value='15.0', description='Xbox 360 Kinect frame rate in Hz'),
        DeclareLaunchArgument('kinect_flip_180', default_value='true', description='Rotate Kinect RGB & depth images 180° for upside-down sensor mounting'),
        DeclareLaunchArgument('kinect_publish_rgb', default_value='true', description='Publish 640x480 RGB camera images on /camera/image_raw'),
        DeclareLaunchArgument('kinect_use_builtin_scan', default_value='false', description='Publish /scan directly from kinect_driver instead of depthimage_to_laserscan'),
        DeclareLaunchArgument('scan_height', default_value='20', description='Depth image rows projected into /scan for Kinect mode'),
        DeclareLaunchArgument('range_min', default_value='0.45', description='Minimum valid Kinect depth/scan range (m)'),
        DeclareLaunchArgument('range_max', default_value='4.5', description='Maximum valid Kinect depth/scan range (m)'),
        DeclareLaunchArgument('launch_lidar', default_value='true', description='(Legacy lidar mode) Launch rplidar_ros node'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/kerfus_lidar', description='(RPLIDAR mode) RPLIDAR USB port (e.g. /dev/kerfus_lidar or /dev/ttyUSB0)'),
        DeclareLaunchArgument('lidar_baudrate', default_value='115200', description='(Legacy lidar mode) RPLIDAR baud rate'),
        DeclareLaunchArgument('use_lidar_odom', default_value='true', description='Use rf2o_laser_odometry on /scan instead of wheel odometry'),
        DeclareLaunchArgument('lidar_odom_freq', default_value='10.0', description='rf2o_laser_odometry update frequency in Hz (match /scan rate)'),
        OpaqueFunction(function=_setup_hardware_nodes),
    ])
