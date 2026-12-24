"""Launch Kerfus inside Gazebo Classic simulation.

How this script works:
  1. If ``cad_file`` is provided, imports the CAD assembly first (via
     ``OpaqueFunction``) so STL meshes, ``urdf/cad_geometry.xacro``, and
     ``config/cad_metadata.yaml`` are updated before xacro expands the model.
  2. Prepares the selected ``world`` via :func:`kerfus_nav.world_loader.prepare_gazebo_world`:
     discovers local ``models/`` and ``media/`` folders next to custom worlds,
     supplies offline fallback ``sun`` / ``ground_plane`` models, disables dead
     online Gazebo Classic model DB lookups (unless ``allow_online_models:=true``),
     and normalizes Ignition/Gazebo Sim SDF (version > 1.7, ``physics type="ignored"``,
     ``gz-sim-*`` plugins), standalone model SDFs, or raw 3D meshes (``.dae``,
     ``.stl``, ``.obj``) so ``gzserver`` always exposes ``/spawn_entity``.
  3. Resolves ``sensor_type`` (``auto`` reads ``config/cad_metadata.yaml``,
     defaulting to ``kinect`` for the Xbox 360 Kinect build; pass
     ``sensor_type:=lidar`` for legacy RPLIDAR assemblies).
  4. Starts Gazebo physics (``gzserver``) and, unless ``headless:=true``, the
     Gazebo GUI (``gzclient``).
  5. Runs ``robot_state_publisher`` with ``use_sim:=true`` and spawns Kerfus
     via ``spawn_entity.py`` with a generous ``spawn_timeout`` (default 300 s)
     and ``-unpause`` so large custom/city worlds finish loading before spawn.
  6. When ``sensor_type`` resolves to ``kinect``, launches
     ``depthimage_to_laserscan`` to project ``/camera/depth/image_raw`` into
     ``/scan`` in ``camera_depth_frame`` for ``slam_toolbox`` and Nav2.

Launch arguments:
  cad_file             Optional .FCStd or .step assembly to import before spawning.
  sensor_type          Primary range sensor: ``auto`` (from CAD metadata), ``kinect``, or ``lidar``.
  scan_height          Pixel rows extracted by ``depthimage_to_laserscan`` (default: ``20``).
  range_min            Minimum valid depth/scan range in meters (default: ``0.45``).
  range_max            Maximum valid depth/scan range in meters (default: ``4.5``).
  world                Path to the Gazebo ``.world`` / ``.sdf`` / 3D mesh file (default: ``kerfus_arena.world``).
  headless             Run ``gzserver`` without the Gazebo GUI (default: ``false``).
  x_pose               Initial X spawn position in meters (default: ``0.0``).
  y_pose               Initial Y spawn position in meters (default: ``0.0``).
  z_pose               Initial Z spawn position in meters (default: ``0.01``).
  yaw_pose             Initial yaw orientation in radians (default: ``0.0``).
  spawn_timeout        Seconds to wait for Gazebo ``/spawn_entity`` service (default: ``300.0``).
  allow_online_models  Allow Gazebo Classic legacy online model DB lookups (default: ``false``).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from kerfus_nav.gl_compat import gl_fallback_launch_actions
from kerfus_nav.sensor_detect import resolve_sensor_type
from kerfus_nav.world_loader import prepare_gazebo_world


def _setup_sim(context, *args, **kwargs):
    pkg_share = get_package_share_directory('kerfus_nav')
    gazebo_ros_share = get_package_share_directory('gazebo_ros')
    default_world = os.path.join(pkg_share, 'worlds', 'kerfus_arena.world')

    cad_file = LaunchConfiguration('cad_file').perform(context).strip()
    if cad_file:
        from kerfus_nav.import_cad import import_assembly
        import_assembly(cad_file)

    world_arg = LaunchConfiguration('world').perform(context).strip() or default_world
    allow_online_str = LaunchConfiguration('allow_online_models').perform(context).strip().lower()
    allow_online = allow_online_str in ('true', '1', 'yes')

    prepared = prepare_gazebo_world(
        world_arg,
        pkg_share=pkg_share,
        allow_online_models=allow_online,
    )

    sensor_type = resolve_sensor_type(
        pkg_share,
        LaunchConfiguration('sensor_type').perform(context),
        probe_usb=False,
    )
    scan_height = int(LaunchConfiguration('scan_height').perform(context))
    range_min = float(LaunchConfiguration('range_min').perform(context))
    range_max = float(LaunchConfiguration('range_max').perform(context))
    headless = LaunchConfiguration('headless')

    actions = []
    for note in prepared.notes:
        actions.append(LogInfo(msg=f'[kerfus_nav] {note}'))

    if prepared.model_paths:
        actions.append(
            SetEnvironmentVariable('GAZEBO_MODEL_PATH', os.pathsep.join(prepared.model_paths))
        )
    if prepared.resource_paths:
        actions.append(
            SetEnvironmentVariable(
                'GAZEBO_RESOURCE_PATH', os.pathsep.join(prepared.resource_paths)
            )
        )
    if prepared.model_database_uri is not None:
        actions.append(
            SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', prepared.model_database_uri)
        )

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_share, 'launch', 'gzserver.launch.py')
        ),
        launch_arguments={'world': prepared.world_path}.items(),
    )

    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_share, 'launch', 'gzclient.launch.py')
        ),
        condition=UnlessCondition(headless),
    )

    xacro_file = os.path.join(pkg_share, 'urdf', 'kerfus.urdf.xacro')
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' use_sim:=true sensor_type:=', sensor_type]),
        value_type=str,
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
    )

    spawn_kerfus = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'kerfus',
            '-x', LaunchConfiguration('x_pose'),
            '-y', LaunchConfiguration('y_pose'),
            '-z', LaunchConfiguration('z_pose'),
            '-Y', LaunchConfiguration('yaw_pose'),
            '-timeout', LaunchConfiguration('spawn_timeout'),
            '-unpause',
        ],
        output='screen',
    )

    actions.extend([gzserver, gzclient, robot_state_publisher, spawn_kerfus])

    if sensor_type == 'kinect':
        # Convert Gazebo simulated Xbox 360 Kinect depth image -> /scan
        depth_to_scan = Node(
            package='depthimage_to_laserscan',
            executable='depthimage_to_laserscan_node',
            name='depthimage_to_laserscan',
            output='screen',
            parameters=[{
                'scan_height': scan_height,
                'scan_time': 1.0 / 15.0,
                'range_min': range_min,
                'range_max': range_max,
                'output_frame': 'camera_depth_frame',
                'use_sim_time': True,
            }],
            remappings=[
                ('depth', '/camera/depth/image_raw'),
                ('depth_camera_info', '/camera/depth/camera_info'),
                ('scan', '/scan'),
            ],
        )
        actions.append(depth_to_scan)

    return actions


def generate_launch_description():
    """Build the Gazebo simulation launch description for Kerfus."""
    pkg_share = get_package_share_directory('kerfus_nav')
    default_world = os.path.join(pkg_share, 'worlds', 'kerfus_arena.world')

    return LaunchDescription([
        *gl_fallback_launch_actions(),
        DeclareLaunchArgument('cad_file', default_value='', description='Optional FreeCAD (.FCStd) or .step assembly to import before launching'),
        DeclareLaunchArgument('sensor_type', default_value='auto', description='Primary sensor: auto (from CAD metadata), kinect, or lidar'),
        DeclareLaunchArgument('scan_height', default_value='20', description='Depth image rows projected into /scan for Kinect mode'),
        DeclareLaunchArgument('range_min', default_value='0.45', description='Minimum valid Kinect depth/scan range (m)'),
        DeclareLaunchArgument('range_max', default_value='4.5', description='Maximum valid Kinect depth/scan range (m)'),
        DeclareLaunchArgument('world', default_value=default_world, description='Gazebo world / SDF / 3D mesh file'),
        DeclareLaunchArgument('headless', default_value='false', description='Run gzserver without GUI'),
        DeclareLaunchArgument('x_pose', default_value='0.0', description='Initial X spawn pose (m)'),
        DeclareLaunchArgument('y_pose', default_value='0.0', description='Initial Y spawn pose (m)'),
        DeclareLaunchArgument('z_pose', default_value='0.01', description='Initial Z spawn pose (m)'),
        DeclareLaunchArgument('yaw_pose', default_value='0.0', description='Initial yaw spawn pose (rad)'),
        DeclareLaunchArgument('spawn_timeout', default_value='300.0', description='Seconds to wait for Gazebo /spawn_entity before timing out'),
        DeclareLaunchArgument('allow_online_models', default_value='false', description='Allow legacy Gazebo Classic online model DB lookups'),
        OpaqueFunction(function=_setup_sim),
    ])
