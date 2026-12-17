"""Launch Kerfus inside Gazebo Classic simulation.

How this script works:
  1. If ``cad_file`` is provided, imports the CAD assembly first (via
     ``OpaqueFunction``) so STL meshes and ``urdf/cad_geometry.xacro`` are
     updated before xacro expands the robot model.
  2. Adds the parent of ``kerfus_nav``'s share directory to
     ``GAZEBO_MODEL_PATH`` so Gazebo Classic 11 can resolve
     ``package://kerfus_nav/meshes/*.stl`` URIs.
  3. Starts Gazebo physics (``gzserver``) and, unless ``headless:=true``, the
     Gazebo GUI (``gzclient``).
  4. Runs ``robot_state_publisher`` with ``use_sim:=true`` (enabling simulated
     diff-drive and LiDAR plugins) and spawns the robot via ``spawn_entity.py``.

Launch arguments:
  cad_file  Optional .FCStd or .step assembly to import before spawning.
  world     Path to the Gazebo ``.world`` file (default: ``kerfus_arena.world``).
  headless  Run ``gzserver`` without the Gazebo GUI (default: ``false``).
  x_pose    Initial X spawn position in meters (default: ``0.0``).
  y_pose    Initial Y spawn position in meters (default: ``0.0``).
  yaw_pose  Initial yaw orientation in radians (default: ``0.0``).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from kerfus_nav.gl_compat import gl_fallback_launch_actions


# --- Pre-Launch CAD Import Hook ---


def _maybe_import_cad(context, *args, **kwargs):
    """Run ``import_assembly()`` before xacro expands URDF if ``cad_file`` was passed."""
    cad_file = LaunchConfiguration('cad_file').perform(context).strip()
    if cad_file:
        from kerfus_nav.import_cad import import_assembly
        import_assembly(cad_file)
    return []


# --- Launch Description ---


def generate_launch_description():
    """Build the Gazebo simulation launch description for Kerfus."""
    # --- Paths and Launch Configurations ---
    pkg_share = get_package_share_directory('kerfus_nav')
    gazebo_ros_share = get_package_share_directory('gazebo_ros')

    default_world = os.path.join(pkg_share, 'worlds', 'kerfus_arena.world')
    xacro_file = os.path.join(pkg_share, 'urdf', 'kerfus.urdf.xacro')

    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')
    yaw_pose = LaunchConfiguration('yaw_pose')

    # --- Gazebo Environment and Robot Description ---
    # Ensure Gazebo Classic 11 can resolve package://kerfus_nav/meshes/*.stl
    set_gazebo_model_path = AppendEnvironmentVariable(
        name='GAZEBO_MODEL_PATH',
        value=os.path.dirname(pkg_share),
    )

    # Expand URDF with use_sim:=true so Gazebo diff-drive & laser plugins are included
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' use_sim:=true']),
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

    # --- Gazebo Simulator and Robot Spawner ---
    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_share, 'launch', 'gzserver.launch.py')
        ),
        launch_arguments={'world': world}.items(),
    )

    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_share, 'launch', 'gzclient.launch.py')
        ),
        condition=UnlessCondition(headless),
    )

    # Spawn 1 cm above the floor (z=0.01) so the wheels settle cleanly onto the ground plane
    spawn_kerfus = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'kerfus',
            '-x', x_pose,
            '-y', y_pose,
            '-z', '0.01',
            '-Y', yaw_pose,
        ],
        output='screen',
    )

    # --- Launch Arguments and Action List ---
    return LaunchDescription([
        *gl_fallback_launch_actions(),
        DeclareLaunchArgument('cad_file', default_value='', description='Optional FreeCAD (.FCStd) or .step assembly to import before launching'),
        DeclareLaunchArgument('world', default_value=default_world, description='Gazebo world file'),
        DeclareLaunchArgument('headless', default_value='false', description='Run gzserver without GUI'),
        DeclareLaunchArgument('x_pose', default_value='0.0', description='Initial X spawn pose'),
        DeclareLaunchArgument('y_pose', default_value='0.0', description='Initial Y spawn pose'),
        DeclareLaunchArgument('yaw_pose', default_value='0.0', description='Initial yaw spawn pose'),
        OpaqueFunction(function=_maybe_import_cad),
        set_gazebo_model_path,
        gzserver,
        gzclient,
        robot_state_publisher,
        spawn_kerfus,
    ])
