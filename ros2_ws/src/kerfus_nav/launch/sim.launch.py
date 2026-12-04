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


def _maybe_import_cad(context, *args, **kwargs):
    cad_file = LaunchConfiguration('cad_file').perform(context).strip()
    if cad_file:
        from kerfus_nav.import_cad import import_assembly
        import_assembly(cad_file)
    return []


def generate_launch_description():
    pkg_share = get_package_share_directory('kerfus_nav')
    gazebo_ros_share = get_package_share_directory('gazebo_ros')

    default_world = os.path.join(pkg_share, 'worlds', 'kerfus_arena.world')
    xacro_file = os.path.join(pkg_share, 'urdf', 'kerfus.urdf.xacro')

    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')
    yaw_pose = LaunchConfiguration('yaw_pose')

    # Ensure Gazebo Classic 11 can resolve package://kerfus_nav/meshes/*.stl
    set_gazebo_model_path = AppendEnvironmentVariable(
        name='GAZEBO_MODEL_PATH',
        value=os.path.dirname(pkg_share),
    )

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

    return LaunchDescription([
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
