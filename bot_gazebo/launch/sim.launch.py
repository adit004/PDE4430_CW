import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    world_pkg = get_package_share_directory('assessment_bay')
    desc_pkg = get_package_share_directory('bot_description')
    gz_pkg = get_package_share_directory('bot_gazebo')

    xacro_file = os.path.join(desc_pkg, 'urdf', 'bot.urdf.xacro')
    bridge_config = os.path.join(gz_pkg, 'config', 'bridge.yaml')

    # ---- Launch arguments (passed straight through to the world launch) ----
    render_engine = LaunchConfiguration('render_engine')
    spawn_objects = LaunchConfiguration('spawn_objects')
    layout = LaunchConfiguration('layout')
    seed = LaunchConfiguration('seed')
    headless = LaunchConfiguration('headless')

    # ---- The world, exactly as supplied (we never edit it) ----
    world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(world_pkg, 'launch', 'assessment_bay.launch.py')),
        launch_arguments={
            'render_engine': render_engine,
            'spawn_objects': spawn_objects,
            'layout': layout,
            'seed': seed,
            'headless': headless,
        }.items(),
    )

    # ---- Robot description ----
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    # ---- Spawn on the start pad: (0, -2.6), facing +y (yaw 90 deg) ----
    # The arm joints start at 0 = folded
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'bot',
                   '-x', '0.0', '-y', '-2.6', '-z', '0.02', '-Y', '1.5708'],
        output='screen',
    )

    # ---- Gazebo <-> ROS 2 bridge (topics listed in config/bridge.yaml) ----
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_config, 'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('render_engine', default_value='ogre',
                              description='ogre (safe in VMs) or ogre2 (native Ubuntu)'),
        DeclareLaunchArgument('spawn_objects', default_value='true',
                              description='false = empty arena, for building a SLAM map'),
        DeclareLaunchArgument('layout', default_value='fixed', description='fixed or random'),
        DeclareLaunchArgument('seed', default_value='-1', description='seed for layout:=random'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='true = Gazebo server only, no window'),
        world,
        robot_state_publisher,
        spawn,
        bridge,
    ])