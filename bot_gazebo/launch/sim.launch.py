"""Start the assessment_bay world and spawn the bot on the start pad.

    ros2 launch bot_gazebo sim.launch.py
    ros2 launch bot_gazebo sim.launch.py spawn_objects:=false        # empty arena (for SLAM later)
    ros2 launch bot_gazebo sim.launch.py layout:=random seed:=42     # test other object layouts
    ros2 launch bot_gazebo sim.launch.py render_engine:=ogre2        # native Ubuntu, nicer graphics
    ros2 launch bot_gazebo sim.launch.py rviz:=true                  # also open RViz (model, LiDAR, camera)

Nodes started:
    assessment_bay launch  Gazebo with the world (unchanged) and the three objects
    robot_state_publisher  reads the URDF, publishes /robot_description and TF
    ros_gz_sim create      spawns the bot from /robot_description onto the start pad
    ros_gz_bridge          copies Gazebo topics to ROS 2: /clock, /scan, /camera/image, /camera/camera_info
    bot_control launch     starts the controllers once the bot exists (wheels + arms)
    rviz2 (optional)       shows the robot, the LiDAR scan and the camera image
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    world_pkg = get_package_share_directory('assessment_bay')
    desc_pkg = get_package_share_directory('bot_description')
    gz_pkg = get_package_share_directory('bot_gazebo')
    control_pkg = get_package_share_directory('bot_control')

    xacro_file = os.path.join(desc_pkg, 'urdf', 'bot.urdf.xacro')
    bridge_config = os.path.join(gz_pkg, 'config', 'bridge.yaml')
    rviz_config = os.path.join(gz_pkg, 'rviz', 'sim.rviz')

    # ---- Launch arguments (passed straight through to the world launch) ----
    render_engine = LaunchConfiguration('render_engine')
    spawn_objects = LaunchConfiguration('spawn_objects')
    layout = LaunchConfiguration('layout')
    seed = LaunchConfiguration('seed')
    headless = LaunchConfiguration('headless')
    rviz = LaunchConfiguration('rviz')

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
    # The arm joints start at 0 = folded, so the bot fits the 0.5 m x 0.5 m pad.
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

    # ---- Controllers: start only after the spawner has finished creating the bot ----
    controllers = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(control_pkg, 'launch', 'controllers.launch.py')))
    start_controllers = RegisterEventHandler(
        OnProcessExit(target_action=spawn, on_exit=[controllers]))

    # ---- RViz (only with rviz:=true): robot model, LiDAR scan, camera image ----
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(rviz),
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
        DeclareLaunchArgument('rviz', default_value='false',
                              description='true = also open RViz with the sensors'),
        world,
        robot_state_publisher,
        spawn,
        bridge,
        start_controllers,
        rviz_node,
    ])