"""Localise the bot on the saved map with AMCL.

Run the sim first (objects can be there: they are not in the map, AMCL copes with them):

    ros2 launch bot_gazebo sim.launch.py
    ros2 launch bot_navigation localization.launch.py
    ros2 run bot_teleop teleop_keyboard --ros-args -p use_sim_time:=true

Drive around: the red LiDAR dots should stay on the black walls of the map.
If the robot gets lost, use "2D Pose Estimate" in RViz to tell AMCL roughly where it is.

Nodes started:
    map_server              loads maps/arena.yaml and publishes /map
    amcl                    /scan + odometry + /map -> /amcl_pose, /particle_cloud, map -> odom TF
    lifecycle_manager       configures and activates map_server and amcl (both are lifecycle nodes)
    rviz2                   map, robot, scan, particle cloud (turn off with rviz:=false)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Start map_server, AMCL and their lifecycle manager, plus RViz."""
    nav_pkg = get_package_share_directory('bot_navigation')
    params = os.path.join(nav_pkg, 'config', 'localization.yaml')
    rviz_config = os.path.join(nav_pkg, 'rviz', 'localization.rviz')

    map_file = LaunchConfiguration('map')
    rviz = LaunchConfiguration('rviz')

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        parameters=[params, {'yaml_filename': map_file, 'use_sim_time': True}],
        output='screen',
    )

    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        parameters=[params, {'use_sim_time': True}],
        output='screen',
    )

    # map_server and amcl are lifecycle nodes: they start inactive and wait to be configured
    # and activated. The lifecycle manager does both, in this order, and restarts them together.
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        parameters=[{'use_sim_time': True,
                     'autostart': True,
                     'node_names': ['map_server', 'amcl']}],
        output='screen',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(rviz),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(nav_pkg, 'maps', 'arena.yaml'),
                              description='Full path to the map .yaml file'),
        DeclareLaunchArgument('rviz', default_value='true', description='false = no RViz window'),
        map_server,
        amcl,
        lifecycle_manager,
        rviz_node,
    ])
