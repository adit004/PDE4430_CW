"""Build a map of the arena with slam_toolbox while you drive the bot.

Run the sim with an empty arena first, then this, then the teleop:

    ros2 launch bot_gazebo sim.launch.py spawn_objects:=false
    ros2 launch bot_navigation slam.launch.py
    ros2 run bot_teleop teleop_keyboard --ros-args -p use_sim_time:=true

Save the map when it looks complete:

    ros2 run nav2_map_server map_saver_cli -f ~/ros2/ros2_ws/src/pde4430_bot/bot_navigation/maps/arena

Nodes started:
    slam_toolbox  (async mapping) reads /scan and odometry TF, publishes /map and map -> odom
    rviz2         shows the map, the scan and the robot (turn off with rviz:=false)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Start slam_toolbox with this package's settings, and RViz."""
    nav_pkg = get_package_share_directory('bot_navigation')
    slam_pkg = get_package_share_directory('slam_toolbox')

    slam_params = os.path.join(nav_pkg, 'config', 'slam_mapping.yaml')
    rviz_config = os.path.join(nav_pkg, 'rviz', 'slam.rviz')
    rviz = LaunchConfiguration('rviz')

    # slam_toolbox's own launch file: starts the node and takes it through its
    # lifecycle states (configure, then activate) automatically
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(slam_pkg, 'launch', 'online_async_launch.py')),
        launch_arguments={'slam_params_file': slam_params, 'use_sim_time': 'true'}.items(),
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
        DeclareLaunchArgument('rviz', default_value='true', description='false = no RViz window'),
        slam,
        rviz_node,
    ])
