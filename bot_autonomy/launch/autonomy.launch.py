"""Autonomous delivery: object detector + mission, with an RViz window.

Start the sim and navigation first (navigation's own RViz is not needed):
    ros2 launch bot_gazebo sim.launch.py
    ros2 launch bot_navigation navigation.launch.py rviz:=false
    ros2 launch bot_autonomy autonomy.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('bot_autonomy')
    detector_params = os.path.join(share, 'config', 'object_detector.yaml')
    mission_params = os.path.join(share, 'config', 'mission.yaml')
    rviz_config = os.path.join(share, 'rviz', 'autonomy.rviz')
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true',
                              description='true = open RViz with the map, detections and camera view'),
        Node(
            package='bot_autonomy',
            executable='object_detector',
            name='object_detector',
            output='screen',
            parameters=[detector_params, {'use_sim_time': True}],
        ),
        Node(
            package='bot_autonomy',
            executable='mission',
            name='mission',
            output='screen',
            parameters=[mission_params, {'use_sim_time': True}],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
