"""Navigate the bot on the saved map with Nav2: click a goal in RViz and it drives there.

Run the sim first, then this (it starts localisation too), then click "2D Goal Pose" in RViz:

    ros2 launch bot_gazebo sim.launch.py
    ros2 launch bot_navigation navigation.launch.py

Nodes started:
    localization.launch.py  map_server + AMCL (+ their lifecycle manager): where the robot is
    planner_server          plans a path on the global costmap (NavFn)
    controller_server       follows the path (Regulated Pure Pursuit) -> cmd_vel_nav
    behavior_server         recovery moves when stuck (spin, back up, wait)
    bt_navigator            runs the behaviour tree: plan -> follow -> recover; serves the
                            navigate_to_pose action and the /goal_pose topic
    velocity_smoother       cmd_vel_nav -> /cmd_vel with gentle acceleration
    lifecycle_manager       configures and activates the five Nav2 nodes above, in order
    rviz2                   map, costmaps, path, robot, scan (turn off with rviz:=false)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Start localisation, the Nav2 servers, their lifecycle manager and RViz."""
    nav_pkg = get_package_share_directory('bot_navigation')
    params = os.path.join(nav_pkg, 'config', 'navigation.yaml')
    rviz_config = os.path.join(nav_pkg, 'rviz', 'navigation.rviz')

    map_file = LaunchConfiguration('map')
    rviz = LaunchConfiguration('rviz')
    common = [params, {'use_sim_time': True}]

    # Localisation (map_server + AMCL), without its own RViz window.
    # GroupAction keeps rviz:=false inside the included file: without it, an included launch
    # file's arguments leak back into this one and would switch this file's RViz off too.
    localization = GroupAction([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav_pkg, 'launch', 'localization.launch.py')),
            launch_arguments={'map': map_file, 'rviz': 'false'}.items(),
        ),
    ])

    # The controller and the recovery behaviours publish on cmd_vel_nav; the velocity
    # smoother is the only node that publishes /cmd_vel, so every command is smoothed.
    controller = Node(package='nav2_controller', executable='controller_server',
                      parameters=common, remappings=[('cmd_vel', 'cmd_vel_nav')], output='screen')
    planner = Node(package='nav2_planner', executable='planner_server', name='planner_server',
                   parameters=common, output='screen')
    behaviors = Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server',
                     parameters=common, remappings=[('cmd_vel', 'cmd_vel_nav')], output='screen')
    bt_navigator = Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
                        parameters=common, output='screen')
    smoother = Node(package='nav2_velocity_smoother', executable='velocity_smoother',
                    name='velocity_smoother', parameters=common,
                    remappings=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')],
                    output='screen')

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        parameters=[{'use_sim_time': True,
                     'autostart': True,
                     'node_names': ['controller_server', 'planner_server', 'behavior_server',
                                    'velocity_smoother', 'bt_navigator']}],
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
        localization,
        controller,
        planner,
        behaviors,
        bt_navigator,
        smoother,
        lifecycle_manager,
        rviz_node,
    ])
