from launch import LaunchDescription
from launch.actions import ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node


def generate_launch_description():
    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen',
    )

    # Remap the controller's topics to the standard names /cmd_vel and /odom
    diff_drive_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['diff_drive_controller',
                   '--controller-ros-args',
                   '-r /diff_drive_controller/cmd_vel:=/cmd_vel '
                   '-r /diff_drive_controller/odom:=/odom'],
        output='screen',
    )

    arm_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_controller'],
        output='screen',
    )

    # Hold the claw folded (arms and hooks at 0) as soon as the arm controller is active
    fold_arms = ExecuteProcess(
        cmd=['ros2', 'topic', 'pub', '--once', '/arm_controller/commands',
             'std_msgs/msg/Float64MultiArray', '{data: [0.0, 0.0, 0.0, 0.0]}'],
        output='screen',
    )

    return LaunchDescription([
        joint_state_broadcaster,
        diff_drive_controller,
        arm_controller,
        RegisterEventHandler(OnProcessExit(target_action=arm_controller, on_exit=[fold_arms])),
    ])