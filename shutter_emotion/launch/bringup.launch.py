#!/usr/bin/env python3
"""
Reference code:
- assignment-2/shutter_behavior_cloning/scripts/start_sim.launch.py
- assignment-2/shutter_behavior_cloning/launch/collect_data.launch.py

Bring up Shutter with MoveIt Servo, ready to be commanded through /servo/joint_command.

Starts:
  * shutter_hardware_interface/shutter_control.launch.py -- Shutter's ros2_control stack
    (also starts robot_state_publisher)
  * RViz, showing the robot model
  * wait_for_controllers -- waits until the bringup has finished spawning its controllers
  * shutter_servo/shutter_servo.launch.py -- MoveIt Servo, which moves the arm towards the
    joint positions that behavior_controller commands

For interaction.launch.py and calibration.launch.py

Usage:
    ros2 launch shutter_emotion bringup.launch.py
    ros2 launch shutter_emotion bringup.launch.py hardware:=real rviz:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    hardware_arg = DeclareLaunchArgument(
        'hardware',
        default_value='mock',
        description='mock (no robot) or real (Shutter)'
    )

    rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Start RViz'
    )

    # face_arg = DeclareLaunchArgument(
    #     'face',
    #     default_value='true',
    #     description="Render Shutter's face onto the head screen."
    # )

    shutter_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('shutter_hardware_interface'),
                'launch',
                'shutter_control.launch.py'
            ])
        ]),
        launch_arguments={
            'hardware': LaunchConfiguration('hardware'),
            'startup_pose': 'false',
        }.items()
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz',
        arguments=['-d', PathJoinSubstitution([
            FindPackageShare('shutter_emotion'),
            'config',
            'milestone.rviz'
        ])],
        condition=IfCondition(LaunchConfiguration('rviz'))
    )

    # MoveIt Servo is started once the bringup has finished spawning its controllers
    # (see wait_for_controllers.py); otherwise its switch to the joint_group_controller can fail.
    wait_for_controllers_node = Node(
        package='shutter_emotion',
        executable='wait_for_controllers',
        name='wait_for_controllers',
        output='screen'
    )

    servo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('shutter_servo'),
                'launch',
                'shutter_servo.launch.py'
            ])
        ])
    )

    start_servo = RegisterEventHandler(OnProcessExit(
        target_action=wait_for_controllers_node,
        on_exit=lambda event, context: [servo_launch] if event.returncode == 0 else
        [LogInfo(msg="MoveIt Servo was not started because Shutter's controllers were not ready")]
    ))

    return LaunchDescription([
        hardware_arg,
        rviz_arg,
        shutter_control_launch,
        rviz_node,
        wait_for_controllers_node,
        start_servo
    ])
