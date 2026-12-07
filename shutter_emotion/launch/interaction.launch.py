#!/usr/bin/env python3
"""Run the interaction demo

Starts:
  * bringup.launch.py -- Shutter, RViz and MoveIt Servo
  * fake_affect -- fake affect scores, until the real perception nodes run
  * behavior_controller -- turns the affect into joint goals for MoveIt Servo

Usage:
    ros2 launch shutter_emotion interaction.launch.py
    ros2 launch shutter_emotion interaction.launch.py hardware:=real fake_affect:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    fake_affect_arg = DeclareLaunchArgument(
        'fake_affect',
        default_value='true',
        description='Start the fake_affect node (set to false once the real perception nodes run)'
    )

    bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('shutter_emotion'),
                'launch',
                'bringup.launch.py'
            ])
        ])
    )

    fake_affect_node = Node(
        package='shutter_emotion',
        executable='fake_affect',
        name='fake_affect',
        output='screen',
        condition=IfCondition(LaunchConfiguration('fake_affect'))
    )

    behavior_controller_node = Node(
        package='shutter_emotion',
        executable='behavior_controller',
        name='behavior_controller',
        output='screen'
    )

    return LaunchDescription([
        fake_affect_arg,
        bringup_launch,
        fake_affect_node,
        behavior_controller_node
    ])
