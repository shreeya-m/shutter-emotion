#!/usr/bin/env python3
"""Run the interaction demo

Starts:
  * bringup.launch.py -- Shutter, RViz and MoveIt Servo
  * fake_affect -- fake affect scores (default), or
  * visual + audio -- the real perception nodes (fake_affect:=false)
  * behavior_controller -- turns the affect into joint goals for MoveIt Servo

Usage:
    ros2 launch shutter_emotion interaction.launch.py
    ros2 launch shutter_emotion interaction.launch.py hardware:=real fake_affect:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    weights_arg = DeclareLaunchArgument(
        'weights',
        default_value='baseline',
        description='Which config/<name>_weights.json the behavior controller loads (baseline or pref)'
    )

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

    visual_node = Node(
        package='shutter_emotion',
        executable='visual',
        name='visual',
        output='screen',
        parameters=[{'output_topic': '/emotion_visual'}],
        condition=UnlessCondition(LaunchConfiguration('fake_affect'))
    )

    audio_node = Node(
        package='shutter_emotion',
        executable='audio',
        name='audio',
        output='screen',
        condition=UnlessCondition(LaunchConfiguration('fake_affect'))
    )

    behavior_controller_node = Node(
        package='shutter_emotion',
        executable='behavior_controller',
        name='behavior_controller',
        output='screen',
        parameters=[{'weights': LaunchConfiguration('weights')}]
    )

    return LaunchDescription([
        weights_arg,
        fake_affect_arg,
        bringup_launch,
        fake_affect_node,
        visual_node,
        audio_node,
        behavior_controller_node
    ])
