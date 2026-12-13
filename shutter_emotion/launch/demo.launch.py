#!/usr/bin/env python3
"""One-command demo on the real Shutter: the T1..T7 steps from the README, in order.

  1. RealSense camera, Shutter's face, and the ros2_control bringup (real, legacy MX servos)
  2. wait_for_controllers -- until follow_trajectory_controller is active
  3. move to the neutral pose through follow_trajectory_controller (4 s)
  4. MoveIt Servo (switches to joint_group_controller)
  5. behavior_controller, a few seconds after Servo

visual and audio start right away, so their models load while the robot comes up.

Usage:
    ros2 launch shutter_emotion demo.launch.py
    ros2 launch shutter_emotion demo.launch.py weights:=pref face_screen:=HDMI-2
"""

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, RegisterEventHandler, TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

NEUTRAL_TRAJECTORY = (
    "{joint_names: [joint_1, joint_2, joint_3, joint_4], "
    "points: [{positions: [0.0, -1.11, -0.72, -0.2], time_from_start: {sec: 4}}]}"
)


def include(package, launch_file, args=None, condition=None):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare(package), 'launch', launch_file])
        ]),
        launch_arguments=(args or {}).items(),
        condition=condition
    )


def generate_launch_description():
    args = [
        DeclareLaunchArgument('weights', default_value='baseline',
                              description='config/<name>_weights.json for behavior_controller (baseline or <participant>_pref)'),
        DeclareLaunchArgument('face_screen', default_value='HDMI-1',
                              description="Display that shows Shutter's face"),
        DeclareLaunchArgument('camera', default_value='true',
                              description='Start the RealSense camera'),
        DeclareLaunchArgument('perception', default_value='true',
                              description='Start the visual and audio nodes'),
    ]

    # T1
    camera = include('realsense2_camera', 'rs_launch.py',
                     condition=IfCondition(LaunchConfiguration('camera')))

    # T2
    face = Node(
        package='shutter_face_ros',
        executable='simple_face',
        name='simple_face',
        output='screen',
        parameters=[{'face_screen': LaunchConfiguration('face_screen')}]
    )

    # T3
    shutter_control = include('shutter_hardware_interface', 'shutter_control.launch.py', {
        'hardware': 'real',
        'legacy_mx_servos': 'true',
        'startup_pose': 'false',
    })

    # T4: wait for the controllers, move to neutral, then start Servo
    wait_for_controllers = Node(
        package='shutter_emotion',
        executable='wait_for_controllers',
        name='wait_for_controllers',
        output='screen'
    )

    move_to_neutral = ExecuteProcess(
        cmd=['ros2', 'topic', 'pub', '--once', '-w', '1',
             '/follow_trajectory_controller/joint_trajectory',
             'trajectory_msgs/msg/JointTrajectory', NEUTRAL_TRAJECTORY],
        output='screen'
    )

    servo = include('shutter_servo', 'shutter_servo.launch.py')

    # T5, T6
    visual = Node(package='shutter_emotion', executable='visual', name='visual', output='screen',
                  condition=IfCondition(LaunchConfiguration('perception')))
    audio = Node(package='shutter_emotion', executable='audio', name='audio', output='screen',
                 condition=IfCondition(LaunchConfiguration('perception')))

    # T7
    behavior_controller = Node(
        package='shutter_emotion',
        executable='behavior_controller',
        name='behavior_controller',
        output='screen',
        parameters=[{'weights': LaunchConfiguration('weights')}]
    )

    after_controllers = RegisterEventHandler(OnProcessExit(
        target_action=wait_for_controllers,
        on_exit=lambda event, context: [
            LogInfo(msg='[demo] Controllers ready, moving to the neutral pose'),
            move_to_neutral,
        ] if event.returncode == 0 else [
            LogInfo(msg="[demo] Shutter's controllers were not ready; not moving or starting Servo")
        ]
    ))

    # The trajectory takes 4 s; give it a little margin before Servo takes over.
    after_neutral = RegisterEventHandler(OnProcessExit(
        target_action=move_to_neutral,
        on_exit=[TimerAction(period=5.0, actions=[
            LogInfo(msg='[demo] Starting MoveIt Servo'),
            servo,
            TimerAction(period=5.0, actions=[
                LogInfo(msg='[demo] Starting behavior_controller'),
                behavior_controller,
            ]),
        ])]
    ))

    return LaunchDescription(args + [
        camera,
        face,
        shutter_control,
        visual,
        audio,
        wait_for_controllers,
        after_controllers,
        after_neutral,
    ])
