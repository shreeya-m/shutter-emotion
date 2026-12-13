# shutter_emotion
REMAINING TASKS
- Currently, Shutter responds to one emotion by moving around, causing the RealSense camera to 
move around with it, losing sight of the human. Audio and visual messages also continuously 
get published to topics regardless of the presence of audio and visual input. This requires 
a solution that limits the amount of input that is translated into robot action. Each input should 
be frozen such that the robot has time to perform its behavior for at least 5 seconds then returns 
to neutral position to capture the next audio and visual input.
- We may also need to adjust the deadband. It is difficult to express extreme affects.


Shutter responds a human's affect with 9 pre scripted behaviors.

```
fake_affect ─► /emotion_visual, /emotion_audio ─► behavior_controller
                                                       │
                                                       ▼
                          /joint_group_controller/commands (std_msgs/Float64MultiArray, joint_1..4)
                                                       │
         mock ros2_control ─► joint_state_broadcaster ─► /joint_states ─► robot_state_publisher ─► /tf ─► RViz
```

How `behavior_controller` turns input into motion:

- **Fusion:** if both channels report detected (`face_detected` / `audio_detected`), the audio and visual scores are averaged with weights 0.75 and 0.25. If only one does, that channel is used. If neither does, the state is (0,0).
- **Discretizing:** each of valence and arousal becomes -1, 0 or 1. Values with |x| < 0.33 count as 0.
- **Behavior:** the robot plays the behavior for that state (valence sets the posture, arousal sets the motion):

| | arousal -1 (still, slow breathing) | arousal 0 (gentle sway) | arousal +1 (energetic bobbing) |: milestone (affect mirroring in RViz)face_arg = DeclareLaunchArgument(
    #     'face',
    #     default_value='true',
    #     description="Render Shutter's face onto the head screen."
    # )
|---|---|---|---|
| **valence +1** (upright, head up) | (1,-1) | (1,0) | **(1,1) looping dance** |
| **valence 0** (neutral) | (0,-1) | (0,0) | (0,1) |
| **valence -1** (slumped, head down) | (-1,-1) | (-1,0) | (-1,1) |

Each joint moves at most 90% of its URDF velocity limit, so transitions have no jumps.
Control starts once the `joint_group_controller` is active, from the measured `/joint_states`.
The settings and the 9 behaviors are constants at the top of `behavior/behavior_controller.py`.

## Setup
Perception dependencies:
- `facenet`
- `sounddevice`
- `torch`

## Simulation
```bash
ros2 launch shutter_emotion interaction.launch.py
ros2 topic pub --once /joint_group_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.001]}" #nudge
```

## Build
cd ~/ros2_ws && colcon build --packages-select shutter_emotion && source install/setup.bash

## Launch

```bash
ros2 launch shutter_emotion demo.launch.py
# options: weights:=pref  face_screen:=HDMI-2  camera:=false  perception:=false
```

Manual steps

```bash
# T1
# ros2 launch realsense2_camera rs_launch.py
ros2 launch realsense2_camera rs_launch.py \enable_depth:=false enable_infra1:=false enable_infra2:=false \ rgb_camera.color_profile:=640x480x30 \rgb_camera.enable_auto_exposure:=false \ rgb_camera.exposure:=330 \rgb_camera.gain:=96
# T2
ros2 run shutter_face_ros simple_face --ros-args -p face_screfen:=HDMI-1
# T3
ros2 launch shutter_hardware_interface shutter_control.launch.py hardware:=real legacy_mx_servos:=true startup_pose:=false
# T4
ros2 topic pub --once /follow_trajectory_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
  "{joint_names: [joint_1, joint_2, joint_3, joint_4], points: [{positions: [0.0, -1.11, -0.72, -0.2], time_from_start: {sec: 4}}]}"
ros2 launch shutter_servo shutter_servo.launch.py

# T5
ros2 run shutter_emotion visual
# T6
ros2 run shutter_emotion audio
# T7
ros2 run shutter_emotion behavior_controller --ros-args -p weights:=baseline


# DRAFT: perception nodes
# ros2 launch realsense2_camera rs_launch.py
# ros2 run shutter_face_ros simple_face --ros-args -p face_screen:=HDMI-1
# ros2 launch shutter_emotion interaction.launch.py hardware:=real fake_affect:=false weights:=baseline legacy_mx_servos:=true

# ros2 topic pub --once /joint_group_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.001]}"



# ros2 topic hz /camera/camera/color/image_raw   # camera is publishing
# ros2 topic echo /emotion_visual                # face_detected should be true when you're in view
# ros2 topic echo /emotion_audio                 # audio_detected: true, values change when you talk


# # switch to trajectory controller
# ros2 control switch_controllers --deactivate joint_group_controller --activate follow_trajectory_controller

# # move to NEUTRAL_KEYFRAMES[0] over 4 s
# ros2 topic pub --once /follow_trajectory_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
#   "{joint_names: [joint_1, joint_2, joint_3, joint_4], points: [{positions: [0.0, -1.11, -0.72, -0.2], time_from_start: {sec: 4}}]}"

# # start Servo (switches back to joint_group_controller)
# ros2 launch shutter_servo shutter_servo.launch.py

# ros2 launch shutter_bringup shutter_with_face.launch.py robot_version:=2.0 legacy_mx_servos:=true face_screen:=HDMI-1

# ros2 run shutter_emotion behavior_controller --ros-args -p behavior:=neutral

ros2 param set /behavior_controller behavior <name>
```

Don't run this alongside another Shutter bringup (such as the MuJoCo sim) on the same
`ROS_DOMAIN_ID`. Both start a `/controller_manager`, so stop the other one or
`export ROS_DOMAIN_ID=<n>` first.

This starts Shutter's mock bringup (`shutter_control.launch.py hardware:=mock`),
RViz, `fake_affect` and `behavior_controller`. `fake_affect` cycles through all 9
states, holding each for 5 s, in this order:
(0,0) (0,-1) (-1,-1) (-1,0) (-1,1) (0,1) (1,-1) (1,0) (1,1).

Launch arguments:
- `rviz:=false` runs without RViz.
- `fake_affect:=false` is for when the real perception nodes are publishing.

## Interaction

`behavior_controller` now sends its joint goals to MoveIt Servo (`/servo/joint_command`),
like in assignment 2.

```bash
ros2 launch shutter_emotion interaction.launch.py #mock hardware
ros2 launch shutter_emotion interaction.launch.py hardware:=real   # Shutter
```

`bringup.launch.py` starts Shutter, RViz, `wait_for_controllers` and then Servo.
`interaction.launch.py` adds `fake_affect` and `behavior_controller`.

Once Servo has started, nudge the arm once:

```bash
ros2 topic pub --once /joint_group_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.001]}"
```

## Change the fake state (while running)

```bash
ros2 param set /fake_affect mode fixed        # hold one state...
ros2 param set /fake_affect valence 1         # ...choose it (-1, 0, 1)
ros2 param set /fake_affect arousal 1
ros2 param set /fake_affect hold_sec 3.0      # cycle speed
ros2 param set /fake_affect mode cycle        # back to cycling
```

## Record a rosbag for the report

Source the workspace first, so the bag can find `affect_interfaces/msg/VisualScore` and `AudioScore`:

```bash
source ~/ros2_ws/install/setup.bash
ros2 bag record -o milestone_bag \
  /emotion_visual /emotion_audio /joint_group_controller/commands /joint_states
```

## Notes on manipulating facial expression
```bash
ros2 run shutter_face_ros simple_face --ros-args -p face_screen:=HDMI-1
```
On a new terminal, run
```bash
ros2 topic pub --once /gaze/expression_index std_msgs/msg/String "{data: surprised}"
```
The options for expression are:
1. 'neutral'
2. 'angry'
3. 'bored'
4. 'determined'
5. 'happy'
6. 'happy2'
7. 'sad'
8. 'surprised'
