# shutter-emotion
Project repository for BIM 4590/5590. Project focuses on emotional attunement of shutter with models for visual and auditory using valence scores, and preference learning to showcase how the robot learns what type of action the person prefer based on their emotion. 

## Audio Input
A message is published on the emotion_audio topic every 0.5 s.

## Visual Input

## Pipeline
- **calibration**: `ros2 run shutter_emotion calibration usk`
- `colcon build`
- **demo**:
    - With baseline weights: `ros2 launch shutter_emotion interaction.launch.py hardware:=real fake_affect:=false weights:=baseline`
    - With learned weights: `ros2 launch shutter_emotion interaction.launch.py hardware:=real fake_affect:=false weights:=usk`
