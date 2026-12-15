# shutter-emotion
Link to the repository: https://github.com/shreeya-m/shutter-emotion 

Welcome to the shutter-emotion repository, a Shutter implementation of emotional attunement for Yale's BIM 4590/5590 course. The project showcases a system with pre-trained, fine-tuned models for multimodal (visual and auditory) affect scoring and preference-based behavior control.

## Visual Perception
A `VisualScore` message is published on the `emotion_visual` topic every __s, smoothed by averaging scores over the past 2 seconds.
## Audio Perception
A `AudioScore` message is published on the `emotion_audio` topic every 0.5 s, smoothed by averaging scores over the past 3 seconds.
## Behavior Control
The node subscribes to both perception nodes' topics, fuses the scores with a weighted average, and chooses a behavior to perform based on the policy currently being run (baseline weights or preference-learned weights from calibration). 

## Build
Build the workspace:
```
cd ~/ros2_ws && colcon build --packages-select shutter_emotion && source install/setup.bash
```

## Run
Run the interaction with:
```
ros2 launch shutter_emotion demo.launch.py    # optional args: weights:=baseline||<participant_name>  face_screen:=HDMI-2  camera:=false  perception:=false
```
- With baseline weights (mirroring): `ros2 launch shutter_emotion interaction.launch.py hardware:=real fake_affect:=false weights:=baseline`
- With learned weights: `ros2 launch shutter_emotion interaction.launch.py hardware:=real fake_affect:=false weights:=<participant_name>`
To run a calibration phase (optional), open another terminal:
```
ros2 run shutter_emotion calibration <participant_name>
```
## Statement of Contributions
- Uma implemented everything surrounding the audio node:
  - the `audio.py` node to run the audio pipeline from the laptop's microphone input to outputting the [valence, arousal, audio_detected] scores
  - the `.pth` model built on a CNN
  - the jupyter notebook file used for training the audio model
- Shreeya implemented everything surrounding the visual node:
  - the `visual.py` node to run the visual pipeline from camera input to outputting the [valence, arousal, face_detected] scores
  - the `webcam_pub.py` script to run simulation testing
  - the `.pth` files in models using Resnet-50 for both models
  - the google colab file for visual training
- Katie implemented everything surrounding behavior control:
  - the `behavior_controller.py` node computes a fused and discretized score, chooses a response, and programs the control loop
  - the `calibration.py` script to run query-based calibration
  - the `fake_affect.py` script for testing and use in calibration
  - the `preference.py` to run preference learning and compute the reward function to be used in `behavior_controller:decide`
