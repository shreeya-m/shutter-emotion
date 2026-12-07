#!/usr/bin/env python3
"""
Behavior controller: Shutter responds to the human's affect with one of 9 pre-scripted behaviors.

During demo: fuse -> discretize -> choose_response(s,w) -> play response

Subscribes to: /emotion_visual, /emotion_audio
Publishes to: /servo/joint_command (through ServoJointClient), /gaze/expression_index

Switch between responses with `ros2 param set /behavior_controller behavior <name>`

  behavior   '' (default): respond to the perceived affect
             neutral | sleepy | depressed | sad | scared | alert | calm | content | excited:
             play only that response (joints + face expression), ignoring perception. For testing.
"""

import math

import json, os
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
from ament_index_python.packages import get_package_share_directory

from behavior.preference import choose_response 
from affect_interfaces.msg import AffectScore, AudioScore, VisualScore
from behavior.servo_joint_client import ServoJointClient

# global constants -------------------------------------------
RATE_HZ = 20.0  # to be tuned
DEADBAND = 0.33

# how heavily to weigh audio versus visual input when both are detected
# Final performance accuracies of each node's model should influence this
W_AUDIO = 0.75
W_VISUAL = 0.25

# Based on Uma's findings that the audio's arousal score is more accurate.
W_AUDIO_VALENCE = None  # TODO: tune this weight
W_AUDIO_AROUSAL = None  # TODO: tune this weight

W_VISUAL_VALENCE = None  # TODO: tune this weight
W_VISUAL_AROUSAL = None  # TODO: tune this weight

# Shutter's joints, from the URDF
#   joint_1: base yaw
#   joint_2: shoulder pitch
#   joint_3: elbow pitch
#   joint_4: head pitch

# ───────── 9 SCRIPTED RESPONSES ─────────
# To avoid collisions, we must move the arm to NEUTRAL_KEYFRAMES[0] with the
# follow_trajectory_controller BEFORE starting shutter_servo. D:
# 1. Neutral (0,0):
NEUTRAL_EXPRESSION = 'neutral'
NEUTRAL_BEAT_SEC = 2.3
NEUTRAL_KEYFRAMES = np.array([
    [0.0, -1.11, -0.72, -0.2],      # neutral valence posture
    [0.0, -1.11, -0.7, -0.11],
])
# 2. Sleepy (0,-1)
SLEEPY_EXPRESSION = 'bored'
SLEEPY_BEAT_SEC = 1.7
SLEEPY_KEYFRAMES = np.array([
    [0.0, -1.0, -0.8, -0.2],
    [0.0, -1.06, -0.8, -0.51],
    [0.0, -0.81, -0.54, -0.84],
])
# 3. Depressed (-1,-1)
DEPRESSED_EXPRESSION = 'sad'
DEPRESSED_BEAT_SEC = 2.9
DEPRESSED_KEYFRAMES = np.array([
    #  joint_1 joint_2 joint_3 joint_4
    [-0.7, -0.87, -0.77, -0.78],
    [-0.85, -0.87, -0.7, -1.11],
    [-0.37, -0.87, -0.714, -1.045],
])
# 4. Sad (-1,0)
SAD_EXPRESSION = 'sad'
SAD_BEAT_SEC = 1.7
SAD_KEYFRAMES = np.array([
    [-0.49, -0.89, -0.54, -0.8],
    [-0.65, -0.89, -0.54, -0.8],
    [-0.24, -0.78, -0.45, -0.85],
    [-0.24, -0.78, -0.33, -0.85],
    [-0.24, -0.57, -0.49, -0.67],
])
# 5. Scared (-1,+1)
SCARED_EXPRESSION = 'surprised'
SCARED_BEAT_SEC = 2.6
SCARED_KEYFRAMES = np.array([
    [0.0, -0.99, 0.26, -0.8],
    [0.0, -1.21, -0.68, -0.03],
    [0.0, -0.99, 0.26, -0.8],
])
# 6. Alert (0,+1)
ALERT_EXPRESSION = 'surprised'
ALERT_BEAT_SEC = 1.1
ALERT_KEYFRAMES = np.array([
    [0.0, -0.25, 0.8, -0.8],
    [0.51, -0.25, 0.8, -0.8],
    [-0.51, -0.25, 0.8, -0.8],
    [0.0, -0.25, 0.8, -0.8],
])
# 7. Calm (+1,-1)
CALM_EXPRESSION = 'happy'
CALM_BEAT_SEC = 2.7
CALM_KEYFRAMES = np.array([
    [0.0, -0.85, -0.58, -0.01],
    [0.03, -1.01, -0.34, -0.34],
    [0.0, -0.85, -0.58, -0.01],
])
# 8. Content (+1,0)
CONTENT_EXPRESSION = 'happy'
CONTENT_BEAT_SEC = 1.6
CONTENT_KEYFRAMES = np.array([
    [-0.005, -0.23, 0.73, -0.41],
    [-0.005, -0.23, 0.73, -1.06],
])
# 9. Excited (+1,+1)
EXCITED_EXPRESSION = 'happy2'
EXCITED_BEAT_SEC = 1.7
EXCITED_KEYFRAMES = np.array([
    [0.0, -0.26, 0.47, -0.41],
    [-0.7, -0.7, -0.7, 0.6],
    [0.0, -0.26, 0.47, -0.41],
    [0.7, -0.7, -0.7, 0.6],
])

# (valence, arousal): (name, face expression, seconds per beat, [poses])
RESPONSES = {
    (0, 0):   ('neutral', NEUTRAL_EXPRESSION, NEUTRAL_BEAT_SEC, NEUTRAL_KEYFRAMES),
    (0, -1):  ('sleepy', SLEEPY_EXPRESSION, SLEEPY_BEAT_SEC, SLEEPY_KEYFRAMES),
    (-1, -1): ('depressed', DEPRESSED_EXPRESSION, DEPRESSED_BEAT_SEC, DEPRESSED_KEYFRAMES),
    (-1, 0):  ('sad', SAD_EXPRESSION, SAD_BEAT_SEC, SAD_KEYFRAMES),
    (-1, 1):  ('scared', SCARED_EXPRESSION, SCARED_BEAT_SEC, SCARED_KEYFRAMES),
    (0, 1):   ('alert', ALERT_EXPRESSION, ALERT_BEAT_SEC, ALERT_KEYFRAMES),
    (1, -1):  ('calm', CALM_EXPRESSION, CALM_BEAT_SEC, CALM_KEYFRAMES),
    (1, 0):   ('content', CONTENT_EXPRESSION, CONTENT_BEAT_SEC, CONTENT_KEYFRAMES),
    (1, 1):   ('excited', EXCITED_EXPRESSION, EXCITED_BEAT_SEC, EXCITED_KEYFRAMES),
}
# response name -> (valence, arousal), for the 'behavior' test parameter
STATES_BY_NAME = {name: state for state, (name, _, _, _) in RESPONSES.items()}

def response(valence, arousal, t):
    _, _, beat_sec, poses = RESPONSES[(valence, arousal)]
    beat = t / beat_sec
    i = int(beat) % len(poses)
    start, end = poses[i], poses[(i + 1) % len(poses)]
    progress = 0.5 - 0.5 * math.cos(math.pi * (beat % 1.0))  # ease in/out
    return start + (end - start) * progress

def discretize(x):
    """
    Discretize continuous valence and affect scores [-1, +1]
    into {-1, 0, +1}
    """
    if abs(x) < DEADBAND:
        return 0
    return 1 if x > 0 else -1

class BehaviorControllerNode(Node):
    def __init__(self):
        super().__init__('behavior_controller')

        self.visual = None              # latest visual AffectScore
        self.audio = None               # latest audio AffectScore
        self.human_state = None         # human's percevied state (valence, arousal)
        self.robot_traj = None          # robot's response (valence, arousal)
        self.behavior_start = None      # time when the current behavior started

        self.declare_parameter('behavior', '')

        share = get_package_share_directory('shutter_emotion')

        # use learned preference weights or simply mirror (baseline)
        name = self.declare_parameter('weights', 'baseline').value
        with open(os.path.join(share, 'config', f'{name}_weights.json')) as f:
            self.pref_weights = np.array(json.load(f)['w'])

        self.joint_client = ServoJointClient(self)
        self.expression_pub = self.create_publisher(String, '/gaze/expression_index', 10)
        self.create_subscription(VisualScore, '/emotion_visual', self.visual_callback, 10)
        self.create_subscription(AudioScore, '/emotion_audio', self.audio_callback, 10)

        self.create_timer(1.0 / RATE_HZ, self.control_loop)
        self.get_logger().info('Behavior controller started')

    def now(self):
        """
        :return: current ROS time in seconds
        """
        return self.get_clock().now().nanoseconds / 1e9

    def visual_callback(self, msg):
        self.visual = msg

    def audio_callback(self, msg):
        self.audio = msg

    def control_loop(self):
        """
        Main loop: affect scores -> state -> behavior -> joint command
        """
        # Use the 'behavior' parameter override if set (for testing)
        human_state = self.forced_state()

        # Otherwise, derive the state from the fused visual + audio affect
        if human_state is None:
            valence, arousal = self.fuse()
            human_state = (discretize(valence), discretize(arousal))

        # On a state change, restart the behavior clock and publish the new expression
        if human_state != self.human_state:
            self.human_state = human_state
            self.robot_traj = choose_response(human_state, self.pref_weights)
            self.behavior_start = self.now()  # start the new behavior from t = 0
            name, expression, _, _ = RESPONSES[self.robot_traj]
            self.expression_pub.publish(String(data=expression))
            self.get_logger().info('Behavior -> {} (valence={:+d}, arousal={:+d}), expression={}'.format(
                name, *self.robot_traj, expression))

        q_target = response(*self.robot_traj, self.now() - self.behavior_start)
        self.joint_client.send_joint_goal(q_target)

    # For testing
    def forced_state(self):
        """
        :return: (valence, arousal) of the response named by the 'behavior' parameter,
                 or None to respond to the perceived affect
        """
        name = self.get_parameter('behavior').value.strip().lower()
        if not name:
            return None
        if name not in STATES_BY_NAME:
            self.get_logger().warn('Unknown behavior "{}", expected one of: {}'.format(
                name, ', '.join(STATES_BY_NAME)), throttle_duration_sec=5.0)
            return None
        return STATES_BY_NAME[name]

    def fuse(self):
        """
        Combine visual and audio affect scores
        (neutral if no one detected)
        """
        visual = self.visual if self.visual and self.visual.face_detected else None

        # Currently, audio is always detected. Do we want this?
        audio = self.audio if self.audio and self.audio.audio_detected else None
        if visual and audio:
            total = W_AUDIO + W_VISUAL
            return ((W_AUDIO * audio.valence + W_VISUAL * visual.valence) / total,
                    (W_AUDIO * audio.arousal + W_VISUAL * visual.arousal) / total)
        if visual or audio:
            msg = visual or audio
            return msg.valence, msg.arousal
        return 0.0, 0.0


def main(args=None):
    rclpy.init(args=args)
    node = BehaviorControllerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
