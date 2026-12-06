#!/usr/bin/env python3
"""
Behavior controller: Shutter responds to the human's affect with one of 9 pre-scripted behaviors.
For the milestone, Shutter mirrors the human's affect.

Subscribes to: /affect/visual, /affect/audio, /joint_states
Publishes to: /joint_group_controller/commands, /gaze/expression_index
"""

import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from controller_manager_msgs.srv import ListControllers, SwitchController
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from affect_interfaces.msg import AffectScore, AudioScore, VisualScore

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
JOINT_NAMES = ['joint_1', 'joint_2', 'joint_3', 'joint_4']
VELOCITY_LIMITS = np.array([0.785, 1.571, 1.571, 1.571])  # rad/s
MAX_STEP = 0.9 * VELOCITY_LIMITS / RATE_HZ                # max rad change per tick -> no jerks

# ───────── 9 SCRIPTED RESPONSES ─────────
# 1. Neutral (0,0)
NEUTRAL_BEAT_SEC = 2.3
NEUTRAL_KEYFRAMES = np.array([
    [0.0, -1.11, -0.72, -0.2],      # neutral valence posture
    [0.0, -1.11, -0.7, -0.11],
])
# 2. Sleepy (0,-1)
SLEEPY_BEAT_SEC = 1.7
SLEEPY_KEYFRAMES = np.array([
    [0.0, -1.0, -0.8, -0.2],
    [0.0, -1.06, -0.8, -0.51],
    [0.0, -0.81, -0.54, -0.84],
])
# 3. Depressed (-1,-1)
DEPRESSED_BEAT_SEC = 2.9
DEPRESSED_KEYFRAMES = np.array([
    #  joint_1 joint_2 joint_3 joint_4
    [-0.7, -0.87, -0.77, -0.78],
    [-0.85, -0.87, -0.7, -1.11],
    [-0.37, -0.87, -0.714, -1.045],
])
# 4. Sad (-1,0)
SAD_BEAT_SEC = 1.7
SAD_KEYFRAMES = np.array([
    [-0.49, -0.89, -0.54, -0.8],
    [-0.65, -0.89, -0.54, -0.8],
    [-0.24, -0.78, -0.45, -0.85],
    [-0.24, -0.78, -0.33, -0.85],
    [-0.24, -0.57, -0.49, -0.67],
])
# 5. Scared (-1,+1)
SCARED_BEAT_SEC = 2.6
SCARED_KEYFRAMES = np.array([
    [0.0, -0.99, 0.26, -0.8],
    [0.0, -1.21, -0.68, -0.03],
    [0.0, -0.99, 0.26, -0.8],
])
# 6. Alert (0,+1)
ALERT_BEAT_SEC = 1.1
ALERT_KEYFRAMES = np.array([
    [0.0, -0.25, 0.8, -0.8],
    [0.51, -0.25, 0.8, -0.8],
    [-0.51, -0.25, 0.8, -0.8],
    [0.0, -0.25, 0.8, -0.8],
])
# 7. Calm (+1,-1)
CALM_BEAT_SEC = 2.7
CALM_KEYFRAMES = np.array([
    [0.0, -0.85, -0.58, -0.01],
    [0.03, -1.01, -0.34, -0.34],
    [0.0, -0.85, -0.58, -0.01],
])
# 8. Content (+1,0)
CONTENT_BEAT_SEC = 1.6
CONTENT_KEYFRAMES = np.array([
    [-0.005, -0.23, 0.73, -0.41],
    [-0.005, -0.23, 0.73, -1.06],
])
# 9. Excited (+1,+1)
EXCITED_BEAT_SEC = 1.7
EXCITED_KEYFRAMES = np.array([
    [0.0, -0.26, 0.47, -0.41],
    [-0.7, -0.7, -0.7, 0.6],
    [0.0, -0.26, 0.47, -0.41],
    [0.7, -0.7, -0.7, 0.6],
])

# (seconds per beat, [poses])
RESPONSES = {
    (0, 0):   (NEUTRAL_BEAT_SEC, NEUTRAL_KEYFRAMES),         # neutral
    (0, -1):  (SLEEPY_BEAT_SEC, SLEEPY_KEYFRAMES),          # sleepy
    (-1, -1): (DEPRESSED_BEAT_SEC, DEPRESSED_KEYFRAMES),    # depressed
    (-1, 0):  (SAD_BEAT_SEC, SAD_KEYFRAMES),                # sad
    (-1, 1):  (SCARED_BEAT_SEC, SCARED_KEYFRAMES),          # scared
    (0, 1):   (ALERT_BEAT_SEC, ALERT_KEYFRAMES),            # alert
    (1, -1):  (CALM_BEAT_SEC, CALM_KEYFRAMES),              # calm
    (1, 0):   (CONTENT_BEAT_SEC, CONTENT_KEYFRAMES),        # content
    (1, 1):   (EXCITED_BEAT_SEC, EXCITED_KEYFRAMES),        # excited
}

def response(valence, arousal, t):
    beat_sec, poses = RESPONSES[(valence, arousal)]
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
        self.joint_positions = None     # latest measured joint positions
        self.q = None                   # latest commanded joint positions
        self.state = None               # (valence, arousal) the robot is responding to
        self.behavior_start = None      # time when the current behavior started

        self.cmd_pub = self.create_publisher(Float64MultiArray, '/joint_group_controller/commands', 10)
        self.expression_pub = self.create_publisher(String, '/gaze/expression_index', 10)
        self.create_subscription(VisualScore, '/emotion_visual', self.visual_callback, 10)
        self.create_subscription(AudioScore, '/emotion_audio', self.audio_callback, 10)
        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10)

    def now(self):
        """
        :return: current ROS time in seconds
        """
        return self.get_clock().now().nanoseconds / 1e9

    def visual_callback(self, msg):
    (1, 1):   (EXCITED_BEAT_SEC, EXCITED_KEYFRAMES),        # excited
}

def response(valence, arousal, t):
    beat_sec, poses = RESPONSES[(valence, arousal)]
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
        self.visual = msg

    def audio_callback(self, msg):
        self.audio = msg

    def joint_state_callback(self, msg):
        positions = dict(zip(msg.name, msg.position))
        if all(name in positions for name in JOINT_NAMES):
            self.joint_positions = np.array([positions[name] for name in JOINT_NAMES])

    def start(self):
        """
        Switch to the joint_group_controller, wait for the arm's position, then start the control loop
        """
        self.activate_joint_group_controller()
        self.joint_positions = None  # wait for a /joint_states message sent after the switch
        while rclpy.ok() and self.joint_positions is None:
            self.get_logger().info('Waiting for /joint_states...', throttle_duration_sec=5.0)
            rclpy.spin_once(self, timeout_sec=0.5)

        self.q = self.joint_positions.copy()
        self.create_timer(1.0 / RATE_HZ, self.control_loop)
        self.get_logger().info('Behavior controller started')

    def activate_joint_group_controller(self):
        """
        Switch from the follow_trajectory_controller (active after Shutter's bringup) to the
        joint_group_controller, which accepts a stream of joint positions
        """
        list_client = self.create_client(ListControllers, '/controller_manager/list_controllers')
        switch_client = self.create_client(SwitchController, '/controller_manager/switch_controller')
        list_client.wait_for_service()
        switch_client.wait_for_service()

        while rclpy.ok():
            future = list_client.call_async(ListControllers.Request())
            rclpy.spin_until_future_complete(self, future)
            states = {c.name: c.state for c in future.result().controller}

            if states.get('joint_group_controller') == 'active':
                return

            # Switch once Shutter's bringup has finished spawning both controllers
            if states.get('joint_group_controller') == 'inactive' and \
                    states.get('follow_trajectory_controller') == 'active':
                request = SwitchController.Request()
                request.activate_controllers = ['joint_group_controller']
                request.deactivate_controllers = ['follow_trajectory_controller']
                request.strictness = SwitchController.Request.STRICT
                future = switch_client.call_async(request)
                rclpy.spin_until_future_complete(self, future)
                if future.result().ok:
                    self.get_logger().info('Switched to the joint_group_controller')
                    return

            self.get_logger().info('Waiting for the controllers...', throttle_duration_sec=5.0)
            rclpy.spin_once(self, timeout_sec=0.5)

    def control_loop(self):
        """
        Main loop: affect scores -> state -> behavior -> joint command
        """
        valence, arousal = self.fuse()
        state = (discretize(valence), discretize(arousal))
        if state != self.state:
            self.state = state
            self.behavior_start = self.now()  # start the new behavior from t = 0
            self.get_logger().info('Behavior -> (valence={:+d}, arousal={:+d})'.format(*state))

        # Mirror the human: the robot plays the behavior for the human's own state
        q_target = response(*state, self.now() - self.behavior_start)
        self.q = self.q + np.clip(q_target - self.q, -MAX_STEP, MAX_STEP)
        self.cmd_pub.publish(Float64MultiArray(data=self.q.tolist()))

    def fuse(self):
        """
        Combine visual and audio affect scores
        (neutral if no one detected)
        """
        visual = self.visual if self.visual and self.visual.detected else None
        audio = self.audio if self.audio and self.audio.detected else None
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
        node.start()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
