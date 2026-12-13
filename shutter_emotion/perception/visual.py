#!/usr/bin/env python3
import os
from collections import deque
import cv2
import numpy as np
import torch
import torch.nn as nn
from torchvision import models
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from affect_interfaces.msg import VisualScore
from facenet_pytorch import MTCNN
from PIL import Image as PILImage

class ResNet50OMGVisualVA(nn.Module):
    def __init__(self, dropout=0.3): #will need to change this soon after retraining
        super().__init__()
        self.backbone = models.resnet50(weights=None)
        in_features = self.backbone.fc.in_features
        self.backbone.fc = nn.Identity()
        self.va_head = nn.Sequential(nn.Dropout(p=dropout),
            nn.Linear(in_features, 256),
            nn.GELU(),
            nn.Dropout(p=dropout * 0.7),
            nn.Linear(256, 2),
            nn.Tanh(),)
    def forward(self, x):
        return self.va_head(self.backbone(x))

def get_checkpoint_path():
    return os.path.join(get_package_share_directory('shutter_emotion'), 'models', 'resnet50_omg_visual_va_polarity_balanced_2.pth')
    # return os.path.join(get_package_share_directory('shutter_emotion'), 'models', 'resnet50_omg_visual_va_polarity_balanced_2.pth')


class VisualNode(Node):
    def __init__(self):
        super().__init__("visual")
        default_ckpt = get_checkpoint_path()
        #camera topic needs to change with shutter, instead of /camer/camera/color/image_raw, should be wahtever the topic is for the shutter camera
        # shutter camera = same topic, no need to chnage!!
        self.declare_parameter("camera_topic", "/camera/camera/color/image_raw")
        self.declare_parameter("output_topic", "/emotion_visual")
        self.declare_parameter("debug_topic", "/face/debug_image")
        self.declare_parameter("window_sec", 2.0)
        # change hz?
        self.declare_parameter("publish_hz", 10.0)
        self.declare_parameter("model_path", default_ckpt)
        #adding biased parameters for valence and arousal because ranges differ form OMG emotion to the actual audio ranges, this is to normalize the output for preference learning.
# prev biased params
        # self.declare_parameter("valence_bias", -0.22)
        # self.declare_parameter("arousal_bias", 0.08)
        # self.declare_parameter("valence_gain", 2.2)
        # self.declare_parameter("arousal_gain", 2.0)
        # self.declare_parameter("valence_bias", -0.20)
        # self.declare_parameter("arousal_bias", -0.42)
        # self.declare_parameter("valence_gain", 2.2)
        # self.declare_parameter("arousal_gain", 1.5)
        # currently working well, might need change though
        # self.declare_parameter("valence_bias", -0.20)
        # self.declare_parameter("arousal_bias", -0.15)
        # self.declare_parameter("valence_gain", 3.8)
        # self.declare_parameter("arousal_gain", 2.0)
        self.declare_parameter("valence_bias", -0.20)
        self.declare_parameter("arousal_bias", 0.08)
        self.declare_parameter("valence_gain", 2.2)
        self.declare_parameter("arousal_gain", 2.0)
        cam_topic = self.get_parameter("camera_topic").value
        out_topic = self.get_parameter("output_topic").value
        debug_topic = self.get_parameter("debug_topic").value
        self.window_sec = float(self.get_parameter("window_sec").value)
        publish_hz = float(self.get_parameter("publish_hz").value)
        ckpt_path = self.get_parameter("model_path").value
        self.v_bias = float(self.get_parameter("valence_bias").value)
        self.a_bias = float(self.get_parameter("arousal_bias").value)
        self.v_gain = float(self.get_parameter("valence_gain").value)
        self.a_gain = float(self.get_parameter("arousal_gain").value)
        print(f"checkpoint exists {os.path.exists(ckpt_path)} ({ckpt_path})")
        self.device = torch.device("cpu") #using cpu right now because cuda errored
        self.model = ResNet50OMGVisualVA(dropout=0.3).to(self.device)
        state = torch.load(ckpt_path, map_location=self.device, weights_only=True)
        self.model.load_state_dict(state, strict=True)
        self.model.eval()
        print(f"making sure model loaded on {self.device} head {tuple(state['va_head.4.weight'].shape)}")
        self.detector = MTCNN(keep_all=False, device=self.device)
    #debating keeping MTCNN
        self.bridge = CvBridge()
        self.buffer = deque()
        self.face_present = False
        self.mean = np.array([0.485, 0.456, 0.406], dtype=np.float32)
        self.std = np.array([0.229, 0.224, 0.225], dtype=np.float32)
        self.pub = self.create_publisher(VisualScore, out_topic, 10)
        self.debug_pub = self.create_publisher(Image, debug_topic, 10)
        self.sub = self.create_subscription(Image, cam_topic, self.image_callback, qos_profile_sensor_data)
        self.timer = self.create_timer(1.0 / publish_hz, self.publish_emotion)
        print(f"visual ready from {cam_topic} to {out_topic}")
        self._got_first_frame = False
        self._pub_count = 0

    def _stamp_to_sec(self, msg): #msg is an image
        stamp = msg.header.stamp
        if stamp.sec == 0 and stamp.nanosec == 0:
            return self.get_clock().now().nanoseconds * 1e-9
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def _evict_old(self, latest_sec: float):
        cutoff = latest_sec - self.window_sec
        while self.buffer and self.buffer[0][0] < cutoff:
            self.buffer.popleft()
# face is not being showcase
    def find_face_box(self, frame_rgb: np.ndarray):
        h_img, w_img = frame_rgb.shape[:2]
        boxes, _ = self.detector.detect(frame_rgb)
        if boxes is None or len(boxes) == 0:
            return None
        areas = (boxes[:, 2] - boxes[:, 0]) * (boxes[:, 3] - boxes[:, 1])
        x1, y1, x2, y2 = boxes[int(np.argmax(areas))]
        w, h= x2 - x1, y2 - y1 #lots of cropping
        x1 = max(0, int(x1 - 0.12 * w))
        y1 = max(0, int(y1 - 0.15 * h))
        x2 = min(w_img, int(x2 + 0.12 * w))
        y2 = min(h_img, int(y2 + 0.15 * h))
        if x2<= x1 + 20 or y2 <= y1 + 20:
            return None
        return (x1, y1, x2, y2)

    @torch.inference_mode()
    def image_callback(self, msg: Image):
        if not self._got_first_frame:
            print(f"making sure first frame received: {msg.width}x{msg.height}")
            self._got_first_frame = True
        frame_bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        frame_rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
        box = self.find_face_box(frame_rgb)
        if box is None :# no face found, reset buffer
            self.face_present = False
            self.buffer.clear()
            return
        self.face_present = True
        x1, y1, x2, y2 = box
        crop_pil = PILImage.fromarray(frame_rgb[y1:y2, x1:x2]).resize((224, 224), PILImage.BILINEAR)
        rgb = np.asarray(crop_pil, dtype=np.float32) / 255.0
        norm =(rgb - self.mean) / self.std
        tensor = torch.from_numpy(norm.transpose(2, 0, 1)).unsqueeze(0).to(self.device)
        va = self.model(tensor).squeeze(0).cpu().tolist()
        v = float(np.clip((va[0] - self.v_bias) * self.v_gain, -1.0, 1.0))
        a = float(np.clip((va[1] - self.a_bias) * self.a_gain, -1.0, 1.0))
        t_sec = self._stamp_to_sec(msg)
        self.buffer.append((t_sec, v, a))
        self._evict_old(t_sec)

    def publish_emotion(self):
        out = VisualScore()
        if not self.face_present or not self.buffer:
            out.face_detected = False
            out.valence = 0.0
            out.arousal = 0.0
        else:
            latest_t = self.buffer[-1][0]
            self._evict_old(latest_t)
            # trying to get an even more accurate version...
            # now = self.get_clock().now().nanoseconds * 1e-9
            # self._evict_old(now)
            out.face_detected = True
            out.valence = round(float(np.clip(np.mean([x[1] for x in self.buffer]), -1.0, 1.0)), 4)
            out.arousal = round(float(np.clip(np.mean([x[2] for x in self.buffer]), -1.0, 1.0)), 4)
        # the speed at which its printing out is capped here using % but use uncommented out version for true val
        self.pub.publish(out)
        self._pub_count += 1
        if self._pub_count == 1 or self._pub_count % 5 == 0:
            print(f"{self.pub.topic_name} (#{self._pub_count}): face_detected={out.face_detected}, v={out.valence}, a={out.arousal}")
        # self.pub.publish(out)
        # self._pub_count += 1
        # print(f"/emotion_visual NEW (#{self._pub_count}): face_detected={out.face_detected}, v={out.valence}, a={out.arousal}")


def main(args=None):
    rclpy.init(args=args)
    node = VisualNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
if __name__ == "__main__":
    main()
