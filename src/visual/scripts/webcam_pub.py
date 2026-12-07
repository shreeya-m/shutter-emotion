#!/usr/bin/env python3
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
#for simulation testing only, when connecting to shutter, should not use this. 
def main():
    rclpy.init()
    node = Node("usb_cam_pub")
    pub = node.create_publisher(Image, "/camera/camera/color/image_raw", qos_profile_sensor_data)
    bridge = CvBridge()
    cap = cv2.VideoCapture(0)
    # here could check ls /dev/video* if not in correct feed
    node.get_logger().info(" laptop webcam to /camera/camera/color/image_raw")
    try:
        while rclpy.ok():
            ret, frame = cap.read()
            if not ret:
                continue
            msg = bridge.cv2_to_imgmsg(frame, encoding="bgr8")
            msg.header.stamp = node.get_clock().now().to_msg()
            pub.publish(msg)
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()