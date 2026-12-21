#!/usr/bin/env python3
"""Fixes the Gazebo ZED left camera info.

Reads  /zed/left/camera_info
Writes /zed/left/camera_info_fixed  (frame zed_left_camera_frame_optical, clean P matrix)
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CameraInfo

FRAME = 'zed_left_camera_frame_optical'


class ZedCameraInfoFix(Node):
    def __init__(self):
        super().__init__('zed_camera_info_fix')
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                         reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(CameraInfo, '/zed/left/camera_info_fixed', qos)
        self.create_subscription(CameraInfo, '/zed/left/camera_info', self.on_info, qos)

    def on_info(self, msg):
        fixed = CameraInfo()
        fixed.header = msg.header          # keep the Gazebo timestamp
        fixed.header.frame_id = FRAME
        fixed.height, fixed.width = msg.height, msg.width
        fixed.distortion_model = msg.distortion_model
        fixed.d, fixed.k, fixed.r = list(msg.d), list(msg.k), list(msg.r)
        fixed.binning_x, fixed.binning_y, fixed.roi = msg.binning_x, msg.binning_y, msg.roi
        fx, fy, cx, cy = msg.k[0], msg.k[4], msg.k[2], msg.k[5]
        fixed.p = [fx, 0.0, cx, 0.0,
                   0.0, fy, cy, 0.0,
                   0.0, 0.0, 1.0, 0.0]
        self.pub.publish(fixed)


def main():
    rclpy.init()
    node = ZedCameraInfoFix()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
