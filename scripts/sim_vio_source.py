#!/usr/bin/env python3
"""
sim_vio_source.py  (SIMULATION ONLY)  -  stands in for the ZED VIO.

Reads the true drone pose from Gazebo and publishes it to /mavros/vision_pose/pose,
the same topic the real ZED vision bridge feeds on hardware. Optional noise.
The first pose is shifted to (0, 0, 0).

Needs this extra line in the ros_gz_bridge command:
  '/world/iris_arducopter_runway/pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'

Run:  python3 sim_vio_source.py --ros-args -p use_sim_time:=true
"""
import random

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from tf2_msgs.msg import TFMessage


class SimVioSource(Node):
    def __init__(self):
        super().__init__('sim_vio_source')
        self.declare_parameter('model', 'iris_with_zed2i')
        self.declare_parameter('noise_xyz', 0.0)       # metres, 1 sigma
        self.declare_parameter('rate', 30.0)           # Hz, output rate
        g = lambda k: self.get_parameter(k).value
        self.model, self.noise = str(g('model')), float(g('noise_xyz'))
        self.period = 1.0 / float(g('rate'))
        self.last = -1.0
        self.origin = None
        self.pub = self.create_publisher(PoseStamped, '/mavros/vision_pose/pose', 10)
        self.create_subscription(TFMessage, '/world/iris_arducopter_runway/pose/info',
                                 self.on_poses, qos_profile_sensor_data)
        self.get_logger().warn('SIM VIO SOURCE: uses Gazebo truth as the vision position.')

    def on_poses(self, msg):
        for t in msg.transforms:
            if t.child_frame_id != self.model:
                continue
            now = self.get_clock().now().nanoseconds * 1e-9
            if now - self.last < self.period:
                return
            self.last = now
            tr = t.transform.translation
            if self.origin is None:
                self.origin = (tr.x, tr.y, tr.z)
                self.get_logger().info(f'origin set at {self.origin}')
            n = lambda: random.gauss(0.0, self.noise) if self.noise > 0 else 0.0
            out = PoseStamped()
            out.header.stamp = self.get_clock().now().to_msg()
            out.header.frame_id = 'map'
            out.pose.position.x = tr.x - self.origin[0] + n()
            out.pose.position.y = tr.y - self.origin[1] + n()
            out.pose.position.z = tr.z - self.origin[2] + n()
            out.pose.orientation = t.transform.rotation
            self.pub.publish(out)
            return


def main():
    rclpy.init()
    node = SimVioSource()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
