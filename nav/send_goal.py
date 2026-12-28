#!/usr/bin/env python3
"""
send_goal.py - give the running nav_mission a goal from the terminal.

  python3 nav/send_goal.py X Y Z        e.g.  python3 nav/send_goal.py 10 0 1.5

X, Y: metres from the start point (local frame: x = east, y = north). Z: height above the start in metres.
Publishes to /nav/goal for 1 second (so the mission node surely receives it), then exits.
"""
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped


def main():
    if len(sys.argv) != 4:
        sys.exit('usage: python3 nav/send_goal.py X Y Z     (metres; Z = height above the start)')
    x, y, z = (float(a) for a in sys.argv[1:4])
    rclpy.init()
    node = rclpy.create_node('send_goal')
    pub = node.create_publisher(PoseStamped, '/nav/goal', 10)
    msg = PoseStamped()
    msg.header.frame_id = 'map'
    msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = x, y, z
    msg.pose.orientation.w = 1.0
    t_end = time.monotonic() + 1.0
    while time.monotonic() < t_end:
        msg.header.stamp = node.get_clock().now().to_msg()
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.1)
    print(f'goal sent: x {x}, y {y}, z {z}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
