"""
dev_odometry.py  (development pose source, NOT GPS-denied)

Takes the simulator pose from MAVROS and publishes it where the planner expects it:
    /odometry/filtered   (nav_msgs/Odometry, frame odom_icp -> base_link)
    TF odom_icp -> base_link
The position is shifted so the first message is (0, 0, 0).
Later the VIO node replaces this one with the same topic, frames and TF.

Only one node may publish the odom_icp -> base_link TF, so do not run
icp_odometry or the EKF with it.

Run:  python3 dev_odometry.py --ros-args -p use_sim_time:=true
"""
try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import TransformStamped
    from tf2_ros import TransformBroadcaster
except ImportError:  # lets the helper be tested without ROS
    rclpy = None
    Node = object

SOURCE_TOPIC = '/mavros/local_position/odom'
OUTPUT_TOPIC = '/odometry/filtered'
ODOM_FRAME = 'odom_icp'
BASE_FRAME = 'base_link'


def relative_position(p, origin):
    """Position p shifted so that origin becomes (0, 0, 0)."""
    return (p[0] - origin[0], p[1] - origin[1], p[2] - origin[2])


class DevOdometry(Node):
    def __init__(self):
        super().__init__('dev_odometry')
        self.origin = None
        self.pub = self.create_publisher(Odometry, OUTPUT_TOPIC, 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Odometry, SOURCE_TOPIC, self.on_odom, qos_profile_sensor_data)
        self.get_logger().warn('DEV ODOMETRY: pose comes from the simulator, not GPS-denied.')

    def on_odom(self, m):
        p = m.pose.pose.position
        if self.origin is None:
            self.origin = (p.x, p.y, p.z)
            self.get_logger().info(f'origin set at {self.origin}')
        x, y, z = relative_position((p.x, p.y, p.z), self.origin)

        out = Odometry()
        out.header.stamp = m.header.stamp
        out.header.frame_id = ODOM_FRAME
        out.child_frame_id = BASE_FRAME
        out.pose = m.pose
        out.pose.pose.position.x, out.pose.pose.position.y, out.pose.pose.position.z = x, y, z
        out.twist = m.twist
        self.pub.publish(out)

        t = TransformStamped()
        t.header.stamp = m.header.stamp
        t.header.frame_id = ODOM_FRAME
        t.child_frame_id = BASE_FRAME
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
        t.transform.rotation = m.pose.pose.orientation
        self.tf.sendTransform(t)


def main():
    rclpy.init()
    node = DevOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
