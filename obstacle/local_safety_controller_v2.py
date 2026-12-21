"""
local_safety_controller_v2.py

Same gate as local_safety_controller.py (decision + fresh MPC command ->
/local_planner/safe_cmd_vel, zero twist otherwise) with two parameters:

  forward_on_caution  default False  -> identical behaviour to the original:
                      only 'CLEAR:' forwards the MPC command.
                      True -> 'CAUTION:' also forwards (use only once a local
                      planner is steering around the obstacle).
  expected_frame      default 'odom' -> frame_id the MPC command must carry.
                      Your stack uses odom_icp; set it when MPC is wired in.

Keep /local_planner/safe_cmd_vel disconnected from MAVROS until this has been
tested in simulation with the planner in the loop.
"""

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import TwistStamped
    from std_msgs.msg import String
except ImportError:  # lets gate() be unit tested without ROS
    rclpy = None
    Node = object


def gate(decision, decision_fresh, mpc_fresh, mpc_frame, expected_frame,
         forward_on_caution=False):
    """Returns (forward: bool, status: str)."""
    allowed = ('CLEAR:', 'CAUTION:') if forward_on_caution else ('CLEAR:',)
    if not (decision_fresh and decision.startswith(allowed)):
        return False, 'HOLD: obstacle, invalid or stale depth decision'
    if not mpc_fresh:
        return False, 'HOLD: missing or stale MPC command'
    if mpc_frame != expected_frame:
        return False, 'HOLD: unexpected MPC command frame'
    status = 'CLEAR: forwarding MPC'
    if decision.startswith('CAUTION:'):
        status = 'CAUTION: forwarding MPC'
    return True, status


class SafetyController(Node):
    def __init__(self):
        super().__init__('local_safety_controller')
        self.declare_parameter('forward_on_caution', False)
        self.declare_parameter('expected_frame', 'odom')
        self.forward_on_caution = bool(self.get_parameter('forward_on_caution').value)
        self.expected_frame = str(self.get_parameter('expected_frame').value)

        self.decision = 'HOLD'
        self.decision_time = None
        self.mpc_cmd = None
        self.mpc_time = None
        self.last_status = None

        self.create_subscription(String, '/local_planner/decision',
                                 self.decision_callback, 10)
        self.create_subscription(TwistStamped, '/mpc_test/cmd_vel',
                                 self.mpc_callback, qos_profile_sensor_data)
        self.pub = self.create_publisher(TwistStamped, '/local_planner/safe_cmd_vel', 10)
        self.create_timer(0.1, self.update)
        self.get_logger().info(
            f'forward_on_caution={self.forward_on_caution}, '
            f'expected_frame={self.expected_frame}')

    def decision_callback(self, msg):
        self.decision = msg.data
        self.decision_time = self.get_clock().now()

    def mpc_callback(self, msg):
        self.mpc_cmd = msg
        self.mpc_time = self.get_clock().now()

    def fresh(self, timestamp):
        return (timestamp is not None and
                0 <= (self.get_clock().now() - timestamp).nanoseconds < 500_000_000)

    def update(self):
        now = self.get_clock().now()
        cmd = TwistStamped()
        cmd.header.stamp = now.to_msg()
        cmd.header.frame_id = self.expected_frame

        forward, status = gate(
            self.decision, self.fresh(self.decision_time), self.fresh(self.mpc_time),
            self.mpc_cmd.header.frame_id if self.mpc_cmd is not None else '',
            self.expected_frame, self.forward_on_caution)
        if forward:
            cmd.twist = self.mpc_cmd.twist

        if status != self.last_status:
            self.get_logger().info(status)
            self.last_status = status
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = SafetyController()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
