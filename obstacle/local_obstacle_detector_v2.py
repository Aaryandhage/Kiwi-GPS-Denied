"""
local_obstacle_detector_v2.py

Same topics as local_obstacle_detector.py (/zed/depth/image_raw in,
/local_planner/decision out) with one change: a second, closer threshold.

  closest < stop_distance     -> 'HOLD: obstacle X.XXm'     (emergency stop)
  closest < caution_distance  -> 'CAUTION: obstacle X.XXm'  (planner should avoid)
  otherwise                   -> 'CLEAR: closest X.XXm'

Why: the original holds whenever anything is inside 2.0 m, so a safety gate
that needs 'CLEAR' can never let the drone move to go around an obstacle.
With two levels the planner can detour in the CAUTION band and the hard stop
stays close in. local_safety_controller_v2.py decides whether CAUTION is
forwarded (off by default).

All thresholds and the image region are ROS parameters.
"""

import numpy as np

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
except ImportError:  # lets classify() be unit tested without ROS
    rclpy = None
    Node = object


def classify(depth, stop=0.8, caution=2.0, region=(0.35, 0.65, 0.35, 0.65),
             min_valid=0.5, percentile=5.0, far_value=25.0):
    """depth: 2D float array in metres. region = (row0, row1, col0, col1) as
    fractions of the image. Returns the decision string.

    +inf means 'no return' (sky or beyond the maximum range): nothing is there, so it
    counts as valid and far (far_value). NaN, -inf and zero or negative depth stay
    INVALID (unreadable or too close), so they still cause 'insufficient valid depth'."""
    h, w = depth.shape
    r0, r1, c0, c1 = region
    patch = depth[int(h * r0):int(h * r1), int(w * c0):int(w * c1)]
    patch = np.where(np.isposinf(patch), np.float32(far_value), patch)
    valid = patch[np.isfinite(patch) & (patch > 0.0)]
    if valid.size < patch.size * min_valid:
        return 'HOLD: insufficient valid depth'
    closest = float(np.percentile(valid, percentile))
    if closest < stop:
        return f'HOLD: obstacle {closest:.2f}m'
    if closest < caution:
        return f'CAUTION: obstacle {closest:.2f}m'
    return f'CLEAR: closest {closest:.2f}m'


class Detector(Node):
    def __init__(self):
        super().__init__('local_obstacle_detector')
        self.declare_parameter('stop_distance', 0.8)
        self.declare_parameter('caution_distance', 2.0)
        self.declare_parameter('percentile', 5.0)
        self.declare_parameter('min_valid_fraction', 0.5)
        self.declare_parameter('far_value', 25.0)       # depth used for +inf (sky / no return)
        self.declare_parameter('region', [0.35, 0.65, 0.35, 0.65])
        self.declare_parameter('stale_timeout', 1.0)

        self.stop = float(self.get_parameter('stop_distance').value)
        self.caution = float(self.get_parameter('caution_distance').value)
        self.percentile = float(self.get_parameter('percentile').value)
        self.min_valid = float(self.get_parameter('min_valid_fraction').value)
        self.far_value = float(self.get_parameter('far_value').value)
        self.region =tuple(float(v) for v in self.get_parameter('region').value)
        self.stale = float(self.get_parameter('stale_timeout').value)
        if self.stop > self.caution:
            self.get_logger().warn('stop_distance > caution_distance; using caution = stop')
            self.caution = self.stop

        self.last_rx = None
        self.decision = None
        self.prefix = None
        self.pub =self.create_publisher(String, '/local_planner/decision', 10)
        self.create_subscription(Image, '/zed/depth/image_raw', self.callback,
                                 qos_profile_sensor_data)
        self.create_timer(0.2, self.watchdog)
        self.publish('HOLD: waiting for depth')

    def publish(self, message):
        self.pub.publish(String(data=message))
        # Log only when the decision type changes (HOLD / CAUTION / CLEAR),
        # not on every distance change.
        prefix = message.split(':')[0]
        if prefix != self.prefix:
            self.get_logger().info(message)
            self.prefix = prefix
        self.decision = message

    def callback(self, msg):
        self.last_rx = self.get_clock().now()
        if msg.encoding != '32FC1':
            self.publish('HOLD: unsupported depth encoding')
            return
        if msg.step < msg.width * 4 or len(msg.data) < msg.step * msg.height:
            self.publish('HOLD: invalid depth image')
            return
        depth = np.ndarray(
            shape=(msg.height, msg.width),
            dtype=np.dtype('>f4' if msg.is_bigendian else '<f4'),
            buffer=msg.data, strides=(msg.step, 4))
        self.publish(classify(depth, self.stop, self.caution, self.region,
                              self.min_valid, self.percentile, self.far_value))

    def watchdog(self):
        if self.last_rx is None:
            self.publish('HOLD: waiting for depth')
        elif (self.get_clock().now() - self.last_rx).nanoseconds > self.stale * 1e9:
            self.publish('HOLD: stale depth')


def main():
    rclpy.init()
    node = Detector()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()