"""
goal_follower.py   (manual TEST bridge, not part of the planner)

Flies the drone to /metkaeroz/local_goal using MAVROS velocity setpoints
(GUIDED mode, altitude held, yaw held). This closes the loop so that
gps_denied.py's detours actually happen:
FORWARD -> SHIFT_SIDE -> PASS_OBSTACLE -> RETURN_TRACK.

It is a separate test tool. gps_denied.py itself stays planning-only and
/local_planner/safe_cmd_vel stays disconnected from MAVROS.

Safety rules (all enforced here):
  speed capped at 0.4 m/s, slower in CAUTION (caution_speed), proportional near the goal
  decision 'HOLD: obstacle ...'  -> no motion toward the obstacle (forward component
                                    clipped to <= 0); sideways / backward moves still allowed
  any other HOLD (no / stale depth), or decision older than 1 s -> stop
  odometry older than 0.6 s, goal older than 1 s, pose older than 1 s -> stop
  max_time seconds -> stop;   Ctrl+C -> zero velocity

Frames: the goal and odometry are in odom_icp; MAVROS velocity is in ENU. Both
describe the same drone, so the goal direction is first expressed in the drone's
own (forward, left) axes using the odometry yaw, then rotated into ENU with the
MAVROS yaw. No fixed alignment between the two world frames is assumed.

Run (drone hovering in GUIDED mode, gps_denied running):
  python3 goal_follower.py --ros-args -p use_sim_time:=true -p speed:=0.3 -p max_time:=40.0
"""

import math

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
except ImportError:  # lets compute_command() be tested without ROS
    rclpy = None
    Node = object

SPEED_CAP = 0.4


def yaw_from_quaternion(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def compute_command(pos, goal, yaw_odom, yaw_enu, decision, speed=0.3, caution_speed=0.2,
                    tolerance=0.15, gain=0.8):
    """Returns (vx_enu, vy_enu, note). pos/goal are (x, y) in odom_icp."""
    if decision.startswith('HOLD') and not decision.startswith('HOLD: obstacle'):
        return 0.0, 0.0, 'stopped: ' + decision
    dx, dy = goal[0] - pos[0], goal[1] - pos[1]
    dist = math.hypot(dx, dy)
    if dist < tolerance:
        return 0.0, 0.0, 'at goal'
    cap = min(speed, SPEED_CAP)
    if decision.startswith('CAUTION'):
        cap = min(cap, caution_speed)
    v = min(cap, gain * dist)
    # goal direction in the drone's own axes (forward, left), using the odometry yaw
    c, s = math.cos(yaw_odom), math.sin(yaw_odom)
    forward = (dx * c + dy * s) / dist * v
    left = (-dx * s + dy * c) / dist * v
    note = 'following goal'
    if decision.startswith('HOLD: obstacle') and forward > 0.0:
        forward = 0.0                                   # never move toward the obstacle
        note = 'obstacle close: sideways/backward only'
    # drone axes -> ENU using the MAVROS yaw
    ce, se = math.cos(yaw_enu), math.sin(yaw_enu)
    return forward * ce - left * se, forward * se + left * ce, note


def odometry_following(hist, window=3.0, min_expected=0.35, ratio=0.3, max_gap=0.5):
    """hist: list of (t, x, y, commanded_speed), oldest first. Returns (ok, expected, observed).
    expected = distance the commands should have produced over the window;
    observed = how far the odometry says the drone moved. ok is False when the commands
    should have moved the drone clearly but the odometry barely changed (frozen/lost odometry)."""
    if len(hist) < 2 or hist[-1][0] - hist[0][0] < window * 0.8:
        return True, 0.0, 0.0
    # a gap between samples means the follower was holding still (no goal): that time is not motion
    expected = sum(hist[i][3] * min(hist[i + 1][0] - hist[i][0], max_gap)
                   for i in range(len(hist) - 1))
    # path length, not net displacement: flying out and back (a retreat) must still count as moving
    observed = sum(math.hypot(hist[i + 1][1] - hist[i][1], hist[i + 1][2] - hist[i][2])
                   for i in range(len(hist) - 1))
    return (expected < min_expected or observed >= ratio * expected), expected, observed


class GoalFollower(Node):
    def __init__(self):
        super().__init__('goal_follower')
        self.declare_parameter('speed', 0.3)
        self.declare_parameter('caution_speed', 0.2)
        self.declare_parameter('max_time', 40.0)
        self.declare_parameter('startup_wait', 5.0)
        self.declare_parameter('goal_topic', '/metkaeroz/local_goal')
        self.declare_parameter('odom_topic', '/odometry/filtered')
        g = lambda k: self.get_parameter(k).value
        self.speed, self.caution_speed = float(g('speed')), float(g('caution_speed'))
        self.max_time, self.startup_wait = float(g('max_time')), float(g('startup_wait'))

        self.pos = self.yaw_odom = self.odom_frame = None
        self.goal = self.goal_frame = None
        self.yaw_enu = None
        self.decision = None
        self.rx = {'odom': None, 'goal': None, 'pose': None, 'decision': None}
        self.t0 = None
        self.done = False
        self.last_note = None
        self.hist = []

        self.pub = self.create_publisher(TwistStamped, '/mavros/setpoint_velocity/cmd_vel', 10)
        self.create_subscription(Odometry, g('odom_topic'), self.on_odom, 10)
        self.create_subscription(PoseStamped, g('goal_topic'), self.on_goal, 10)
        self.create_subscription(PoseStamped, '/mavros/local_position/pose',
                                 self.on_pose, qos_profile_sensor_data)
        self.create_subscription(String, '/local_planner/decision', self.on_decision, 10)
        self.create_timer(0.1, self.tick)
        self.get_logger().info(f'goal_follower: speed {self.speed} m/s, max {self.max_time} s')

    def stamp(self, key):
        self.rx[key] = self.get_clock().now()

    def age(self, key):
        t = self.rx[key]
        return 1e9 if t is None else (self.get_clock().now() - t).nanoseconds / 1e9

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.pos, self.odom_frame = (p.x, p.y), m.header.frame_id
        self.yaw_odom = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        self.stamp('odom')

    def on_goal(self, m):
        self.goal, self.goal_frame = (m.pose.position.x, m.pose.position.y), m.header.frame_id
        self.stamp('goal')

    def on_pose(self, m):
        q = m.pose.orientation
        self.yaw_enu = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        self.stamp('pose')

    def on_decision(self, m):
        self.decision = m.data
        self.stamp('decision')

    def command(self, vx, vy):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.twist.linear.x, msg.twist.linear.y = vx, vy
        return msg

    def stop(self, reason):
        self.get_logger().info(f'STOP ({reason})')
        self.done = True
        for _ in range(10):
            self.pub.publish(self.command(0.0, 0.0))
        rclpy.shutdown()

    def tick(self):
        if self.done:
            return
        have_all = all(self.rx[k] is not None for k in self.rx)
        if not have_all:
            if self.t0 is None:
                self.t0 = self.get_clock().now()
            if (self.get_clock().now() - self.t0).nanoseconds / 1e9 > self.startup_wait:
                missing = [k for k, v in self.rx.items() if v is None]
                return self.stop(f'no data from: {missing}')
            self.pub.publish(self.command(0.0, 0.0))       # hold still while waiting
            return
        if self.t0 is None:
            self.t0 = self.get_clock().now()
        if (self.get_clock().now() - self.t0).nanoseconds / 1e9 > self.max_time:
            return self.stop('max_time reached')
        if self.age('odom') > 0.6:
            return self.stop('odometry stale')
        if self.age('goal') > 1.0:
            # The planner publishes no goal while it is in HOLD. Hold still and wait for it
            # (a fresh goal resumes the flight); max_time still ends the run.
            if self.last_note != 'waiting':
                self.get_logger().info('no fresh goal: holding still (planner in HOLD, or gps_denied not running)')
                self.last_note = 'waiting'
            self.hist = []
            self.pub.publish(self.command(0.0, 0.0))
            return
        if self.age('pose') > 1.0:
            return self.stop('MAVROS pose stale')
        if self.age('decision') > 1.0:
            return self.stop('decision stale (is the detector running?)')
        if self.goal_frame != self.odom_frame:
            return self.stop(f'frame mismatch: goal {self.goal_frame} vs odom {self.odom_frame}')
        vx, vy, note = compute_command(self.pos, self.goal, self.yaw_odom, self.yaw_enu,
                                       self.decision, self.speed, self.caution_speed)
        if note != self.last_note:
            self.get_logger().info(f'{note}   [{self.decision}]')
            self.last_note = note
        # Guard: if the commands should have moved the drone but the odometry did not follow, stop.
        t = self.get_clock().now().nanoseconds / 1e9
        self.hist.append((t, self.pos[0], self.pos[1], math.hypot(vx, vy)))
        self.hist = [h for h in self.hist if t - h[0] <= 3.0]
        ok, expected, observed = odometry_following(self.hist)
        if not ok:
            return self.stop(f'odometry not following: commands should have moved about {expected:.2f} m '
                             f'but odometry moved {observed:.2f} m (frozen or lost?)')
        self.pub.publish(self.command(vx, vy))


def main():
    rclpy.init()
    node = GoalFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            for _ in range(10):
                node.pub.publish(node.command(0.0, 0.0))
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()