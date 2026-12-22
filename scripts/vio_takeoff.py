#!/usr/bin/env python3
"""
vio_takeoff.py  -  GPS-free takeoff, hold, land.  Same script for simulation and hardware.

It only talks to MAVROS. It never reads GPS. The position must come from the vision
source (ZED VIO on hardware, sim_vio_source.py in simulation) feeding
/mavros/vision_pose/pose, with the EKF3 external-nav parameters from vio_gps_denied.parm.

Steps:  WAIT -> ORIGIN -> MODE -> ARM -> TAKEOFF -> HOLD -> LAND -> DONE
Safety: any bad reading makes it switch to LAND. If the pilot changes the mode with the
        RC, the script stops commanding and does nothing more.
        Ctrl+C, a closed terminal or lost SSH (SIGHUP), SIGTERM, or any error in the script
        also switches to LAND (and retries until the mode really is LAND).
        It cannot help if MAVROS or the Jetson itself dies: that needs the flight controller's
        own failsafes (see docs/14-failsafe.md).

Result: prints RESULT: PASS or FAIL and exits 0 or 1. Optional log_csv appends one line.
Dry run (default) checks the readings and prints the plan. It sends NOTHING to the drone.

Simulation, 5 m:
  python3 vio_takeoff.py --ros-args -p use_sim_time:=true -p target:=5.0 -p dry_run:=false
Hardware, first flight 1 m (raise step by step: 1, 2, 3, 5):
  python3 vio_takeoff.py --ros-args -p target:=1.0 -p dry_run:=false
"""
import math
import signal
import sys
import time
import traceback

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import PoseStamped
    from geographic_msgs.msg import GeoPointStamped
    from mavros_msgs.msg import State
    from mavros_msgs.srv import SetMode, CommandBool, CommandTOL
except ImportError:  # lets the helpers be tested without ROS
    rclpy = None
    Node = object


def horizontal_drift(p, origin):
    """Distance in the XY plane between position p and origin."""
    return math.hypot(p[0] - origin[0], p[1] - origin[1])


def limit_breach(z_rel, drift, target, pose_age, max_over, max_drift, pose_timeout):
    """Return the reason to abort, or None if all readings are inside the limits."""
    if pose_age > pose_timeout:
        return f'vision pose is stale ({pose_age:.2f} s)'
    if z_rel > target + max_over:
        return f'too high: {z_rel:.2f} m, limit {target + max_over:.2f} m'
    if drift > max_drift:
        return f'XY drift {drift:.2f} m, limit {max_drift:.2f} m'
    return None


def hold_verdict(zs, drifts, target, alt_tol, drift_tol):
    """Judge the hold: (ok, z_min, z_max, drift_max). Heights are relative to the start."""
    if not zs:
        return False, 0.0, 0.0, 0.0
    zmin, zmax, dmax = min(zs), max(zs), max(drifts)
    ok = zmin >= target - alt_tol and zmax <= target + alt_tol and dmax <= drift_tol
    return ok, zmin, zmax, dmax


class VioTakeoff(Node):
    def __init__(self):
        super().__init__('vio_takeoff')
        d = self.declare_parameter
        d('target', 1.0)            # metres above the start point
        d('hold', 20.0)             # seconds to hold at the target
        d('dry_run', True)
        d('tolerance', 0.3)         # "reached" when within this many metres of target
        d('max_over', 0.7)          # abort if higher than target + this
        d('max_drift', 1.5)         # abort if XY drift from the hold point is bigger
        d('pose_timeout', 0.5)      # abort if no pose for this many seconds
        d('min_pose_rate', 10.0)    # Hz needed before arming
        d('climb_speed_min', 0.3)   # m/s, used only to size the takeoff timeout
        d('origin_lat', 28.6139)    # EKF origin. Any valid value works indoors
        d('origin_lon', 77.2090)
        d('origin_alt', 216.0)
        d('pass_alt', 0.3)          # PASS if the hold stays within target +/- this
        d('pass_drift', 0.5)        # PASS if XY drift in the hold stays below this
        d('log_csv', '')            # file to append one result line to (empty = none)
        g = lambda k: self.get_parameter(k).value
        self.target, self.hold = float(g('target')), float(g('hold'))
        self.dry = bool(g('dry_run'))
        self.tol, self.max_over = float(g('tolerance')), float(g('max_over'))
        self.max_drift, self.pose_timeout = float(g('max_drift')), float(g('pose_timeout'))
        self.min_rate, self.vmin = float(g('min_pose_rate')), float(g('climb_speed_min'))
        self.origin_geo = (float(g('origin_lat')), float(g('origin_lon')), float(g('origin_alt')))

        self.state = State()
        self.pose = None
        self.pose_times = []
        self.phase = 'WAIT'
        self.t_phase = self.now()
        self.ok_since = None
        self.z0 = None
        self.hold_pt = None
        self.hold_q = None
        self.pending = None
        self.origin_sent = 0
        self.last_warn = time.monotonic() + 3.0   # first status line after about 8 s
        self.done = False
        self.zs, self.drifts = [], []
        self.hold_ok = None
        self.stats = (0.0, 0.0, 0.0)
        self.pass_alt, self.pass_drift = float(g('pass_alt')), float(g('pass_drift'))
        self.log_csv = str(g('log_csv'))

        self.create_subscription(State, '/mavros/state', self.on_state, 10)
        self.create_subscription(PoseStamped, '/mavros/local_position/pose', self.on_pose,
                                 qos_profile_sensor_data)
        self.pub_sp = self.create_publisher(PoseStamped, '/mavros/setpoint_position/local', 10)
        self.pub_origin = self.create_publisher(GeoPointStamped,
                                                '/mavros/global_position/set_gp_origin', 10)
        self.cli_mode = self.create_client(SetMode, '/mavros/set_mode')
        self.cli_arm = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.cli_tkoff = self.create_client(CommandTOL, '/mavros/cmd/takeoff')
        self.create_timer(0.05, self.tick)
        self.log(f'target {self.target} m, hold {self.hold} s, dry_run={self.dry}')

    # ---------- helpers ----------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def log(self, m):
        self.get_logger().info(m)

    def on_state(self, m):
        self.state = m

    def on_pose(self, m):
        self.pose = m
        t = self.now()
        self.pose_times = [x for x in self.pose_times if t - x < 2.0] + [t]

    def pose_rate(self):
        return len(self.pose_times) / 2.0

    def pose_age(self):
        return 1e9 if not self.pose_times else self.now() - self.pose_times[-1]

    def xyz(self):
        p = self.pose.pose.position
        return (p.x, p.y, p.z)

    def go(self, phase):
        self.log(f'--> {phase}')
        self.phase, self.t_phase, self.pending = phase, self.now(), None

    def in_phase(self):
        return self.now() - self.t_phase

    def call(self, client, req):
        self.pending = client.call_async(req)

    def abort(self, reason):
        self.get_logger().error(f'ABORT: {reason}')
        self.hold_ok = False
        if self.state.armed and not self.dry:
            self.call(self.cli_mode, SetMode.Request(custom_mode='LAND'))
            self.go('LAND')
        else:
            self.finish()

    def finish(self):
        self.done = True
        if not self.dry:
            zmin, zmax, dmax = self.stats
            res = 'PASS' if self.hold_ok else 'FAIL'
            self.log(f'RESULT: {res}  target {self.target} m  z {zmin:.2f}..{zmax:.2f} m  '
                     f'max drift {dmax:.2f} m')
            if self.log_csv:
                with open(self.log_csv, 'a') as f:
                    f.write(f'{time.strftime("%H:%M:%S")},{self.target},{res},'
                            f'{zmin:.3f},{zmax:.3f},{dmax:.3f}\n')
        self.log('finished')

    # ---------- main loop ----------
    def tick(self):
        if self.done:
            return
        if self.phase in ('TAKEOFF', 'HOLD'):
            if not self.state.connected:
                return self.abort('MAVROS lost the flight controller')
            if self.state.mode != 'GUIDED':
                self.get_logger().warn(f'mode is now {self.state.mode}: pilot took control, script stops')
                return self.finish()
            z_rel = self.xyz()[2] - self.z0
            drift = horizontal_drift(self.xyz(), self.hold_pt or self.start_xy)
            why = limit_breach(z_rel, drift, self.target, self.pose_age(),
                               self.max_over, self.max_drift, self.pose_timeout)
            if why:
                return self.abort(why)
        getattr(self, 'ph_' + self.phase.lower())()

    def ph_wait(self):
        ok = (self.state.connected and self.pose is not None
              and self.pose_rate() >= self.min_rate and self.pose_age() < 0.3
              and abs(self.xyz()[2]) < 1.0 and not self.state.armed)
        if not ok:
            self.ok_since = None
            if time.monotonic() - self.last_warn > 5.0:
                self.last_warn = time.monotonic()
                self.get_logger().warn(
                    f'waiting: connected={self.state.connected} armed={self.state.armed} '
                    f'pose_rate={self.pose_rate():.1f} Hz (need {self.min_rate})')
            return
        self.ok_since = self.ok_since or self.now()
        if self.now() - self.ok_since < 3.0:
            return
        self.log(f'readings good: pose {self.pose_rate():.1f} Hz, z {self.xyz()[2]:.2f} m')
        if self.dry:
            self.log(f'DRY RUN OK. Would set origin, GUIDED, arm, take off {self.target} m, '
                     f'hold {self.hold} s, land. Nothing was sent.')
            return self.finish()
        self.go('ORIGIN')

    def ph_origin(self):
        m = GeoPointStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.position.latitude, m.position.longitude, m.position.altitude = self.origin_geo
        self.pub_origin.publish(m)
        self.origin_sent += 1
        if self.origin_sent >= 30:   # 1.5 s of repeats
            self.go('MODE')

    def ph_mode(self):
        if self.pending is None:
            if not self.cli_mode.service_is_ready():
                return
            self.call(self.cli_mode, SetMode.Request(custom_mode='GUIDED'))
        elif self.state.mode == 'GUIDED':
            self.go('ARM')
        elif self.in_phase() > 5.0:
            self.abort('could not switch to GUIDED')

    def ph_arm(self):
        if self.pending is None:
            self.call(self.cli_arm, CommandBool.Request(value=True))
        elif self.state.armed:
            self.z0 = self.xyz()[2]
            self.start_xy = self.xyz()
            self.go('TAKEOFF')
            self.call(self.cli_tkoff, CommandTOL.Request(altitude=self.target))
        elif self.pending.done() and not self.pending.result().success:
            self.get_logger().error('arming refused. Check the pre-arm messages in MAVProxy.')
            self.finish()
        elif self.in_phase() > 10.0:
            self.get_logger().error('arming did not happen in 10 s. Check MAVProxy.')
            self.finish()

    def ph_takeoff(self):
        z_rel = self.xyz()[2] - self.z0
        if z_rel >= self.target - self.tol:
            self.hold_pt = self.xyz()
            self.hold_q = self.pose.pose.orientation
            self.log(f'reached {z_rel:.2f} m, holding')
            return self.go('HOLD')
        if self.in_phase() > self.target / self.vmin + 20.0:
            self.abort(f'takeoff too slow, only {z_rel:.2f} m')

    def ph_hold(self):
        self.zs.append(self.xyz()[2] - self.z0)
        self.drifts.append(horizontal_drift(self.xyz(), self.hold_pt))
        sp = PoseStamped()
        sp.header.stamp = self.get_clock().now().to_msg()
        sp.header.frame_id = 'map'
        sp.pose.position.x, sp.pose.position.y = self.hold_pt[0], self.hold_pt[1]
        sp.pose.position.z = self.z0 + self.target
        sp.pose.orientation = self.hold_q
        self.pub_sp.publish(sp)
        if self.in_phase() >= self.hold:
            ok, zmin, zmax, dmax = hold_verdict(self.zs, self.drifts, self.target,
                                                self.pass_alt, self.pass_drift)
            self.hold_ok, self.stats = ok, (zmin, zmax, dmax)
            self.log('hold finished, landing')
            self.call(self.cli_mode, SetMode.Request(custom_mode='LAND'))
            self.go('LAND')

    def ph_land(self):
        if not self.state.armed and self.in_phase() > 2.0:
            self.log('landed and disarmed')
            self.finish()
        elif self.in_phase() > self.target / self.vmin + 40.0:
            self.get_logger().error('landing is taking long. Use the RC.')
            self.finish()

    def ph_done(self):
        pass


def emergency_land(node, reason):
    """Switch to LAND no matter how the script is ending. Retries until the mode is LAND.

    Only acts if this script is really flying: not a dry run, the drone is armed and still
    in GUIDED. If the pilot already took another mode, it does not touch it.
    """
    node.done = True                     # stops the tick loop from sending anything else
    if node.dry:
        return
    try:
        if not (node.state.armed and node.state.mode in ('GUIDED', 'LAND')):
            print(f'[vio_takeoff] {reason}: not armed in GUIDED, nothing to land', flush=True)
            return
        print(f'[vio_takeoff] {reason}: switching to LAND', flush=True)
        for _ in range(8):
            if node.state.mode == 'LAND':
                print('[vio_takeoff] mode is LAND, the flight controller is landing', flush=True)
                return
            fut = node.cli_mode.call_async(SetMode.Request(custom_mode='LAND'))
            rclpy.spin_until_future_complete(node, fut, timeout_sec=1.0)
            for _ in range(5):           # let the new /mavros/state arrive
                rclpy.spin_once(node, timeout_sec=0.1)
        if node.state.mode == 'LAND':
            print('[vio_takeoff] mode is LAND, the flight controller is landing', flush=True)
            return
    except Exception as e:               # never hide the real problem behind a second one
        print(f'[vio_takeoff] LAND request failed: {e}', flush=True)
    print('[vio_takeoff] COULD NOT CONFIRM LAND. TAKE OVER WITH THE RC NOW.', flush=True)


def _stop_signal(signum, frame):
    raise KeyboardInterrupt


def main():
    # Keep Python's own Ctrl+C handling. rclpy's default handler shuts ROS down first,
    # and then the LAND request could not be sent.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, _stop_signal)
    signal.signal(signal.SIGHUP, _stop_signal)     # terminal closed or SSH dropped
    node = VioTakeoff()
    code = None
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.hold_ok = False
        emergency_land(node, 'interrupted (Ctrl+C / terminal closed / SIGTERM)')
        code = 1
    except Exception:
        traceback.print_exc()
        node.hold_ok = False
        emergency_land(node, 'error in the script')
        code = 2
    finally:
        if code is None:
            code = 0 if (node.dry or node.hold_ok) else 1
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
