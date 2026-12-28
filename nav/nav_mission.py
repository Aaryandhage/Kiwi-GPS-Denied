#!/usr/bin/env python3
"""
nav_mission.py  -  Phase 2: take off, fly to a goal (x, y, z) with VIO only, hover, land.

Planner:  -p planner:=straight  straight line, no obstacles (step 1, the default)
          -p planner:=mppi      basic MPPI around obstacles in an UNKNOWN world: the map is built live
                                from the depth camera (depth_mapper.py). Nothing is read from the world file.
Goal:     x, y in the MAVROS local frame (start = 0, 0; x = east = forward if the drone starts facing +x,
          y = north = left). z = height ABOVE THE START in metres (the TF02 height source comes later).
          Give it at launch:  -p goal_x:=10.0 -p goal_y:=0.0 -p goal_z:=1.5
          or after launch:    python3 nav/send_goal.py 10 0 1.5      (drone hovers until a goal arrives)
It re-uses scripts/vio_takeoff.py for WAIT, ORIGIN, MODE, ARM, TAKEOFF, LAND and ALL its fail-safes
(Ctrl+C, closed terminal, errors -> LAND). Dry run is the default.

Steps:  WAIT -> ORIGIN -> MODE -> ARM -> TAKEOFF -> GOTO -> ARRIVED -> LAND -> DONE

Extra safety in GOTO: stale pose, wrong height, flying away from the goal, no depth images, or taking too
long -> LAND. If the pilot changes the mode with the RC, the script stops commanding.

Known limits: the camera looks forward and the heading is held, so sideways moves go into space the camera
does not see (it remembers what it saw before). Unseen space counts as free.
The dry-run text comes from the takeoff script and mentions "hold"; ignore that part.

Example (simulation running, GPS off, VIO source on):
  python3 nav/nav_mission.py --ros-args -p use_sim_time:=true -p planner:=mppi \\
      -p goal_x:=10.0 -p goal_y:=0.0 -p goal_z:=1.5 -p speed:=0.3                 (add -p dry_run:=false to fly)
Scoring only (never used for planning): -p eval_world:=<world file> measures the true closest approach.
"""
import math
import os
import signal
import sys
import time
import traceback

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
from vio_takeoff import emergency_land, _stop_signal   # noqa: E402  (also gives the base class)
import numpy as np                                       # noqa: E402
from scipy.spatial import cKDTree                        # noqa: E402
from mppi_core import Mppi                               # noqa: E402
from depth_mapper import DepthMap, quat_to_matrix       # noqa: E402
import world_obstacles                                   # noqa: E402

try:
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from sensor_msgs.msg import Image
    from mavros_msgs.srv import SetMode
    from vio_takeoff import VioTakeoff
except ImportError:   # lets the helpers be tested without ROS
    VioTakeoff = object


def goal_velocity(x, y, z_rel, gx, gy, height, speed, k_xy=0.6, k_z=0.8, vz_max=0.3):
    """Velocity command toward the goal. Returns (vx, vy, vz, distance_to_goal).
    Speed is capped, and slows down smoothly near the goal. Height is held with vz."""
    dx, dy = gx - x, gy - y
    dist = math.hypot(dx, dy)
    if dist < 1e-6:
        vx = vy = 0.0
    else:
        v = min(speed, k_xy * dist)
        vx, vy = v * dx / dist, v * dy / dist
    vz = max(-vz_max, min(vz_max, k_z * (height - z_rel)))
    return vx, vy, vz, dist


def nav_breach(z_rel, height, pose_age, pose_timeout, max_z_err, from_start, goal_dist0, leash):
    """Reason to abort while going to the goal, or None."""
    if pose_age > pose_timeout:
        return f'vision pose is stale ({pose_age:.2f} s)'
    if abs(z_rel - height) > max_z_err:
        return f'height {z_rel:.2f} m is more than {max_z_err} m from {height} m'
    if from_start > goal_dist0 + leash:
        return f'flying away from the goal ({from_start:.1f} m from start, goal is {goal_dist0:.1f} m away)'
    return None


class NavMission(VioTakeoff):
    def __init__(self):
        super().__init__()
        d = self.declare_parameter
        d('goal_x', float('nan'))   # goal in the local frame; NaN = wait for /nav/goal
        d('goal_y', float('nan'))
        d('goal_z', float('nan'))   # height above the start; NaN = use `target`
        d('speed', 0.3)             # m/s, maximum speed toward the goal
        d('arrive_dist', 0.3)       # arrived when this close to the goal (m)
        d('pass_dist', 0.5)         # PASS if the final error is below this (m)
        d('hold_after', 3.0)        # seconds to hover at the goal before landing
        d('leash', 3.0)             # abort if farther from the start than goal distance + this
        d('goal_wait', 120.0)       # land if no goal arrives within this many seconds
        d('planner', 'straight')    # straight | mppi
        d('min_clear_pass', 0.30)   # PASS needs the closest approach to an obstacle to stay above this (m)
        d('mppi_K', 1000)
        d('mppi_T', 25)
        d('mppi_sigma', 0.8)
        d('mppi_lam', 0.5)
        d('mppi_seed', -1)
        d('depth_topic', '/zed/depth/image_raw')
        d('map_cam_x', 0.0)         # camera position in the drone frame (m): forward, left, up (checked in Gazebo 2026-12-24)
        d('map_cam_y', 0.10)
        d('map_cam_z', 0.0)
        d('map_fov', 1.05)          # horizontal field of view of the depth camera (rad)
        d('map_band', 0.30)         # keep depth points within this of the flight height
        d('map_range', 8.0)         # ignore depth beyond this (m)
        d('map_min_range', 0.6)     # ignore depth closer than this (m): the drone's own parts
        d('log_traj', '')           # file to write the flown path to (time, x, y, z, command, map cells)
        d('eval_world', '')         # SCORING ONLY: world file used to measure the true closest approach
        d('models_dir', '')
        g = lambda k: self.get_parameter(k).value
        self.speed, self.arrive_dist = float(g('speed')), float(g('arrive_dist'))
        self.pass_dist, self.hold_after = float(g('pass_dist')), float(g('hold_after'))
        self.leash, self.goal_wait = float(g('leash')), float(g('goal_wait'))
        self.planner = str(g('planner'))
        self.min_clear_pass = float(g('min_clear_pass'))
        gx, gy, gz = float(g('goal_x')), float(g('goal_y')), float(g('goal_z'))
        self.goal = None if (math.isnan(gx) or math.isnan(gy)) else (gx, gy)
        if not math.isnan(gz):
            self.target = min(max(gz, 0.5), 5.0)
        self.goal_dist0 = 0.0
        self.path_len, self.last_xy = 0.0, None
        self.t_flight = None
        self.final_err = None
        self.nav_ok = False
        self.mppi, self.dmap, self.vel = None, None, None
        self.min_clear, self.cmp_ms = 99.0, []
        self.last_cmd = (0.0, 0.0)
        self.truth_tree = None
        self.traj, self.last_traj_t, self.t_arrive = [], -1.0, None
        self.log_traj = str(g('log_traj'))
        self.last_depth_t = time.monotonic()
        self.last_map_t = 0.0
        self.warned_enc = False
        if self.planner == 'mppi':
            seed = int(g('mppi_seed'))
            self.mppi = Mppi(v_max=self.speed, K=int(g('mppi_K')), T=int(g('mppi_T')),
                             sigma=float(g('mppi_sigma')), lam=float(g('mppi_lam')),
                             seed=None if seed < 0 else seed)
            self.dmap = DepthMap(cam_xyz=(float(g('map_cam_x')), float(g('map_cam_y')), float(g('map_cam_z'))),
                                 fov=float(g('map_fov')), band=float(g('map_band')),
                                 max_range=float(g('map_range')), min_range=float(g('map_min_range')))
            self.create_subscription(Image, str(g('depth_topic')), self.on_depth, qos_profile_sensor_data)
            self.create_subscription(TwistStamped, '/mavros/local_position/velocity_local',
                                     self.on_vel, qos_profile_sensor_data)
            ew = str(g('eval_world'))
            if ew:
                md = str(g('models_dir')) or os.path.join(os.path.dirname(os.path.abspath(ew)), '..', 'models')
                pts, _ = world_obstacles.load_obstacles(ew, md, height=self.target)
                self.truth_tree = cKDTree(pts) if len(pts) else None
                self.log(f'scoring only: {len(pts)} true obstacle points loaded (not used for planning)')
            self.log('MPPI with a live depth map (unknown world)')
        elif self.planner != 'straight':
            raise SystemExit(f'unknown planner "{self.planner}" (use straight or mppi)')
        self.pub_vel = self.create_publisher(TwistStamped, '/mavros/setpoint_velocity/cmd_vel', 10)
        self.create_subscription(PoseStamped, '/nav/goal', self.on_goal, 10)
        self.log(f'goal {self.goal}, height {self.target} m, speed {self.speed} m/s, planner {self.planner}')

    # ---------- inputs ----------
    def on_vel(self, m):
        self.vel = (m.twist.linear.x, m.twist.linear.y)

    def on_depth(self, m):
        self.last_depth_t = time.monotonic()
        if self.phase not in ('TAKEOFF', 'GOTO', 'ARRIVED') or self.pose is None:
            return
        if time.monotonic() - self.last_map_t < 0.2:          # map at 5 Hz at most
            return
        if m.encoding != '32FC1' or m.is_bigendian:
            if not self.warned_enc:
                self.warned_enc = True
                self.get_logger().error(f'depth image encoding "{m.encoding}" is not 32FC1: cannot map')
            return
        self.last_map_t = time.monotonic()
        depth = np.frombuffer(m.data, dtype=np.float32).reshape(m.height, m.step // 4)[:, :m.width]
        q = self.pose.pose.orientation
        pos = np.array(self.xyz())
        self.dmap.integrate(depth, pos, quat_to_matrix(q.x, q.y, q.z, q.w), self.z0 + self.target)
        self.mppi.set_obstacles(self.dmap.points((pos[0], pos[1])))

    def on_goal(self, m):
        if self.phase in ('ARRIVED', 'LAND') or self.done:
            return
        if m.header.frame_id not in ('', 'map'):
            self.get_logger().warn(f'goal frame_id is "{m.header.frame_id}", expected "map". '
                                   'Using x and y as they are.')
        self.goal = (m.pose.position.x, m.pose.position.y)
        self.goal_dist0 = 0.0     # recomputed when GOTO starts or the goal changes
        zmsg = ''
        if m.pose.position.z >= 0.5:                      # RViz clicks give z = 0: those are ignored
            self.target = min(m.pose.position.z, 5.0)
            zmsg = f', height {self.target:.2f} m'
        self.log(f'goal received: x {self.goal[0]:.2f}, y {self.goal[1]:.2f}{zmsg}')

    # ---------- phases ----------
    def ph_takeoff(self):
        z_rel = self.xyz()[2] - self.z0
        if z_rel >= self.target - self.tol:
            self.hold_pt = self.xyz()
            self.hold_q = self.pose.pose.orientation
            self.log(f'reached {z_rel:.2f} m')
            self.t_flight = self.now()
            self.last_xy = self.xyz()
            self.last_depth_t = time.monotonic()
            return self.go('GOTO')
        if self.in_phase() > self.target / self.vmin + 20.0:
            self.abort(f'takeoff too slow, only {z_rel:.2f} m')

    def _position_setpoint(self, x, y):
        sp = PoseStamped()
        sp.header.stamp = self.get_clock().now().to_msg()
        sp.header.frame_id = 'map'
        sp.pose.position.x, sp.pose.position.y = x, y
        sp.pose.position.z = self.z0 + self.target
        sp.pose.orientation = self.hold_q
        self.pub_sp.publish(sp)

    def ph_goto(self):
        x, y, z = self.xyz()
        self.path_len += math.hypot(x - self.last_xy[0], y - self.last_xy[1])
        self.last_xy = (x, y, z)
        if self.goal is None:
            self._position_setpoint(*self.hold_pt[:2])      # hover while waiting for a goal
            if time.monotonic() - self.last_warn > 5.0:
                self.last_warn = time.monotonic()
                self.log('hovering, waiting for a goal (python3 nav/send_goal.py X Y Z)')
            if self.in_phase() > self.goal_wait:
                self.abort('no goal received')
            return
        if self.goal_dist0 == 0.0:
            self.goal_dist0 = math.hypot(self.goal[0] - self.start_xy[0], self.goal[1] - self.start_xy[1])
            self.t_goto = self.now()
            self.log(f'going to x {self.goal[0]:.2f}, y {self.goal[1]:.2f} ({self.goal_dist0:.1f} m from the start)')
        vx, vy, vz, dist = goal_velocity(x, y, z - self.z0, self.goal[0], self.goal[1],
                                         self.target, self.speed)
        if dist <= self.arrive_dist:
            self.log(f'arrived, {dist:.2f} m from the goal')
            self.t_arrive = self.now()
            return self.go('ARRIVED')
        if self.now() - self.t_goto > 2.0 * self.goal_dist0 / self.speed + 30.0:
            return self.abort('goal not reached in time')
        if self.mppi is not None:
            age = time.monotonic() - self.last_depth_t
            if age > 6.0:
                return self.abort('no depth images from the camera')
            if age > 1.0:                                   # never fly blind: hold here
                self._position_setpoint(x, y)
                if time.monotonic() - self.last_warn > 2.0:
                    self.last_warn = time.monotonic()
                    self.get_logger().warn(f'no depth image for {age:.1f} s, holding')
                return
            cur_v = self.vel if self.vel is not None else self.last_cmd
            vx, vy = self.mppi.step((x, y), cur_v, self.goal)
            self.last_cmd = (vx, vy)
            self.cmp_ms.append(self.mppi.stats['ms'])
            tree = self.truth_tree if self.truth_tree is not None else self.mppi.tree
            if tree is not None:
                self.min_clear = min(self.min_clear, float(tree.query([x, y])[0]))
            if time.monotonic() - self.last_warn > 5.0:
                self.last_warn = time.monotonic()
                self.log(f'{dist:.1f} m to go, map {self.mppi.n_obs} cells, MPPI {self.mppi.stats["ms"]:.0f} ms')
        if self.log_traj and self.now() - self.last_traj_t >= 0.2:
            self.last_traj_t = self.now()
            self.traj.append((self.now() - self.t_flight, x, y, z - self.z0, vx, vy,
                              self.mppi.n_obs if self.mppi is not None else 0))
        v = TwistStamped()
        v.header.stamp = self.get_clock().now().to_msg()
        v.header.frame_id = 'map'
        v.twist.linear.x, v.twist.linear.y, v.twist.linear.z = vx, vy, vz
        self.pub_vel.publish(v)

    def ph_arrived(self):
        x, y, z = self.xyz()
        self._position_setpoint(*self.goal)
        if self.in_phase() >= self.hold_after:
            self.final_err = math.hypot(x - self.goal[0], y - self.goal[1])
            self.nav_ok = self.final_err <= self.pass_dist and self.min_clear >= self.min_clear_pass
            self.hold_ok = self.nav_ok
            self.log(f'hover finished, final error {self.final_err:.2f} m, landing')
            self.call(self.cli_mode, SetMode.Request(custom_mode='LAND'))
            self.go('LAND')

    # ---------- main loop with the extra GOTO / ARRIVED safety checks ----------
    def tick(self):
        if self.done:
            return
        if self.phase in ('GOTO', 'ARRIVED'):
            if not self.state.connected:
                return self.abort('MAVROS lost the flight controller')
            if self.state.mode != 'GUIDED':
                self.get_logger().warn(f'mode is now {self.state.mode}: pilot took control, script stops')
                return self.finish()
            x, y, z = self.xyz()
            from_start = math.hypot(x - self.start_xy[0], y - self.start_xy[1])
            why = nav_breach(z - self.z0, self.target, self.pose_age(), self.pose_timeout,
                             self.max_over, from_start,
                             self.goal_dist0 if self.goal_dist0 else 1e9, self.leash)
            if why:
                return self.abort(why)
            return getattr(self, 'ph_' + self.phase.lower())()
        return super().tick()

    def finish(self):
        self.done = True
        if not self.dry:
            res = 'PASS' if self.nav_ok else 'FAIL'
            err = -1.0 if self.final_err is None else self.final_err
            t_end = self.t_arrive if self.t_arrive is not None else self.now()
            secs = 0.0 if self.t_flight is None else t_end - self.t_flight     # time to the goal, not hover or landing
            g = self.goal or (float('nan'), float('nan'))
            clr = self.min_clear if self.min_clear < 90 else -1.0
            src = 'true' if self.truth_tree is not None else 'map'
            ms_mean = float(np.mean(self.cmp_ms)) if self.cmp_ms else 0.0
            ms_max = float(np.max(self.cmp_ms)) if self.cmp_ms else 0.0
            self.log(f'RESULT: {res}  planner {self.planner}  goal ({g[0]:.2f}, {g[1]:.2f}) m  '
                     f'height {self.target} m  final error {err:.2f} m  path {self.path_len:.2f} m  '
                     f'time {secs:.0f} s  min clearance {clr:.2f} m ({src})  '
                     f'compute {ms_mean:.1f}/{ms_max:.1f} ms (mean/max)')
            if self.log_csv:
                with open(self.log_csv, 'a') as f:
                    f.write(f'{time.strftime("%H:%M:%S")},{self.planner},{g[0]:.2f},{g[1]:.2f},{self.target},{res},'
                            f'{err:.3f},{self.path_len:.2f},{secs:.0f},{clr:.3f},{src},{ms_mean:.2f},{ms_max:.2f}\n')
        if self.log_traj and self.traj:
            with open(self.log_traj, 'w') as f:
                f.write('t_s,x,y,z,cmd_vx,cmd_vy,map_cells\n')
                for r in self.traj:
                    f.write(','.join(f'{v:.3f}' for v in r) + '\n')
            self.log(f'path saved to {self.log_traj}')
        self.log('finished')


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, _stop_signal)
    signal.signal(signal.SIGHUP, _stop_signal)
    node = NavMission()
    code = None
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.nav_ok = False
        emergency_land(node, 'interrupted (Ctrl+C / terminal closed / SIGTERM)')
        code = 1
    except Exception:
        traceback.print_exc()
        node.nav_ok = False
        emergency_land(node, 'error in the script')
        code = 2
    finally:
        if code is None:
            code = 0 if (node.dry or node.nav_ok) else 1
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
