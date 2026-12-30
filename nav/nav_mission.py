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
import viz_markers                                       # noqa: E402

try:
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from sensor_msgs.msg import Image
    from mavros_msgs.srv import SetMode
    from builtin_interfaces.msg import Time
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
        d('mppi_amax', 1.0)         # max acceleration the planner may use (m/s^2)
        d('mppi_rsafe', 1.1)        # start paying for being closer than this to an obstacle (m)
        d('mppi_rcol', 0.40)        # counts as a hit inside this distance (m)
        d('shape', False)           # speed shaping: slow down when the map shows an obstacle close ahead
        d('shape_brake', 0.8)       # braking used to compute the safe speed (m/s^2)
        d('shape_margin', 0.8)      # keep this much free distance when stopped (m)
        d('stop_decel', 0.7)        # slow down so the drone can stop at the goal with this braking (m/s^2); 0 = off
        d('speed_limit', 2.5)       # the simulation is never flown faster than this (m/s); raise it on purpose only
        d('viz', False)             # publish RViz markers on /nav/viz (candidate paths, chosen path, maps)
        d('viz_n', 30)              # how many of the tried paths to draw
        d('tag', '')                # free text written in the results row (for example "A1")
        d('detect_touch', 0.5)      # an obstacle counts as detected when a map cell is this close to a true obstacle point (m)
        d('react_lat', 0.10)        # the drone has reacted when its sideways command is above this (m/s)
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
        if self.speed > float(g('speed_limit')):
            self.get_logger().warn(f'speed {self.speed} m/s is above speed_limit {float(g("speed_limit"))} m/s: '
                                   f'using {float(g("speed_limit"))} m/s')
            self.speed = float(g('speed_limit'))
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
        self.map_pts = None
        self.detect_dist, self.react_dist = None, None
        self.speeds = []
        self.v_lim = self.speed
        self.shape = bool(g('shape'))
        self.shape_brake, self.shape_margin = float(g('shape_brake')), float(g('shape_margin'))
        self.tag = str(g('tag'))
        self.stop_decel = float(g('stop_decel'))
        self.viz_on, self.truth_pts, self.trail, self.last_viz_t = bool(g('viz')), None, [], 0.0
        self.detect_touch, self.react_lat = float(g('detect_touch')), float(g('react_lat'))
        self.p_amax, self.p_rsafe, self.p_rcol = float(g('mppi_amax')), float(g('mppi_rsafe')), float(g('mppi_rcol'))
        self.p_range = float(g('map_range'))
        self.truth_tree = None
        self.traj, self.last_traj_t, self.t_arrive = [], -1.0, None
        self.log_traj = str(g('log_traj'))
        self.last_depth_t = time.monotonic()
        self.last_map_t = 0.0
        self.warned_enc = False
        if self.planner == 'mppi':
            seed = int(g('mppi_seed'))
            self.mppi = Mppi(v_max=self.speed, a_max=self.p_amax, r_safe=self.p_rsafe, r_col=self.p_rcol, K=int(g('mppi_K')), T=int(g('mppi_T')),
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
                self.truth_pts = pts
                self.log(f'scoring only: {len(pts)} true obstacle points loaded (not used for planning)')
            self.log('MPPI with a live depth map (unknown world)')
        elif self.planner != 'straight':
            raise SystemExit(f'unknown planner "{self.planner}" (use straight or mppi)')
        self.pub_vel = self.create_publisher(TwistStamped, '/mavros/setpoint_velocity/cmd_vel', 10)
        if self.viz_on:
            if viz_markers.MarkerArray is None:
                raise SystemExit('viz:=true needs ros-humble-visualization-msgs (sudo apt install ros-humble-visualization-msgs)')
            from rclpy.qos import QoSProfile
            self.pub_viz = self.create_publisher(viz_markers.MarkerArray, '/nav/viz', QoSProfile(depth=5))
            if self.mppi is not None:
                self.mppi.keep_viz, self.mppi.viz_n = True, int(g('viz_n'))
            self.log('RViz markers on /nav/viz (fixed frame: map)')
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
        self.map_pts = self.dmap.points((pos[0], pos[1]))
        self.mppi.set_obstacles(self.map_pts)

    def free_ahead(self, x, y):
        """Distance to the nearest map cell in a 1.2 m wide strip toward the goal (m). 99 if none."""
        if self.map_pts is None or len(self.map_pts) == 0 or self.goal is None:
            return 99.0
        gx, gy = self.goal[0] - x, self.goal[1] - y
        n = math.hypot(gx, gy)
        if n < 1e-6:
            return 99.0
        ux, uy = gx / n, gy / n
        rel = self.map_pts - np.array([x, y])
        fwd = rel[:, 0] * ux + rel[:, 1] * uy
        lat = np.abs(-rel[:, 0] * uy + rel[:, 1] * ux)
        m = (fwd > 0.0) & (lat < 0.6)
        return float(fwd[m].min()) if m.any() else 99.0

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
        d_pre = math.hypot(self.goal[0] - x, self.goal[1] - y)
        v_cap = self.speed if self.stop_decel <= 0 else min(self.speed, math.sqrt(2.0 * self.stop_decel * d_pre))
        vx, vy, vz, dist = goal_velocity(x, y, z - self.z0, self.goal[0], self.goal[1],
                                         self.target, v_cap)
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
            v_des = min(v_cap, 0.6 * dist)
            if self.shape:                                  # safe speed so that it can still stop in the free distance
                free = self.free_ahead(x, y)
                v_safe = math.sqrt(2.0 * self.shape_brake * max(free - self.shape_margin, 0.0))
                self.v_lim = max(0.15, min(self.speed, v_safe))
                v_des = min(self.v_lim, v_cap, 0.6 * dist)
                self.mppi.v_max = self.v_lim
            vx, vy = self.mppi.step((x, y), cur_v, self.goal, v_des)
            sp_cmd = math.hypot(vx, vy)
            if sp_cmd > v_cap > 0:                          # hard limit so the stop at the goal is always possible
                vx, vy = vx * v_cap / sp_cmd, vy * v_cap / sp_cmd
            self.last_cmd = (vx, vy)
            self.cmp_ms.append(self.mppi.stats['ms'])
            tree = self.truth_tree if self.truth_tree is not None else self.mppi.tree
            d_true = float('nan')
            if tree is not None:
                d_true = float(tree.query([x, y])[0])
                self.min_clear = min(self.min_clear, d_true)
            if cur_v is not None:
                self.speeds.append(math.hypot(*cur_v))
            if self.truth_tree is not None:
                if self.detect_dist is None and self.map_pts is not None and len(self.map_pts):
                    if float(self.truth_tree.query(self.map_pts)[0].min()) < self.detect_touch:
                        self.detect_dist = d_true         # distance to the obstacle when the map first shows it
                        self.log(f'obstacle detected at {d_true:.2f} m')
                if self.react_dist is None and dist > 0.5:
                    gx, gy = self.goal[0] - x, self.goal[1] - y
                    lat = (-vx * gy + vy * gx) / max(math.hypot(gx, gy), 1e-6)
                    if abs(lat) > self.react_lat and self.detect_dist is not None:
                        self.react_dist = d_true         # distance when the drone first steers sideways
                        self.log(f'first sideways move at {d_true:.2f} m from the obstacle')
            if time.monotonic() - self.last_warn > 5.0:
                self.last_warn = time.monotonic()
                self.log(f'{dist:.1f} m to go, map {self.mppi.n_obs} cells, MPPI {self.mppi.stats["ms"]:.0f} ms')
        if self.viz_on and time.monotonic() - self.last_viz_t >= 0.2:
            self.last_viz_t = time.monotonic()
            self.trail.append((x, y))
            try:
                self.pub_viz.publish(viz_markers.build(
                    Time(), self.z0 + self.target, self.start_xy, self.goal,
                    self.mppi.viz if self.mppi is not None else None, self.trail,
                    self.truth_pts, self.map_pts))
            except Exception as e:                      # drawing must never stop the flight
                self.viz_on = False
                self.get_logger().warn(f'RViz markers switched off: {e}')
        if self.log_traj and self.now() - self.last_traj_t >= 0.2:
            self.last_traj_t = self.now()
            sp = math.hypot(*self.vel) if self.vel is not None else float('nan')
            dt_ = float('nan')
            if self.truth_tree is not None:
                dt_ = float(self.truth_tree.query([x, y])[0])
            self.traj.append((self.now() - self.t_flight, x, y, z - self.z0, vx, vy,
                              self.mppi.n_obs if self.mppi is not None else 0, sp, dt_, self.v_lim,
                              int(self.detect_dist is not None), int(self.react_dist is not None)))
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

    def save_traj(self):
        """Write the flown path. Never overwrites an earlier file: a number is added to the name."""
        if not (self.log_traj and self.traj):
            return
        path = self.log_traj
        if os.path.exists(path):
            base, ext = os.path.splitext(path)
            n = 2
            while os.path.exists(f'{base}_{n}{ext}'):
                n += 1
            path = f'{base}_{n}{ext}'
        with open(path, 'w') as f:
            f.write('t_s,x,y,z,cmd_vx,cmd_vy,map_cells,speed,dist_obstacle,speed_limit,detected,reacted\n')
            for r in self.traj:
                f.write(','.join(f'{v:.3f}' for v in r) + '\n')
        self.traj = []
        self.log(f'path saved to {path}')

    def abort(self, why):
        try:
            self.save_traj()            # keep the path of a flight that was stopped by a safety rule
        except Exception as e:
            self.get_logger().warn(f'could not save the path: {e}')
        super().abort(why)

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
            nan = float('nan')
            det = nan if self.detect_dist is None else self.detect_dist
            rea = nan if self.react_dist is None else self.react_dist
            sp_mean = float(np.mean(self.speeds)) if self.speeds else nan
            sp_max = float(np.max(self.speeds)) if self.speeds else nan
            self.log(f'detected at {det:.2f} m, first sideways move at {rea:.2f} m, '
                     f'speed mean/max {sp_mean:.2f}/{sp_max:.2f} m/s, time {secs:.1f} s')
            if self.log_csv:
                head = ('time,tag,planner,speed,map_range,amax,rsafe,rcol,shape,goal_x,goal_y,height,result,final_err,'
                        'path,secs,min_clear,clear_src,detect_dist,react_dist,mean_speed,max_speed,ms_mean,ms_max\n')
                new = not os.path.exists(self.log_csv) or os.path.getsize(self.log_csv) == 0
                with open(self.log_csv, 'a') as f:
                    if new:
                        f.write(head)
                    f.write(f'{time.strftime("%H:%M:%S")},{self.tag},{self.planner},{self.speed},{self.p_range},'
                            f'{self.p_amax},{self.p_rsafe},{self.p_rcol},{int(self.shape)},{g[0]:.2f},{g[1]:.2f},'
                            f'{self.target},{res},{err:.3f},{self.path_len:.2f},{secs:.1f},{clr:.3f},{src},'
                            f'{det:.2f},{rea:.2f},{sp_mean:.3f},{sp_max:.3f},{ms_mean:.2f},{ms_max:.2f}\n')
        self.save_traj()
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
        try:
            node.save_traj()
        except Exception:
            pass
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
