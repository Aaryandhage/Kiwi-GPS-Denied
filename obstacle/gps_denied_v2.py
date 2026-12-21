#!/usr/bin/env python3

import math
import time
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy,
)
from rclpy.time import Time

from geometry_msgs.msg import PoseStamped, Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

import tf2_ros


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def quaternion_from_yaw(yaw):
    half = yaw * 0.5
    return 0.0, 0.0, math.sin(half), math.cos(half)


def plan_offtrack_recovery(current_d, lateral_tolerance, hold_age, dwell,
                           attempts, max_attempts, return_block, min_points,
                           retreats=0, max_retreats=0, behind_block=0):
    """Decide what to do while the planner is in HOLD.

    Returns one of:
      'near_track'  the drone is back on the original track: the existing HOLD logic applies
      'wait'        stay held (still settling, or no safe way out)
      'give_up'     too many recovery attempts: stay held and say so
      'return'      the way back to the track is clear: switch to RETURN_TRACK
      'retreat'     the way to the track is blocked but the path behind is clear:
                    back out a short step along the lane the drone came by, then re-evaluate

    Pure function, no ROS: unit tested on its own.
    """
    if abs(current_d) <= 2.0 * lateral_tolerance:
        return 'near_track'
    if hold_age < dwell:
        return 'wait'
    if attempts >= max_attempts:
        return 'give_up'
    if return_block >= min_points:
        if retreats < max_retreats and behind_block < min_points:
            return 'retreat'
        return 'wait'
    return 'return'


def rotation_matrix_from_quaternion(x, y, z, w):
    n = x*x + y*y + z*z + w*w

    if n < 1e-12:
        return np.eye(3, dtype=np.float64)

    s = 2.0 / n

    xx = x*x*s
    yy = y*y*s
    zz = z*z*s

    xy = x*y*s
    xz = x*z*s
    yz = y*z*s

    wx = w*x*s
    wy = w*y*s
    wz = w*z*s

    return np.array([
        [1.0-(yy+zz), xy-wz,       xz+wy],
        [xy+wz,       1.0-(xx+zz), yz-wx],
        [xz-wy,       yz+wx,       1.0-(xx+yy)]
    ], dtype=np.float64)


class GPSDeniedPlanner(Node):

    FORWARD = "FORWARD"
    SHIFT_SIDE = "SHIFT_SIDE"
    PASS_OBSTACLE = "PASS_OBSTACLE"
    RETURN_TRACK = "RETURN_TRACK"
    RETREAT = "RETREAT"
    HOLD = "HOLD"

    def __init__(self):
        super().__init__("gps_denied")

        # ----------------------------------------------------------
        # PARAMETERS
        # ----------------------------------------------------------

        self.declare_parameter(
            "odom_topic",
            "/odometry/filtered"
        )

        self.declare_parameter(
            "obstacle_topic",
            "/rtabmap/local_grid_obstacle"
        )

        self.declare_parameter(
            "goal_topic",
            "/metkaeroz/local_goal"
        )

        self.declare_parameter("lookahead", 1.0)

        self.declare_parameter(
            "detect_range",
            1.5
        )

        self.declare_parameter(
            "emergency_distance",
            0.45
        )

        self.declare_parameter(
            "corridor_half_width",
            0.40
        )

        self.declare_parameter(
            "vertical_half_height",
            0.50
        )

        self.declare_parameter(
            "side_offset",
            0.90
        )

        self.declare_parameter(
            "shift_forward",
            0.35
        )

        self.declare_parameter(
            "pass_clearance",
            0.60
        )

        self.declare_parameter(
            "return_forward",
            0.45
        )

        self.declare_parameter(
            "lateral_tolerance",
            0.12
        )

        # HOLD recovery when held away from the original track (v2)
        self.declare_parameter("recovery_dwell", 2.0)             # s held still before trying to recover
        self.declare_parameter("max_recoveries", 3)               # attempts before giving up
        self.declare_parameter("recovery_reset_distance", 3.0)    # m of progress that resets the attempt count
        self.declare_parameter("retreat_step", 0.5)               # m backed out per retreat step
        self.declare_parameter("detour_check_ahead", 1.4)         # m ahead checked for obstacles in the detour lane (must exceed the detector's stop distance + camera offset)
        self.declare_parameter("return_standoff", 0.9)            # m of clear track needed after returning, to plan the next detour
        self.declare_parameter("max_retreats", 6)                 # retreat steps allowed (0 disables backing out)

        self.declare_parameter(
            "longitudinal_tolerance",
            0.15
        )

        self.declare_parameter(
            "min_obstacle_points",
            10
        )

        self.declare_parameter(
            "odom_timeout",
            0.60
        )

        self.declare_parameter(
            "cloud_timeout",
            0.0
        )

        self.declare_parameter(
            "cloud_stride",
            2
        )

        self.declare_parameter(
            "max_cloud_points",
            30000
        )

        self.declare_parameter(
            "planner_rate",
            10.0
        )

        # ----------------------------------------------------------
        # LOAD PARAMETERS
        # ----------------------------------------------------------

        self.odom_topic = \
            self.get_parameter("odom_topic").value

        self.obstacle_topic = \
            self.get_parameter("obstacle_topic").value

        self.goal_topic = \
            self.get_parameter("goal_topic").value

        self.lookahead = float(
            self.get_parameter("lookahead").value
        )

        self.detect_range = float(
            self.get_parameter("detect_range").value
        )

        self.emergency_distance = float(
            self.get_parameter(
                "emergency_distance"
            ).value
        )

        self.corridor_half_width = float(
            self.get_parameter(
                "corridor_half_width"
            ).value
        )

        self.vertical_half_height = float(
            self.get_parameter(
                "vertical_half_height"
            ).value
        )

        self.side_offset = float(
            self.get_parameter("side_offset").value
        )

        self.shift_forward = float(
            self.get_parameter(
                "shift_forward"
            ).value
        )

        self.pass_clearance = float(
            self.get_parameter(
                "pass_clearance"
            ).value
        )

        self.return_forward = float(
            self.get_parameter(
                "return_forward"
            ).value
        )

        self.lateral_tolerance = float(
            self.get_parameter(
                "lateral_tolerance"
            ).value
        )

        self.recovery_dwell = float(
            self.get_parameter("recovery_dwell").value
        )

        self.max_recoveries = int(
            self.get_parameter("max_recoveries").value
        )

        self.recovery_reset_distance = float(
            self.get_parameter("recovery_reset_distance").value
        )

        self.retreat_step = float(
            self.get_parameter("retreat_step").value
        )

        self.return_standoff = float(
            self.get_parameter("return_standoff").value
        )

        self.detour_check_ahead = float(
            self.get_parameter("detour_check_ahead").value
        )

        self.max_retreats = int(
            self.get_parameter("max_retreats").value
        )

        self.longitudinal_tolerance = float(
            self.get_parameter(
                "longitudinal_tolerance"
            ).value
        )

        self.min_obstacle_points = int(
            self.get_parameter(
                "min_obstacle_points"
            ).value
        )

        self.odom_timeout = float(
            self.get_parameter(
                "odom_timeout"
            ).value
        )

        self.cloud_timeout = float(
            self.get_parameter(
                "cloud_timeout"
            ).value
        )

        self.cloud_stride = max(
            1,
            int(
                self.get_parameter(
                    "cloud_stride"
                ).value
            )
        )

        self.max_cloud_points = max(
            1000,
            int(
                self.get_parameter(
                    "max_cloud_points"
                ).value
            )
        )

        self.planner_rate = max(
            1.0,
            float(
                self.get_parameter(
                    "planner_rate"
                ).value
            )
        )

        # ----------------------------------------------------------
        # QoS
        # ----------------------------------------------------------

        reliable_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        cloud_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        # ----------------------------------------------------------
        # ROS INTERFACES
        # ----------------------------------------------------------

        self.odom_sub = self.create_subscription(
            Odometry,
            self.odom_topic,
            self.odom_callback,
            reliable_qos
        )

        self.cloud_sub = self.create_subscription(
            PointCloud2,
            self.obstacle_topic,
            self.cloud_callback,
            cloud_qos
        )

        self.goal_pub = self.create_publisher(
            PoseStamped,
            self.goal_topic,
            reliable_qos
        )

        self.state_pub = self.create_publisher(
            String,
            "/gps_denied/state",
            10
        )

        self.marker_pub = self.create_publisher(
            MarkerArray,
            "/gps_denied/markers",
            10
        )

        # ----------------------------------------------------------
        # TF
        # ----------------------------------------------------------

        self.tf_buffer = tf2_ros.Buffer()

        self.tf_listener = tf2_ros.TransformListener(
            self.tf_buffer,
            self
        )

        # ----------------------------------------------------------
        # STATE ESTIMATE
        # ----------------------------------------------------------

        self.have_odom = False

        self.odom_frame = None

        self.current_x = 0.0
        self.current_y = 0.0
        self.current_z = 0.0
        self.current_yaw = 0.0

        self.last_odom_rx = None

        # ----------------------------------------------------------
        # ORIGINAL STRAIGHT TRACK
        # ----------------------------------------------------------

        self.track_initialized = False

        self.origin_x = 0.0
        self.origin_y = 0.0

        self.track_z = 0.0

        self.track_yaw = 0.0

        self.track_c = 1.0
        self.track_s = 0.0

        # ----------------------------------------------------------
        # OBSTACLE CLOUD
        # ----------------------------------------------------------

        self.obstacle_xyz = np.empty(
            (0, 3),
            dtype=np.float64
        )

        self.have_cloud = False

        self.last_cloud_rx = None

        self.last_tf_warn_wall = 0.0

        # ----------------------------------------------------------
        # STATE MACHINE
        # ----------------------------------------------------------

        self.state = self.FORWARD

        self.hold_reason = ""

        self.hold_since = None

        self.recovery_count = 0

        self.retreat_count = 0

        self.avoid_side = 0.0

        self.retreat_goal_s = 0.0

        self.retreat_d = 0.0

        self.last_recovery_s = None

        self.last_reported_state = None

        self.detour_d = 0.0

        self.shift_goal_s = 0.0

        self.pass_goal_s = 0.0

        self.return_goal_s = 0.0

        # ----------------------------------------------------------

        self.timer = self.create_timer(
            1.0 / self.planner_rate,
            self.planner_tick
        )

        self.get_logger().info(
            "gps_denied started."
        )

        self.get_logger().info(
            "PLANNING ONLY: "
            "No MAVROS commands are published."
        )

        self.get_logger().info(
            f"Odometry: {self.odom_topic}"
        )

        self.get_logger().info(
            f"Obstacles: {self.obstacle_topic}"
        )

        self.get_logger().info(
            f"Local goal: {self.goal_topic}"
        )

    # ==============================================================
    # TIME
    # ==============================================================

    def now_sec(self):

        return (
            self.get_clock().now().nanoseconds
            * 1e-9
        )

    # ==============================================================
    # ODOMETRY
    # ==============================================================

    def odom_callback(self, msg):

        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        z = float(msg.pose.pose.position.z)

        if not all(map(math.isfinite, (x, y, z))):
            self.get_logger().warning(
                "Rejected non-finite odometry"
            )
            return

        if self.have_odom and self.last_odom_rx is not None:
            dt = self.now_sec() - self.last_odom_rx

            if 0.0 < dt < 0.5:
                jump = math.dist(
                    (x, y, z),
                    (self.current_x, self.current_y, self.current_z)
                )

                if jump > max(0.5, 5.0 * dt):
                    self.get_logger().warning(
                        f"Rejected odometry jump: {jump:.3f} m"
                    )
                    return

        self.current_x = x
        self.current_y = y
        self.current_z = z

        self.current_yaw = yaw_from_quaternion(
            msg.pose.pose.orientation
        )

        self.odom_frame = (
            msg.header.frame_id
            if msg.header.frame_id
            else "odom_icp"
        )

        self.have_odom = True

        self.last_odom_rx = self.now_sec()

        if not self.track_initialized:

            self.origin_x = self.current_x
            self.origin_y = self.current_y

            self.track_z = self.current_z

            # Use only the real body heading from TF.
            # Do NOT initialize the track from EKF yaw because that
            # orientation is not aligned with vehicle forward here.
            try:
                tf_heading = self.tf_buffer.lookup_transform(
                    self.odom_frame,
                    "base_link",
                    Time()
                )

                self.track_yaw = yaw_from_quaternion(
                    tf_heading.transform.rotation
                )

            except Exception as exc:
                wall_now = time.monotonic()

                if (
                    wall_now
                    - self.last_tf_warn_wall
                    > 2.0
                ):
                    self.get_logger().warning(
                        f"Waiting for body heading TF "
                        f"{self.odom_frame} -> base_link: {exc}"
                    )

                    self.last_tf_warn_wall = wall_now

                return

            self.track_c = math.cos(
                self.track_yaw
            )

            self.track_s = math.sin(
                self.track_yaw
            )

            self.track_initialized = True

            self.get_logger().info(
                "Original straight track initialized."
            )

            self.get_logger().info(
                f"Origin: "
                f"x={self.origin_x:.3f}, "
                f"y={self.origin_y:.3f}, "
                f"z={self.track_z:.3f}"
            )

            self.get_logger().info(
                f"Track heading: "
                f"{math.degrees(self.track_yaw):.2f} deg"
            )

    # ==============================================================
    # POINT CLOUD
    # ==============================================================

    def cloud_callback(self, msg):

        # Keep the newest cloud so it can be retried if odometry
        # or TF is not ready when the transient RTAB cloud arrives.
        self.pending_cloud_msg = msg

        if not hasattr(self, "cloud_retry_timer"):

            self.cloud_retry_timer =                 self.create_timer(
                    0.5,
                    self.retry_pending_cloud
                )

        if not self.have_odom:

            return

        if not self.odom_frame:

            return

        source_frame = msg.header.frame_id

        if not source_frame:

            return

        # ----------------------------------------------------------
        # TF: cloud frame -> odometry frame
        # ----------------------------------------------------------

        try:

            if source_frame == self.odom_frame:

                transform = None

            else:

                transform = \
                    self.tf_buffer.lookup_transform(
                        self.odom_frame,
                        source_frame,
                        Time()
                    )

        except Exception as exc:

            wall_now = time.monotonic()

            if (
                wall_now
                - self.last_tf_warn_wall
                > 2.0
            ):

                self.get_logger().warning(
                    f"Cannot transform "
                    f"{source_frame} -> "
                    f"{self.odom_frame}: {exc}"
                )

                self.last_tf_warn_wall = wall_now

            return

        # ----------------------------------------------------------
        # PointCloud2 -> numpy
        # ----------------------------------------------------------

        try:

            try:

                pts = point_cloud2.read_points_numpy(
                    msg,
                    field_names=[
                        "x",
                        "y",
                        "z"
                    ],
                    skip_nans=True
                )

                arr = np.asarray(pts)

                if arr.dtype.names:

                    arr = np.column_stack((
                        arr["x"],
                        arr["y"],
                        arr["z"]
                    ))

                arr = np.asarray(
                    arr,
                    dtype=np.float64
                ).reshape(-1, 3)

            except Exception:

                data = []

                for p in point_cloud2.read_points(
                    msg,
                    field_names=(
                        "x",
                        "y",
                        "z"
                    ),
                    skip_nans=True
                ):

                    data.append((
                        float(p[0]),
                        float(p[1]),
                        float(p[2])
                    ))

                if data:

                    arr = np.asarray(
                        data,
                        dtype=np.float64
                    )

                else:

                    arr = np.empty(
                        (0, 3),
                        dtype=np.float64
                    )

        except Exception as exc:

            self.get_logger().warning(
                f"Point cloud decode failed: {exc}"
            )

            return

        # ----------------------------------------------------------

        if arr.size == 0:

            self.obstacle_xyz = np.empty(
                (0, 3),
                dtype=np.float64
            )

            self.have_cloud = True

            self.last_cloud_rx = \
                self.now_sec()

            self.pending_cloud_msg = None

            return

        # Reduce processing load.

        arr = arr[
            ::self.cloud_stride
        ]

        if (
            arr.shape[0]
            > self.max_cloud_points
        ):

            arr = arr[
                :self.max_cloud_points
            ]

        arr = arr[
            np.isfinite(arr).all(axis=1)
        ]

        # ----------------------------------------------------------
        # Transform cloud into odometry frame
        # ----------------------------------------------------------

        if (
            transform is not None
            and arr.size
        ):

            t = transform.transform.translation

            q = transform.transform.rotation

            R = rotation_matrix_from_quaternion(
                q.x,
                q.y,
                q.z,
                q.w
            )

            translation = np.array(
                [
                    t.x,
                    t.y,
                    t.z
                ],
                dtype=np.float64
            )

            arr = (
                arr @ R.T
                + translation
            )

        self.obstacle_xyz = arr

        self.have_cloud = True

        self.last_cloud_rx = \
            self.now_sec()

        self.pending_cloud_msg = None

    # ==============================================================
    # CLOUD RETRY
    # ==============================================================

    def retry_pending_cloud(self):

        msg = getattr(
            self,
            "pending_cloud_msg",
            None
        )

        if msg is None:

            return

        self.cloud_callback(msg)

    # ==============================================================
    # TRACK COORDINATES
    # ==============================================================

    def xy_to_track(
        self,
        x,
        y
    ):

        dx = x - self.origin_x
        dy = y - self.origin_y

        longitudinal = (
            dx * self.track_c
            + dy * self.track_s
        )

        lateral = (
            -dx * self.track_s
            + dy * self.track_c
        )

        return (
            longitudinal,
            lateral
        )

    def track_to_xy(
        self,
        longitudinal,
        lateral
    ):

        x = (
            self.origin_x
            + longitudinal * self.track_c
            - lateral * self.track_s
        )

        y = (
            self.origin_y
            + longitudinal * self.track_s
            + lateral * self.track_c
        )

        return x, y

    def obstacle_track_array(self):

        if self.obstacle_xyz.size == 0:

            return np.empty(
                (0, 3),
                dtype=np.float64
            )

        dx = (
            self.obstacle_xyz[:, 0]
            - self.origin_x
        )

        dy = (
            self.obstacle_xyz[:, 1]
            - self.origin_y
        )

        longitudinal = (
            dx * self.track_c
            + dy * self.track_s
        )

        lateral = (
            -dx * self.track_s
            + dy * self.track_c
        )

        z = self.obstacle_xyz[:, 2]

        return np.column_stack((
            longitudinal,
            lateral,
            z
        ))

    # ==============================================================
    # OBSTACLE TESTS
    # ==============================================================

    def count_corridor(
        self,
        points,
        s0,
        s1,
        d_center,
        half_width=None
    ):

        if points.size == 0:

            return (
                0,
                np.empty(
                    (0, 3),
                    dtype=np.float64
                )
            )

        if half_width is None:

            half_width = \
                self.corridor_half_width

        z_min = (
            self.current_z
            - self.vertical_half_height
        )

        z_max = (
            self.current_z
            + self.vertical_half_height
        )

        mask = (
            (points[:, 0] >= s0)
            &
            (points[:, 0] <= s1)
            &
            (
                np.abs(
                    points[:, 1]
                    - d_center
                )
                <= half_width
            )
            &
            (points[:, 2] >= z_min)
            &
            (points[:, 2] <= z_max)
        )

        selected = points[mask]

        return (
            int(selected.shape[0]),
            selected
        )

    def count_transition_region(
        self,
        points,
        s0,
        s1,
        d0,
        d1
    ):

        if points.size == 0:

            return 0

        d_min = (
            min(d0, d1)
            - self.corridor_half_width
        )

        d_max = (
            max(d0, d1)
            + self.corridor_half_width
        )

        z_min = (
            self.current_z
            - self.vertical_half_height
        )

        z_max = (
            self.current_z
            + self.vertical_half_height
        )

        mask = (
            (points[:, 0] >= s0)
            &
            (points[:, 0] <= s1)
            &
            (points[:, 1] >= d_min)
            &
            (points[:, 1] <= d_max)
            &
            (points[:, 2] >= z_min)
            &
            (points[:, 2] <= z_max)
        )

        return int(
            np.count_nonzero(mask)
        )

    # ==============================================================
    # LEFT / RIGHT DECISION
    # ==============================================================

    def choose_detour_side(
        self,
        points,
        current_s
    ):

        horizon = (
            current_s
            + self.detect_range
            + self.pass_clearance
        )

        candidates = []

        # +Y = LEFT
        # -Y = RIGHT

        for side in (
            +1.0,
            -1.0
        ):

            d_target = (
                side
                * self.side_offset
            )

            lane_count, _ = \
                self.count_corridor(
                    points,
                    current_s,
                    horizon,
                    d_target
                )

            transition_count = \
                self.count_transition_region(
                    points,
                    current_s,
                    current_s
                    + self.shift_forward
                    + 0.25,
                    0.0,
                    d_target
                )

            score = (
                lane_count
                + 2 * transition_count
            )

            safe = (
                lane_count
                < self.min_obstacle_points
                and
                transition_count
                < self.min_obstacle_points
            )

            candidates.append((
                safe,
                score,
                side
            ))

        safe_candidates = [
            candidate
            for candidate
            in candidates
            if candidate[0]
        ]

        if not safe_candidates:

            return None

        # v2: after a detour had to be abandoned, prefer the other side.
        safe_candidates.sort(
            key=lambda c: (
                c[2] == self.avoid_side,
                c[1]
            )
        )

        return safe_candidates[0][2]

    # ==============================================================
    # STATE
    # ==============================================================

    def set_state(
        self,
        new_state,
        reason=""
    ):

        if (
            self.state != new_state
            or
            self.hold_reason != reason
        ):

            if new_state == self.HOLD and self.state != self.HOLD:

                self.hold_since = self.now_sec()

            self.state = new_state

            self.hold_reason = reason

    # ==============================================================
    # GOAL PUBLISHER
    # ==============================================================

    def publish_goal(
        self,
        goal_s,
        goal_d,
        hold_current=False
    ):

        msg = PoseStamped()

        msg.header.stamp = \
            self.get_clock().now().to_msg()

        msg.header.frame_id = (
            self.odom_frame
            if self.odom_frame
            else "odom_icp"
        )

        if hold_current:

            gx = self.current_x
            gy = self.current_y
            gz = self.current_z

            yaw = self.current_yaw

        else:

            gx, gy = self.track_to_xy(
                goal_s,
                goal_d
            )

            gz = self.track_z

            yaw = self.track_yaw

        msg.pose.position.x = float(gx)

        msg.pose.position.y = float(gy)

        msg.pose.position.z = float(gz)

        qx, qy, qz, qw = \
            quaternion_from_yaw(yaw)

        msg.pose.orientation.x = qx
        msg.pose.orientation.y = qy
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw

        self.goal_pub.publish(msg)

        self.publish_markers(msg)

    # ==============================================================
    # RVIZ MARKERS
    # ==============================================================

    def publish_markers(
        self,
        goal_msg
    ):

        markers = MarkerArray()

        frame = goal_msg.header.frame_id

        stamp = goal_msg.header.stamp

        # Goal sphere
        goal = Marker()

        goal.header.frame_id = frame
        goal.header.stamp = stamp

        goal.ns = "gps_denied_goal"

        goal.id = 0

        goal.type = Marker.SPHERE

        goal.action = Marker.ADD

        goal.pose = goal_msg.pose

        goal.scale.x = 0.18
        goal.scale.y = 0.18
        goal.scale.z = 0.18

        goal.color.r = 0.1
        goal.color.g = 1.0
        goal.color.b = 0.2
        goal.color.a = 1.0

        markers.markers.append(goal)

        # Original straight track
        line = Marker()

        line.header.frame_id = frame
        line.header.stamp = stamp

        line.ns = "gps_denied_track"

        line.id = 1

        line.type = Marker.LINE_STRIP

        line.action = Marker.ADD

        line.scale.x = 0.04

        line.color.r = 0.1
        line.color.g = 0.6
        line.color.b = 1.0
        line.color.a = 0.9

        current_s, _ = self.xy_to_track(
            self.current_x,
            self.current_y
        )

        start_s = max(
            -1.0,
            current_s - 1.0
        )

        end_s = current_s + 5.0

        for ss in np.linspace(
            start_s,
            end_s,
            25
        ):

            p = Point()

            p.x, p.y = self.track_to_xy(
                float(ss),
                0.0
            )

            p.z = self.track_z

            line.points.append(p)

        markers.markers.append(line)

        # Planner state text
        text = Marker()

        text.header.frame_id = frame
        text.header.stamp = stamp

        text.ns = "gps_denied_state"

        text.id = 2

        text.type = Marker.TEXT_VIEW_FACING

        text.action = Marker.ADD

        text.pose.position.x = \
            self.current_x

        text.pose.position.y = \
            self.current_y

        text.pose.position.z = \
            self.current_z + 0.6

        text.scale.z = 0.22

        text.color.r = 1.0
        text.color.g = 1.0
        text.color.b = 1.0
        text.color.a = 1.0

        if self.hold_reason:

            text.text = (
                self.state
                + ": "
                + self.hold_reason
            )

        else:

            text.text = self.state

        markers.markers.append(text)

        self.marker_pub.publish(markers)

    # ==============================================================
    # STATE TOPIC
    # ==============================================================

    def publish_state(self):

        if self.hold_reason:

            state_text = (
                self.state
                + ": "
                + self.hold_reason
            )

        else:

            state_text = self.state

        msg = String()

        msg.data = state_text

        self.state_pub.publish(msg)

        if (
            state_text
            != self.last_reported_state
        ):

            self.get_logger().info(
                "STATE -> "
                + state_text
            )

            self.last_reported_state = \
                state_text

    # ==============================================================
    # MAIN PLANNER
    # ==============================================================

    def planner_tick(self):

        if (
            not self.have_odom
            or
            not self.track_initialized
        ):

            return

        now = self.now_sec()

        # ----------------------------------------------------------
        # ODOM WATCHDOG
        # ----------------------------------------------------------

        if (
            self.last_odom_rx is None
            or
            (
                now
                - self.last_odom_rx
            )
            > self.odom_timeout
        ):

            self.set_state(
                self.HOLD,
                "stale odometry"
            )

            self.publish_goal(
                0.0,
                0.0,
                hold_current=True
            )

            self.publish_state()

            return

        # ----------------------------------------------------------
        # CLOUD WATCHDOG
        # ----------------------------------------------------------

        if (
            not self.have_cloud
            or
            self.last_cloud_rx is None
        ):

            self.set_state(
                self.HOLD,
                "waiting for obstacle cloud"
            )

            self.publish_goal(
                0.0,
                0.0,
                hold_current=True
            )

            self.publish_state()

            return

        if (
            self.cloud_timeout > 0.0
            and
            now
            - self.last_cloud_rx
            > self.cloud_timeout
        ):

            self.get_logger().warning(
                f"STALE CLOUD DIAGNOSTIC: "
                f"age={now - self.last_cloud_rx:.3f}s, "
                f"current_xyz=("
                f"{self.current_x:.3f},"
                f"{self.current_y:.3f},"
                f"{self.current_z:.3f}), "
                f"last_odom_age={now - self.last_odom_rx:.3f}s"
            )

            self.set_state(
                self.HOLD,
                "stale obstacle cloud"
            )

            self.publish_goal(
                0.0,
                0.0,
                hold_current=True
            )

            self.publish_state()

            return

        current_s, current_d = \
            self.xy_to_track(
                self.current_x,
                self.current_y
            )

        points = \
            self.obstacle_track_array()

        # ----------------------------------------------------------
        # EMERGENCY ZONE
        # ----------------------------------------------------------

        emergency_count, _ = \
            self.count_corridor(
                points,
                current_s,
                current_s
                + self.emergency_distance,
                current_d,
                half_width=max(
                    0.25,
                    0.7
                    * self.corridor_half_width
                )
            )

        emergency_threshold = max(
            3,
            self.min_obstacle_points // 3
        )

        if (
            emergency_count
            >= emergency_threshold
        ):

            self.set_state(
                self.HOLD,
                "obstacle inside emergency distance"
            )

            self.publish_goal(
                0.0,
                0.0,
                hold_current=True
            )

            self.publish_state()

            return

        # ----------------------------------------------------------
        # RECOVER FROM HOLD
        # ----------------------------------------------------------

        if self.state == self.HOLD:

            front_count, blocking = \
                self.count_corridor(
                    points,
                    current_s,
                    current_s
                    + self.detect_range,
                    0.0
                )

            if (
                front_count
                < self.min_obstacle_points
                and
                abs(current_d)
                <= 2.0
                * self.lateral_tolerance
            ):

                self.set_state(
                    self.FORWARD
                )

            elif (
                front_count
                >= self.min_obstacle_points
                and
                abs(current_d)
                <= 2.0
                * self.lateral_tolerance
            ):

                side = \
                    self.choose_detour_side(
                        points,
                        current_s
                    )

                if side is not None:

                    if blocking.size:

                        obstacle_end = float(
                            np.max(
                                blocking[:, 0]
                            )
                        )

                    else:

                        obstacle_end = (
                            current_s
                            + self.detect_range
                        )

                    self.detour_d = (
                        side
                        * self.side_offset
                    )

                    self.shift_goal_s = (
                        current_s
                        + self.shift_forward
                    )

                    self.pass_goal_s = max(
                        obstacle_end
                        + self.pass_clearance,
                        self.shift_goal_s
                        + self.lookahead
                    )

                    self.set_state(
                        self.SHIFT_SIDE
                    )

            else:

                # v2: held while away from the original track (for example
                # "obstacle in detour lane"). The old logic only recovered
                # when back on the track, so the drone stayed held forever.
                # Now: after settling, if the way back to the track is clear,
                # return to it (FORWARD then re-detects the obstacle and
                # picks the free side). Limited number of attempts.

                if self.hold_since is None:

                    self.hold_since = now

                recovery_goal_s = (
                    current_s
                    + self.return_forward
                )

                # The way back must be clear AND leave room (return_standoff)
                # in front of the return point to plan the next detour.
                return_block = \
                    self.count_transition_region(
                        points,
                        current_s,
                        recovery_goal_s
                        + self.return_standoff,
                        current_d,
                        0.0
                    )

                # Path behind the drone, in the lane it came by.
                behind_block = \
                    self.count_transition_region(
                        points,
                        current_s
                        - self.retreat_step
                        - 0.25,
                        current_s,
                        current_d,
                        current_d
                    )

                action = plan_offtrack_recovery(
                    current_d,
                    self.lateral_tolerance,
                    now - self.hold_since,
                    self.recovery_dwell,
                    self.recovery_count,
                    self.max_recoveries,
                    return_block,
                    self.min_obstacle_points,
                    self.retreat_count,
                    self.max_retreats,
                    behind_block
                )

                if action in ("retreat", "return"):

                    self.avoid_side = (
                        1.0 if current_d > 0.0 else -1.0
                    )

                if action == "retreat":

                    self.retreat_count += 1

                    self.last_recovery_s = current_s

                    self.retreat_goal_s = (
                        current_s
                        - self.retreat_step
                    )

                    self.retreat_d = current_d

                    self.get_logger().info(
                        f"Held at {current_d:+.2f} m off the "
                        f"track with the way back blocked: "
                        f"backing out {self.retreat_step:.2f} m, "
                        f"step {self.retreat_count}/"
                        f"{self.max_retreats}"
                    )

                    self.set_state(
                        self.RETREAT
                    )

                elif action == "return":

                    self.recovery_count += 1

                    self.last_recovery_s = current_s

                    self.return_goal_s = \
                        recovery_goal_s

                    self.get_logger().info(
                        f"Recovering from HOLD "
                        f"({self.hold_reason}) at "
                        f"{current_d:+.2f} m off the track: "
                        f"returning to track, attempt "
                        f"{self.recovery_count}/"
                        f"{self.max_recoveries}"
                    )

                    self.set_state(
                        self.RETURN_TRACK
                    )

                elif (
                    action == "give_up"
                    and
                    self.hold_reason
                    != "recovery limit reached"
                ):

                    self.get_logger().warning(
                        "HOLD recovery limit reached: "
                        "staying held."
                    )

                    self.set_state(
                        self.HOLD,
                        "recovery limit reached"
                    )

        # ----------------------------------------------------------
        # FORWARD
        # ----------------------------------------------------------

        if self.state == self.FORWARD:

            if (
                self.recovery_count > 0
                and
                self.last_recovery_s is not None
                and
                current_s
                - self.last_recovery_s
                >= self.recovery_reset_distance
            ):

                self.recovery_count = 0

                self.retreat_count = 0

                self.avoid_side = 0.0

            front_count, blocking = \
                self.count_corridor(
                    points,
                    current_s,
                    current_s
                    + self.detect_range,
                    0.0
                )

            if (
                front_count
                >= self.min_obstacle_points
            ):

                side = \
                    self.choose_detour_side(
                        points,
                        current_s
                    )

                if side is None:

                    self.set_state(
                        self.HOLD,
                        "no safe detour corridor"
                    )

                    self.publish_goal(
                        0.0,
                        0.0,
                        hold_current=True
                    )

                else:

                    if blocking.size:

                        obstacle_end = float(
                            np.max(
                                blocking[:, 0]
                            )
                        )

                    else:

                        obstacle_end = (
                            current_s
                            + self.detect_range
                        )

                    self.detour_d = (
                        side
                        * self.side_offset
                    )

                    self.shift_goal_s = (
                        current_s
                        + self.shift_forward
                    )

                    self.pass_goal_s = max(
                        obstacle_end
                        + self.pass_clearance,
                        self.shift_goal_s
                        + self.lookahead
                    )

                    direction = (
                        "LEFT"
                        if side > 0.0
                        else "RIGHT"
                    )

                    self.get_logger().info(
                        f"Obstacle detected "
                        f"({front_count} points). "
                        f"Detour: {direction}"
                    )

                    self.set_state(
                        self.SHIFT_SIDE
                    )

                    self.publish_goal(
                        self.shift_goal_s,
                        self.detour_d
                    )

            else:

                # Continue straight forward
                self.publish_goal(
                    current_s
                    + self.lookahead,
                    0.0
                )

        # ----------------------------------------------------------
        # SHIFT SIDE
        # ----------------------------------------------------------

        elif (
            self.state
            == self.SHIFT_SIDE
        ):

            lane_count, _ = \
                self.count_corridor(
                    points,
                    current_s,
                    max(
                        self.pass_goal_s,
                        current_s
                        + self.detect_range
                    ),
                    self.detour_d
                )

            if (
                lane_count
                >= self.min_obstacle_points
            ):

                self.set_state(
                    self.HOLD,
                    "selected detour lane blocked"
                )

                self.publish_goal(
                    0.0,
                    0.0,
                    hold_current=True
                )

            else:

                self.publish_goal(
                    self.shift_goal_s,
                    self.detour_d
                )

                lateral_ok = (
                    abs(
                        current_d
                        - self.detour_d
                    )
                    <= self.lateral_tolerance
                )

                longitudinal_ok = (
                    current_s
                    >= self.shift_goal_s
                    - self.longitudinal_tolerance
                )

                if (
                    lateral_ok
                    and
                    longitudinal_ok
                ):

                    self.set_state(
                        self.PASS_OBSTACLE
                    )

        # ----------------------------------------------------------
        # PASS OBSTACLE
        # ----------------------------------------------------------

        elif (
            self.state
            == self.PASS_OBSTACLE
        ):

            _, blocking = \
                self.count_corridor(
                    points,
                    current_s,
                    current_s
                    + self.detect_range,
                    0.0
                )

            if blocking.size:

                observed_end = (
                    float(
                        np.max(
                            blocking[:, 0]
                        )
                    )
                    + self.pass_clearance
                )

                if (
                    observed_end
                    > self.pass_goal_s
                ):

                    self.pass_goal_s = \
                        observed_end

            # Check only the local section immediately ahead.
            # RTAB-Map cloud_obstacles is an accumulated map, so checking
            # the entire future detour lane can falsely reject a valid path.
            detour_check_end = min(
                self.pass_goal_s,
                current_s + self.detour_check_ahead
            )

            detour_count, _ = \
                self.count_corridor(
                    points,
                    current_s + 0.10,
                    detour_check_end,
                    self.detour_d
                )

            if (
                detour_count
                >= self.min_obstacle_points
            ):

                self.set_state(
                    self.HOLD,
                    "obstacle in detour lane"
                )

                self.publish_goal(
                    0.0,
                    0.0,
                    hold_current=True
                )

            else:

                self.publish_goal(
                    self.pass_goal_s,
                    self.detour_d
                )

                if (
                    current_s
                    >= self.pass_goal_s
                    - self.longitudinal_tolerance
                ):

                    proposed_return_s = max(
                        current_s
                        + self.return_forward,
                        self.pass_goal_s
                    )

                    return_block = \
                        self.count_transition_region(
                            points,
                            current_s,
                            proposed_return_s
                            + 0.25,
                            self.detour_d,
                            0.0
                        )

                    if (
                        return_block
                        < self.min_obstacle_points
                    ):

                        self.return_goal_s = \
                            proposed_return_s

                        self.set_state(
                            self.RETURN_TRACK
                        )

                    else:

                        # Continue farther forward
                        # before trying to return.
                        self.pass_goal_s = (
                            current_s
                            + self.lookahead
                        )

        # ----------------------------------------------------------
        # RETURN TO ORIGINAL TRACK
        # ----------------------------------------------------------

        elif (
            self.state
            == self.RETURN_TRACK
        ):

            return_block = \
                self.count_transition_region(
                    points,
                    current_s,
                    self.return_goal_s
                    + 0.20,
                    current_d,
                    0.0
                )

            if (
                return_block
                >= self.min_obstacle_points
            ):

                # Unsafe to cut back.
                # Continue forward and retry later.

                self.pass_goal_s = (
                    current_s
                    + self.lookahead
                )

                self.set_state(
                    self.PASS_OBSTACLE
                )

                self.publish_goal(
                    self.pass_goal_s,
                    self.detour_d
                )

            else:

                self.publish_goal(
                    self.return_goal_s,
                    0.0
                )

                lateral_ok = (
                    abs(current_d)
                    <= self.lateral_tolerance
                )

                longitudinal_ok = (
                    current_s
                    >= self.return_goal_s
                    - self.longitudinal_tolerance
                )

                if (
                    lateral_ok
                    and
                    longitudinal_ok
                ):

                    self.set_state(
                        self.FORWARD
                    )

        # ----------------------------------------------------------
        # RETREAT (v2): back out a short step along the lane the
        # drone came by, then go back to HOLD and re-evaluate.
        # ----------------------------------------------------------

        elif (
            self.state
            == self.RETREAT
        ):

            self.publish_goal(
                self.retreat_goal_s,
                self.retreat_d
            )

            if (
                current_s
                <= self.retreat_goal_s
                + self.longitudinal_tolerance
            ):

                self.set_state(
                    self.HOLD,
                    "retreated: re-evaluating"
                )

                self.publish_goal(
                    0.0,
                    0.0,
                    hold_current=True
                )

        self.publish_state()


def main(args=None):

    rclpy.init(args=args)

    node = GPSDeniedPlanner()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        rclpy.shutdown()


if __name__ == "__main__":

    main()
