"""
corridor_debug.py   (read-only diagnostic, publishes nothing)

Counts the occupied voxel centres that gps_denied.py would count, using the
same corridor rules, in the drone's own frame (base_link: x forward, y left,
z up). Prints once per second:

  forward   points in the straight corridor ahead      (needs >= min_points to trigger a detour)
  left/right lane and transition counts                (a side is safe only if BOTH are < min_points)
  z histogram of the forward strip, so you can see whether the blockers are
  at drone height (a real obstacle) or at the floor.

Run (next to the planner, same remap idea):
  python3 corridor_debug.py --ros-args -p use_sim_time:=true
"""

import time
import numpy as np

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    import tf2_ros
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
except ImportError:  # lets analyze() be unit tested without ROS
    rclpy = None
    Node = object

# defaults copied from gps_denied.py
DEFAULTS = dict(
    detect_range=1.5, pass_clearance=0.60, side_offset=0.90, shift_forward=0.35,
    corridor_half_width=0.40, vertical_half_height=0.50, min_obstacle_points=10,
)
Z_BINS = np.arange(-1.0, 1.01, 0.2)


def rotation_matrix(x, y, z, w):
    n = x * x + y * y + z * z + w * w
    if n < 1e-12:
        return np.eye(3)
    s = 2.0 / n
    xx, yy, zz = x * x * s, y * y * s, z * z * s
    xy, xz, yz = x * y * s, x * z * s, y * z * s
    wx, wy, wz = w * x * s, w * y * s, w * z * s
    return np.array([[1 - (yy + zz), xy - wz, xz + wy],
                     [xy + wz, 1 - (xx + zz), yz - wx],
                     [xz - wy, yz + wx, 1 - (xx + yy)]])


def analyze(pts, **kw):
    """pts: (N, 3) in the drone frame (x forward, y left, z up).
    Returns a dict with the counts gps_denied.py uses."""
    p = {**DEFAULTS, **kw}
    pts = np.asarray(pts, dtype=float).reshape(-1, 3)
    s, y, z = pts[:, 0], pts[:, 1], pts[:, 2]
    in_band = np.abs(z) <= p["vertical_half_height"]
    hw = p["corridor_half_width"]

    def corridor(s0, s1, yc):
        return int(np.sum((s >= s0) & (s <= s1) & (np.abs(y - yc) <= hw) & in_band))

    def transition(s0, s1, d1):
        lo, hi = min(0.0, d1) - hw, max(0.0, d1) + hw
        return int(np.sum((s >= s0) & (s <= s1) & (y >= lo) & (y <= hi) & in_band))

    out = {"forward": corridor(0.0, p["detect_range"], 0.0)}
    horizon = p["detect_range"] + p["pass_clearance"]
    for name, side in (("left", +1.0), ("right", -1.0)):
        d = side * p["side_offset"]
        out[name + "_lane"] = corridor(0.0, horizon, d)
        out[name + "_transition"] = transition(0.0, p["shift_forward"] + 0.25, d)
        out[name + "_safe"] = (out[name + "_lane"] < p["min_obstacle_points"]
                               and out[name + "_transition"] < p["min_obstacle_points"])
    # forward strip, ignoring the height band, binned by z
    strip = (s >= 0.0) & (s <= p["detect_range"]) & (np.abs(y) <= hw)
    out["forward_no_height_filter"] = int(strip.sum())
    out["z_hist"] = np.histogram(z[strip], bins=Z_BINS)[0].tolist()
    out["nearest_forward"] = float(s[strip & in_band].min()) if np.any(strip & in_band) else None
    out["total_points"] = int(len(pts))
    return out


def format_report(r, min_points):
    def tag(n):
        return f"{n}{'*' if n >= min_points else ''}"
    lines = [
        f"voxels={r['total_points']}  min_points={min_points}  (* = would trigger)",
        f"  forward={tag(r['forward'])}  nearest={r['nearest_forward']}",
        f"  left : lane={tag(r['left_lane'])} transition={tag(r['left_transition'])} -> {'SAFE' if r['left_safe'] else 'blocked'}",
        f"  right: lane={tag(r['right_lane'])} transition={tag(r['right_transition'])} -> {'SAFE' if r['right_safe'] else 'blocked'}",
        f"  forward strip without height filter={r['forward_no_height_filter']}",
        "  z histogram of forward strip (bins -1.0..1.0 m, 0.2 m each): " + str(r["z_hist"]),
    ]
    return "\n".join(lines)


class CorridorDebug(Node):
    def __init__(self):
        super().__init__("corridor_debug")
        for k, v in DEFAULTS.items():
            self.declare_parameter(k, v)
        self.declare_parameter("topic", "/local_planner/raytrace/occupied_voxels")
        self.declare_parameter("body_frame", "base_link")
        self.cfg = {k: self.get_parameter(k).value for k in DEFAULTS}
        self.body = self.get_parameter("body_frame").value
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, self)
        self.last_print = 0.0
        self.create_subscription(PointCloud2, self.get_parameter("topic").value,
                                 self.callback, qos_profile_sensor_data)
        self.get_logger().info("corridor_debug ready (read-only)")

    def callback(self, msg):
        if time.monotonic() - self.last_print < 1.0:
            return
        try:
            tf = self.buffer.lookup_transform(self.body, msg.header.frame_id, Time())
        except Exception as exc:
            self.get_logger().warn(f"no TF {msg.header.frame_id} -> {self.body}: {exc}")
            self.last_print = time.monotonic()
            return
        pts = np.asarray(point_cloud2.read_points_numpy(msg, field_names=["x", "y", "z"],
                                                        skip_nans=True), dtype=float).reshape(-1, 3)
        q, t = tf.transform.rotation, tf.transform.translation
        pts = pts @ rotation_matrix(q.x, q.y, q.z, q.w).T + np.array([t.x, t.y, t.z])
        self.last_print = time.monotonic()
        self.get_logger().info("\n" + format_report(analyze(pts, **self.cfg),
                                                    self.cfg["min_obstacle_points"]))


def main():
    rclpy.init()
    node = CorridorDebug()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
