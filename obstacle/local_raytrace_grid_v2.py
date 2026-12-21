"""
local_raytrace_grid_v2.py

Same output topics, frame, grid size and inflation as local_raytrace_grid.py,
but:
  * ray tracing is vectorized (the original looped over every point in Python)
  * the 1 Hz throttle is now a parameter (min_period, default 0.2 s)
  * optional ray_stride to trace every Nth point if the CPU is still busy

Occupied / free / unknown / inflated cells are identical to the original for
the same input cloud (checked by test_planner_v2.py).

Run:
  python3 local_raytrace_grid_v2.py --ros-args -p use_sim_time:=true \
      -p min_period:=0.2 -p ray_stride:=1
"""

import numpy as np

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
except ImportError:  # lets the pure functions be unit tested without ROS
    rclpy = None
    Node = object

RES = 0.20
LOW = np.array([-3.0, -1.5, 0.0])
HIGH = np.array([3.0, 1.5, 5.0])
SIZE = np.ceil((HIGH - LOW) / RES).astype(int)
SHAPE = tuple(SIZE)
MAX_RAY = 5.0
MIN_RAY = 0.3
CHUNK = 4000  # rays per vectorized batch (bounds memory)


def mark_occupied(pts):
    """Grid cells that contain a measured point."""
    occupied = np.zeros(SHAPE, dtype=bool)
    inside = np.all((pts >= LOW) & (pts < HIGH), axis=1)
    endpoints = pts[inside]
    if len(endpoints):
        ids = np.floor((endpoints - LOW) / RES).astype(int)
        occupied[ids[:, 0], ids[:, 1], ids[:, 2]] = True
    return occupied


def trace_free(pts, ray_stride=1):
    """Cells crossed by rays from the camera origin to each point, stopping
    half a cell short of the measured surface. Same sampling as the original
    loop: step RES/2, limit min(distance - RES/2, MAX_RAY)."""
    free = np.zeros(SHAPE, dtype=bool)
    if ray_stride > 1:
        pts = pts[::ray_stride]
    dist = np.linalg.norm(pts, axis=1)
    keep = dist >= MIN_RAY
    pts, dist = pts[keep], dist[keep]
    if not len(pts):
        return free

    step = RES / 2
    lengths = np.arange(0.0, MAX_RAY, step)                 # (K,)
    for s in range(0, len(pts), CHUNK):
        p = pts[s:s + CHUNK]
        d = dist[s:s + CHUNK]
        direction = p / d[:, None]                           # (n, 3)
        limit = np.minimum(d - RES / 2, MAX_RAY)             # (n,)
        along = lengths[None, :] < limit[:, None]            # (n, K)
        samples = lengths[None, :, None] * direction[:, None, :]  # (n, K, 3)
        inside = np.all((samples >= LOW) & (samples < HIGH), axis=2) & along
        picked = samples[inside]
        if not len(picked):
            continue
        ids = np.floor((picked - LOW) / RES).astype(int)
        free[ids[:, 0], ids[:, 1], ids[:, 2]] = True
    return free


def inflate(occupied):
    """Same inflation as the original: horizontal 0.45 m, vertical 0.20 m
    (X/Z horizontal, Y vertical in the optical frame)."""
    inflated = occupied.copy()
    for dx in range(-3, 4):
        for dy in range(-2, 3):
            for dz in range(-3, 4):
                horizontal = np.hypot(max(abs(dx) - 1, 0) * RES,
                                      max(abs(dz) - 1, 0) * RES)
                vertical = max(abs(dy) - 1, 0) * RES
                if horizontal > 0.45 or vertical > 0.20:
                    continue
                source, dest = [], []
                for offset, size in zip((dx, dy, dz), SIZE):
                    if offset >= 0:
                        source.append(slice(0, size - offset))
                        dest.append(slice(offset, size))
                    else:
                        source.append(slice(-offset, size))
                        dest.append(slice(0, size + offset))
                inflated[tuple(dest)] |= occupied[tuple(source)]
    return inflated


def build_grids(pts, ray_stride=1):
    """pts: (N, 3) float array in the camera optical frame (x right, y down,
    z forward). Returns occupied, free, unknown, inflated boolean grids."""
    pts = np.asarray(pts, dtype=np.float32)
    valid = np.all(np.isfinite(pts), axis=1) & (pts[:, 2] > MIN_RAY)
    pts = pts[valid]
    occupied = mark_occupied(pts)
    free = trace_free(pts, ray_stride)
    free[occupied] = False          # a measured cell always overrides free
    inflated = inflate(occupied)
    unknown = ~(occupied | free)
    return occupied, free, unknown, inflated


class RaytraceGrid(Node):
    def __init__(self):
        super().__init__('local_raytrace_grid')
        self.declare_parameter('min_period', 0.2)
        self.declare_parameter('ray_stride', 1)
        self.min_period = float(self.get_parameter('min_period').value)
        self.ray_stride = max(1, int(self.get_parameter('ray_stride').value))

        self.pubs = {
            name: self.create_publisher(
                PointCloud2, '/local_planner/raytrace/' + name + '_voxels', 10)
            for name in ['free', 'occupied', 'unknown', 'inflated']
        }
        self.create_subscription(
            PointCloud2, '/zed/cloud', self.callback, qos_profile_sensor_data)
        self.last_update = None
        self.get_logger().info(
            f'3D ray tracing ready (min_period={self.min_period}s, '
            f'ray_stride={self.ray_stride})')

    def publish(self, name, mask, header):
        indices = np.argwhere(mask)
        centers = (LOW + (indices + 0.5) * RES).astype(np.float32)
        self.pubs[name].publish(
            point_cloud2.create_cloud_xyz32(header, centers.tolist()))

    def callback(self, msg):
        now = self.get_clock().now()
        if self.last_update is not None:
            elapsed = (now - self.last_update).nanoseconds / 1e9
            if 0 <= elapsed < self.min_period:
                return
        self.last_update = now

        try:
            pts = point_cloud2.read_points_numpy(
                msg, field_names=['x', 'y', 'z'], skip_nans=True)
        except Exception as e:
            self.get_logger().error(str(e))
            return
        if not msg.header.frame_id or pts.size == 0:
            self.get_logger().warn('Invalid or empty cloud')
            return

        t0 = self.get_clock().now()
        occupied, free, unknown, inflated = build_grids(pts, self.ray_stride)
        for name, mask in [('occupied', occupied), ('free', free),
                           ('unknown', unknown), ('inflated', inflated)]:
            self.publish(name, mask, msg.header)
        took = (self.get_clock().now() - t0).nanoseconds / 1e6
        self.get_logger().info(
            f'FREE={free.sum()} OCCUPIED={occupied.sum()} '
            f'UNKNOWN={unknown.sum()} INFLATED={inflated.sum()} '
            f'({took:.0f} ms)')


def main():
    rclpy.init()
    node = RaytraceGrid()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
