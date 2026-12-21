"""
local_map_memory.py

Gives the planner a short-term memory of obstacles it has already seen.

Problem it fixes: gps_denied.py checks the detour lane using only the occupied
voxels visible in the CURRENT frame. Close to a wall the side lanes fall
outside the camera view, so obstacles seen a few seconds earlier are forgotten
and "unseen" is treated as "free".

What it does:
  in : /local_planner/raytrace/occupied_voxels   (camera frame, from the grid node)
  out: /local_planner/memory/occupied_voxels     (odom_icp frame, remembered + current)

Each voxel is stored in the odometry frame with the time it was last seen.
Voxels expire after `ttl` seconds or when they are further than `radius` metres
from the drone. The map is for a STATIC world: a moving obstacle leaves a
ghost for up to `ttl` seconds. It uses odometry, so drift limits how long
memory can be trusted, which is why the default ttl is short.

Use it by pointing the planner at the output:
  python3 gps_denied.py --ros-args -p use_sim_time:=true -p min_obstacle_points:=3 \
      -p cloud_stride:=1 -r /rtabmap/local_grid_obstacle:=/local_planner/memory/occupied_voxels
"""

import numpy as np

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    import tf2_ros
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
except ImportError:  # lets VoxelMemory be unit tested without ROS
    rclpy = None
    Node = object


class VoxelMemory:
    """Occupied voxels in a fixed frame, each with its last-seen time."""

    def __init__(self, res=0.2, ttl=30.0, radius=8.0):
        self.res, self.ttl, self.radius = float(res), float(ttl), float(radius)
        self.cells = {}                                   # (i, j, k) -> last seen time

    def add(self, pts, now):
        pts = np.asarray(pts, dtype=float).reshape(-1, 3)
        pts = pts[np.all(np.isfinite(pts), axis=1)]
        if not len(pts):
            return
        for key in {tuple(k) for k in np.floor(pts / self.res).astype(int)}:
            self.cells[key] = now                         # new or refreshed

    def prune(self, now, center=None):
        keep = {}
        for key, seen in self.cells.items():
            if now - seen > self.ttl:
                continue
            if center is not None:
                c = (np.array(key) + 0.5) * self.res
                if np.linalg.norm(c - center) > self.radius:
                    continue
            keep[key] = seen
        self.cells = keep

    def points(self):
        if not self.cells:
            return np.empty((0, 3), dtype=np.float32)
        return ((np.array(list(self.cells)) + 0.5) * self.res).astype(np.float32)


def transform_points(pts, rot, trans):
    return np.asarray(pts, dtype=float).reshape(-1, 3) @ np.asarray(rot).T + np.asarray(trans)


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


class MapMemory(Node):
    def __init__(self):
        super().__init__('local_map_memory')
        self.declare_parameter('in_topic', '/local_planner/raytrace/occupied_voxels')
        self.declare_parameter('out_topic', '/local_planner/memory/occupied_voxels')
        self.declare_parameter('world_frame', 'odom_icp')
        self.declare_parameter('body_frame', 'base_link')
        self.declare_parameter('ttl', 30.0)
        self.declare_parameter('radius', 8.0)
        self.declare_parameter('res', 0.2)
        self.declare_parameter('publish_rate', 5.0)
        g = lambda k: self.get_parameter(k).value
        self.world, self.body = g('world_frame'), g('body_frame')
        self.mem = VoxelMemory(g('res'), g('ttl'), g('radius'))
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, self)
        self.pub = self.create_publisher(PointCloud2, g('out_topic'), 10)
        self.create_subscription(PointCloud2, g('in_topic'), self.on_cloud, qos_profile_sensor_data)
        self.create_timer(1.0 / float(g('publish_rate')), self.tick)
        self.get_logger().info(f"memory: {g('in_topic')} -> {g('out_topic')} in {self.world} "
                               f"(ttl {g('ttl')} s, radius {g('radius')} m)")

    def now_sec(self):
        return self.get_clock().now().nanoseconds / 1e9

    def lookup(self, source):
        try:
            tf = self.buffer.lookup_transform(self.world, source, Time())
        except Exception as exc:
            self.get_logger().warning(f'no TF {source} -> {self.world}: {exc}', throttle_duration_sec=2.0)
            return None
        q, t = tf.transform.rotation, tf.transform.translation
        return rotation_matrix(q.x, q.y, q.z, q.w), np.array([t.x, t.y, t.z])

    def on_cloud(self, msg):
        tf = self.lookup(msg.header.frame_id)
        if tf is None:
            return
        pts = np.asarray(point_cloud2.read_points_numpy(msg, field_names=['x', 'y', 'z'],
                                                        skip_nans=True), dtype=float).reshape(-1, 3)
        self.mem.add(transform_points(pts, *tf), self.now_sec())

    def tick(self):
        body = self.lookup(self.body)
        if body is None:
            return
        self.mem.prune(self.now_sec(), center=body[1])
        msg = point_cloud2.create_cloud_xyz32(
            self._header(), self.mem.points().tolist())
        self.pub.publish(msg)

    def _header(self):
        from std_msgs.msg import Header
        h = Header()
        h.stamp = self.get_clock().now().to_msg()
        h.frame_id = self.world
        return h


def main():
    rclpy.init()
    node = MapMemory()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
