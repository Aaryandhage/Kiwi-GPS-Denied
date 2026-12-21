import time
import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String

RES = 0.20
LOW = np.array([-3.0, -1.5, 0.0])
HIGH = np.array([3.0, 1.5, 5.0])
FRAME = 'iris_with_zed2i/zed_left_camera_frame/zed_left_camera'


class Feasibility(Node):
    def __init__(self):
        super().__init__('local_path_feasibility')

        self.pending = {}
        self.latest = None
        self.last_rx = None

        self.pub = self.create_publisher(
            String, '/local_planner/path_feasibility', 10)

        for layer in ['free', 'occupied', 'inflated']:
            topic = f'/local_planner/raytrace/{layer}_voxels'
            self.create_subscription(
                PointCloud2, topic,
                lambda msg, name=layer: self.receive(name, msg),
                qos_profile_sensor_data)

        self.create_timer(0.5, self.check)
        self.get_logger().info('Path feasibility checker ready')

    def receive(self, layer, msg):
        if msg.header.frame_id != FRAME:
            return

        stamp = (
            msg.header.stamp.sec,
            msg.header.stamp.nanosec
        )

        try:
            xyz = point_cloud2.read_points_numpy(
                msg, field_names=['x', 'y', 'z'],
                skip_nans=True)
            ids = np.floor(
                (xyz - LOW) / RES).astype(int)
            cells = set(map(tuple, ids))
        except Exception as e:
            self.get_logger().error(str(e))
            return

        data = self.pending.setdefault(stamp, {})
        data[layer] = cells

        if all(k in data for k in
               ['free', 'occupied', 'inflated']):
            self.latest = data
            self.last_rx = time.monotonic()
            self.pending.clear()
        elif len(self.pending) > 5:
            oldest = sorted(self.pending)[0]
            self.pending.pop(oldest, None)

    def check(self):
        result = 'BLOCKED: no synchronized map'

        if self.latest is not None and self.last_rx is not None:
            age = time.monotonic() - self.last_rx

            if age > 2.5:
                result = 'BLOCKED: stale map'
            else:
                free = self.latest['free']
                occupied = self.latest['occupied']
                inflated = self.latest['inflated']


                obstacle_count = 0
                unknown_count = 0
                checked_count = 0
                first_obstacle = None
                first_unknown = None
                unknown_points = []

                # Diagnostic sampled corridor, not flight clearance.
                for z in np.arange(0.6, 2.01, 0.2):
                    for x in np.arange(-0.3, 0.31, 0.2):
                        for y in np.arange(-0.2, 0.21, 0.2):
                            p = np.array([x, y, z])
                            idx = tuple(np.floor(
                                (p - LOW) / RES).astype(int))
                            checked_count += 1

                            if idx in inflated or idx in occupied:
                                obstacle_count += 1
                                if first_obstacle is None:
                                    first_obstacle = z
                            elif idx not in free:
                                unknown_count += 1
                                if first_unknown is None:
                                    first_unknown = z
                                if len(unknown_points) < 8:
                                    unknown_points.append(
                                        tuple(np.round(p, 2))
                                    )

                if obstacle_count:
                    result = (
                        f'BLOCKED: OBSTACLE '
                        f'{obstacle_count} samples; '
                        f'first z={first_obstacle:.1f}m; '
                        f'UNKNOWN={unknown_count}'
                    )
                elif unknown_count:
                    result = (
                        f'BLOCKED: UNKNOWN '
                        f'{unknown_count}/{checked_count} samples; '
                        f'first z={first_unknown:.1f}m; cells={unknown_points}'
                    )
                else:
                    result = 'SAFE: sampled corridor verified'

        self.pub.publish(String(data=result))
        self.get_logger().info(result)


def main():
    rclpy.init()
    node = Feasibility()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
