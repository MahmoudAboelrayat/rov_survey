#!/usr/bin/env python3
import math
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
from scipy.spatial.transform import Rotation


class ObjectDetection(Node):
    def __init__(self):
        super().__init__('object_detection')

        self.declare_parameter('sonar_topic', '/sonar')
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('odom_topic', '/imu_dvl_ekf/odometry')
        self.declare_parameter('frame_id', 'odom')
        self.declare_parameter('map_size', 20.0)            # [m], square map centred on the start pose
        self.declare_parameter('resolution', 0.1)           # [m / cell]
        self.declare_parameter('sonar_offset', [0.18, 0.0, -0.095])  # ping_link in base_link [m]
        self.declare_parameter('rate', 1.0)                 # map publish rate [Hz]
        self.declare_parameter('vertical_min', 0.0)         # sonar vertical FOV, from model.sdf [rad]
        self.declare_parameter('vertical_max', 0.14835)

        sonar_topic = self.get_parameter('sonar_topic').value
        map_topic = self.get_parameter('map_topic').value
        odom_topic = self.get_parameter('odom_topic').value
        self.frame_id = self.get_parameter('frame_id').value
        self.map_size = self.get_parameter('map_size').value
        self.res = self.get_parameter('resolution').value
        self.sonar_offset = np.array(self.get_parameter('sonar_offset').value, dtype=float)
        self.v_min = self.get_parameter('vertical_min').value
        self.v_max = self.get_parameter('vertical_max').value

        self.n = int(math.ceil(self.map_size / self.res))
        self.map = np.full((self.n, self.n), -1, dtype=np.int8)   # [row=y, col=x], -1 unknown
        self.origin = None       

        self.pose = None        
        self.R = None            

        self.create_subscription(LaserScan, sonar_topic, self.sonar_cb, 10)
        self.create_subscription(Odometry, odom_topic, self.odom_cb, 10)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.map_pub = self.create_publisher(OccupancyGrid, map_topic, map_qos)

        self.create_timer(1.0 / self.get_parameter('rate').value, self.publish)

    def odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.pose = np.array([p.x, p.y, p.z])
        self.R = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        if self.origin is None:
            half = self.n * self.res / 2.0
            self.origin = (p.x - half, p.y - half)
            self.get_logger().info(
                f'Map {self.map_size:.0f} m x {self.map_size:.0f} m centred on ({p.x:.2f}, {p.y:.2f})')

    def to_cell(self, x, y):
        i = int((x - self.origin[0]) / self.res)
        j = int((y - self.origin[1]) / self.res)
        if 0 <= i < self.n and 0 <= j < self.n:
            return i, j
        return None

    def sonar_cb(self, msg: LaserScan):
        if self.pose is None:
            return
        s_world = self.pose + self.R @ self.sonar_offset
        s_cell = self.to_cell(s_world[0], s_world[1])

        n_h = int(round((msg.angle_max - msg.angle_min) / msg.angle_increment)) + 1 \
            if msg.angle_increment > 0 else 1
        n_v = max(1, len(msg.ranges) // n_h)
        v_step = (self.v_max - self.v_min) / (n_v - 1) if n_v > 1 else 0.0

        for idx, r in enumerate(msg.ranges):
            if not np.isfinite(r) or r < msg.range_min:
                continue
            hit = r < msg.range_max
            r = min(r, msg.range_max)
            row, col = divmod(idx, n_h)
            az = msg.angle_min + col * msg.angle_increment      # horizontal angle
            el = self.v_min + row * v_step                       # vertical angle

            d = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
            p_body = self.sonar_offset + r * d
            p_world = self.pose + self.R @ p_body

            if s_cell is not None:
                n_steps = max(1, int(r / self.res))
                for k in range(n_steps):
                    f = s_world + (p_world - s_world) * k / n_steps
                    c = self.to_cell(f[0], f[1])
                    if c is not None and self.map[c[1], c[0]] != 100:
                        self.map[c[1], c[0]] = 0

            if hit:
                c = self.to_cell(p_world[0], p_world[1])
                if c is not None:
                    self.map[c[1], c[0]] = 100          # occupied

    def publish(self):
        if self.origin is None:
            return
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.info.resolution = float(self.res)
        msg.info.width = self.n
        msg.info.height = self.n
        msg.info.origin.position.x = float(self.origin[0])
        msg.info.origin.position.y = float(self.origin[1])
        msg.info.origin.orientation.w = 1.0
        msg.data = self.map.flatten().tolist()
        self.map_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = ObjectDetection()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
