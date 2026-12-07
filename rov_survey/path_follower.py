#!/usr/bin/env python3
import math
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from std_msgs.msg import Float64
from PID import PID
from nav_msgs.msg import Odometry
from scipy.spatial.transform import Rotation


def yaw_of(q):
    yaw, _, _ = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler('ZYX')
    return yaw


def clamp(v, lim):
    return max(-lim, min(lim, v))


class PathFollower(Node):

    def __init__(self):
        super().__init__("path_follower")
        self.get_logger().info("Initializing Path Follower Node...")
        self.declare_parameter('setpoint_topic', '/mission/setpoint')
        self.declare_parameter('odom_topic', '/imu_dvl_ekf/odometry')
        self.declare_parameter('surge_topic', '/controller/surge_force')
        self.declare_parameter('sway_topic', '/controller/sway_force')
        self.declare_parameter('yaw_topic', '/controller/yaw_torque')

        self.declare_parameter('surge_kp', 200.0)
        self.declare_parameter('surge_ki', 2.0)
        self.declare_parameter('surge_kd', 0.0)
        self.declare_parameter('surge_i_limit', 40.0)
        self.declare_parameter('surge_ff', 00.0)       # force per m/s of desired velocity

        self.declare_parameter('sway_kp', 40.0)
        self.declare_parameter('sway_ki', 0.0)
        self.declare_parameter('sway_kd', 0.0)
        self.declare_parameter('sway_i_limit', 0.0)
        self.declare_parameter('sway_ff', 0.0)

        self.declare_parameter('yaw_kp', 1.0)
        self.declare_parameter('yaw_ki', 0.0)
        self.declare_parameter('yaw_kd', 0.0)
        self.declare_parameter('yaw_i_limit', 0.0)
        self.declare_parameter('yaw_ff', 1.0)          # torque per rad/s of desired yaw rate

        self.declare_parameter('max_force', 160.0)
        self.declare_parameter('max_yaw_torque', 5.0)
        self.declare_parameter('invert_sway', False)
        self.declare_parameter('invert_yaw', False)
        self.declare_parameter('setpoint_timeout', 0.5)
        self.declare_parameter('control_rate', 20.0)

        setpoint_topic = self.get_parameter('setpoint_topic').value
        odom_topic = self.get_parameter('odom_topic').value

        def pid(name, angle=False):
            g = lambda k: self.get_parameter(f'{name}_{k}').value
            return PID(g('kp'), g('ki'), g('kd'), g('i_limit'), angle=angle)

        self.surge_pid = pid('surge')
        self.sway_pid = pid('sway')
        self.yaw_pid = pid('yaw', angle=True)
        self.surge_ff = self.get_parameter('surge_ff').value
        self.sway_ff = self.get_parameter('sway_ff').value
        self.yaw_ff = self.get_parameter('yaw_ff').value

        self.max_force = self.get_parameter('max_force').value
        self.max_yaw_torque = self.get_parameter('max_yaw_torque').value
        self.sway_sign = -1.0 if self.get_parameter('invert_sway').value else 1.0
        self.yaw_sign = -1.0 if self.get_parameter('invert_yaw').value else 1.0
        self.sp_timeout = self.get_parameter('setpoint_timeout').value
        self.control_rate = self.get_parameter('control_rate').value

        self.current_pose = None        # (x, y, yaw)
        self.setpoint = None            # (x, y, yaw, vx, vy, wz), world frame
        self.setpoint_time = None

        self.surge_pub = self.create_publisher(Float64, self.get_parameter('surge_topic').value, 10)
        self.sway_pub = self.create_publisher(Float64, self.get_parameter('sway_topic').value, 10)
        self.yaw_pub = self.create_publisher(Float64, self.get_parameter('yaw_topic').value, 10)

        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._input_sub = self.create_subscription(
            Odometry, odom_topic, self.get_pose, qos_profile=qos_profile)
        self.setpoint_sub = self.create_subscription(
            Odometry, setpoint_topic, self.get_setpoint, qos_profile=qos_profile)

        self._timer = self.create_timer(1.0 / self.control_rate, self._control_loop)
        self.get_logger().info(f"Path follower running: {setpoint_topic} vs {odom_topic}")

    def get_pose(self, msg: Odometry):
        p = msg.pose.pose.position
        self.current_pose = (p.x, p.y, yaw_of(msg.pose.pose.orientation))

    def get_setpoint(self, msg: Odometry):
        p = msg.pose.pose.position
        v = msg.twist.twist
        self.setpoint = (p.x, p.y, yaw_of(msg.pose.pose.orientation),
                         v.linear.x, v.linear.y, v.angular.z)
        self.setpoint_time = self.get_clock().now()

    def _control_loop(self):
        if self.current_pose is None or self.setpoint is None:
            return
        age = (self.get_clock().now() - self.setpoint_time).nanoseconds * 1e-9
        if age > self.sp_timeout:
            self.send_stop_force()
            return

        x, y, yaw = self.current_pose
        xd, yd, yawd, vxd, vyd, wzd = self.setpoint

        # world -> body (rotate by -yaw)
        c, s = math.cos(yaw), math.sin(yaw)
        ex, ey = xd - x, yd - y
        ex_b, ey_b = c * ex + s * ey, -s * ex + c * ey
        vx_b, vy_b = c * vxd + s * vyd, -s * vxd + c * vyd

        now = self.get_clock().now().nanoseconds * 1e-9
        surge, _ = self.surge_pid.update(ex_b, 0.0, feedforward=self.surge_ff * vx_b, now=now)
        sway, _ = self.sway_pid.update(ey_b, 0.0, feedforward=self.sway_ff * vy_b, now=now)
        yaw_t, _ = self.yaw_pid.update(yawd, yaw, feedforward=self.yaw_ff * wzd, now=now)

        self.publish(self.surge_pub, clamp(surge, self.max_force))
        self.publish(self.sway_pub, self.sway_sign * clamp(sway, self.max_force))
        self.publish(self.yaw_pub, self.yaw_sign * clamp(yaw_t, self.max_yaw_torque))

    @staticmethod
    def publish(pub, value):
        msg = Float64()
        msg.data = float(value)
        pub.publish(msg)

    def send_stop_force(self):
        for pub in (self.surge_pub, self.sway_pub, self.yaw_pub):
            self.publish(pub, 0.0)
        for pid in (self.surge_pid, self.sway_pid, self.yaw_pid):
            pid.reset()


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = PathFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.send_stop_force()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
