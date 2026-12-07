#!/usr/bin/env python3
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from std_msgs.msg import Float64
from geometry_msgs.msg import Twist


class Controller(Node):
    def __init__(self):
        super().__init__('Controller')

        self.declare_parameter('input_topic', '/controller/heave_force')   # heave
        self.declare_parameter('surge_topic', '/controller/surge_force')
        self.declare_parameter('sway_topic', '/controller/sway_force')
        self.declare_parameter('yaw_topic', '/controller/yaw_torque')
        self.declare_parameter('output_topic', '/cmd_vel')
        self.declare_parameter('rate', 50.0)
        self.declare_parameter('cmd_timeout', 0.5)   # [s]

        heave_topic = self.get_parameter('input_topic').value
        surge_topic = self.get_parameter('surge_topic').value
        sway_topic = self.get_parameter('sway_topic').value
        yaw_topic = self.get_parameter('yaw_topic').value
        out_topic = self.get_parameter('output_topic').value
        self.timeout = self.get_parameter('cmd_timeout').value

        # channel name -> [last value, time of last message]
        self.cmds = {'surge': [0.0, None], 'sway': [0.0, None],
                     'heave': [0.0, None], 'yaw': [0.0, None]}

        self.get_logger().info(
            f'Controller: surge <- {surge_topic}, sway <- {sway_topic}, heave <- {heave_topic}, '
            f'yaw <- {yaw_topic}, publishing to {out_topic}')
        self.pub = self.create_publisher(Twist, out_topic, 10)
        self.create_subscription(Float64, surge_topic, lambda m: self.store('surge', m), 10)
        self.create_subscription(Float64, sway_topic, lambda m: self.store('sway', m), 10)
        self.create_subscription(Float64, heave_topic, lambda m: self.store('heave', m), 10)
        self.create_subscription(Float64, yaw_topic, lambda m: self.store('yaw', m), 10)
        self.create_timer(1.0 / self.get_parameter('rate').value, self.publish)

    def store(self, name, msg: Float64):
        self.cmds[name] = [msg.data, self.get_clock().now()]

    def value(self, name):
        """Latest command of a channel, or 0 if it is missing or too old."""
        val, stamp = self.cmds[name]
        if stamp is None:
            return 0.0
        age = (self.get_clock().now() - stamp).nanoseconds * 1e-9
        return val if age <= self.timeout else 0.0

    def publish(self):
        msg = Twist()
        msg.linear.x = self.value('surge')
        msg.linear.y = self.value('sway')
        msg.linear.z = self.value('heave')
        msg.angular.z = self.value('yaw')
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = Controller()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
