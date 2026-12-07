#!/usr/bin/env python3
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from std_msgs.msg import Float64, String
from rcl_interfaces.msg import SetParametersResult
from PID import PID  
from geometry_msgs.msg import PoseWithCovarianceStamped


class Bluerov2DepthControl(Node):

    def __init__(self):
        super().__init__("depth_controller")
        self.get_logger().info("Initializing Bluerov2 Depth Control Node...")
        self.declare_parameter('pid.kp', 40.0)
        self.declare_parameter('pid.ki', 0.0)
        self.declare_parameter('pid.kd', 0.0)
        self.declare_parameter('pid.i_limit', 0.0)
        self.declare_parameter('target_depth', 5.0)
        self.declare_parameter('flotability', -0.15)
        self.declare_parameter('input_topic', '/depth/pose')
        self.declare_parameter('setpoint_topic', 'setpoint')
        self.declare_parameter('output_topic', 'controller/heave_force')
        self.declare_parameter('status_topic', 'controller/depth_status')
        self.declare_parameter('control_rate', 20.0)
        self.declare_parameter('enable', True)
        self.declare_parameter('hold', False)
        self.declare_parameter('inverted', False)
        self.declare_parameter('depth_th', 0.1)

        kp = self.get_parameter('pid.kp').value
        ki = self.get_parameter('pid.ki').value
        kd = self.get_parameter('pid.kd').value
        i_limit = self.get_parameter('pid.i_limit').value
        self.goal_depth = self.get_parameter('target_depth').value
        self.flotability = self.get_parameter('flotability').value
        input_topic = self.get_parameter('input_topic').value
        setpoint_topic = self.get_parameter('setpoint_topic').value
        output_topic = self.get_parameter('output_topic').value
        status_topic = self.get_parameter('status_topic').value
        self.control_rate = self.get_parameter('control_rate').value
        self.enable = self.get_parameter('enable').value
        self.hold = self.get_parameter('hold').value
        self.inverted = self.get_parameter('inverted').value
        self.depth_th = self.get_parameter('depth_th').value

        self.get_logger().info(f"input_topic: {input_topic}")
        self.get_logger().info(f"output topic: {output_topic}")
        self.get_logger().info(f"flotability: {self.flotability}")
        self.get_logger().info(f"rate: {self.control_rate}")

        self._pid = PID(kp, ki, kd, i_limit)
        self._current_depth = 0.0
        self.target = None
        self.status = "diving"
        self.init_control = True
        self.add_on_set_parameters_callback(self._on_set_parameters)

        self._output_pub = self.create_publisher(Float64, output_topic, 10)
        self._output_status_pub = self.create_publisher(String, status_topic, 10)

        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._input_sub = self.create_subscription(
            PoseWithCovarianceStamped, input_topic, self._on_depth_measurement, qos_profile=qos_profile)
        self.setpoint_sub = self.create_subscription(
            Float64, setpoint_topic, self.get_target_depth, qos_profile=qos_profile)

        self._pid.reset()
        self._timer = self.create_timer(1.0 / self.control_rate, self._control_loop)
        self.get_logger().info("Depth controller running")

    def _on_set_parameters(self, params):
        for p in params:
            if p.name == 'pid.kp':
                self._pid.kp = p.value
                self.get_logger().info(f"kp updated to: {self._pid.kp}")
            elif p.name == 'pid.ki':
                self._pid.ki = p.value
                self.get_logger().info(f"ki updated to: {self._pid.ki}")
            elif p.name == 'pid.kd':
                self._pid.kd = p.value
                self.get_logger().info(f"kd updated to: {self._pid.kd}")
            elif p.name == 'pid.i_limit':
                self._pid.i_limit = p.value
                self.get_logger().info(f"integration limit updated to: {self._pid.i_limit}")
            elif p.name == 'hold':
                self.hold = p.value
                self.init_control = True      # re-latch the depth when hold is switched on
                self.get_logger().info(f"hold mode updated: {self.hold}")
            elif p.name == 'flotability':
                self.flotability = p.value
                self.get_logger().info(f"flotability changed: {self.flotability}")
            elif p.name == 'target_depth':
                self.goal_depth = p.value
                self.get_logger().info(f"goal depth changed: {self.goal_depth}")
            elif p.name == 'enable':
                self.enable = p.value
                self.get_logger().info(
                    "Depth controller enabled" if self.enable else "Depth controller disabled")
            elif p.name == 'inverted':
                self.inverted = p.value
                self.get_logger().info(
                    "heave thrust inverted" if self.inverted else "heave thrust normal")
            elif p.name == 'depth_th':
                self.depth_th = p.value
                self.get_logger().info(f"depth threshold updated to: {self.depth_th}")
        return SetParametersResult(successful=True)

    def get_target_depth(self, msg):
        self.goal_depth = msg.data

    def _on_depth_measurement(self, msg):
        self._current_depth = -msg.pose.pose.position.z 

    # Timer callback: computes PID output and publishes the heave force
    def _control_loop(self):
        if self._pid is None or not self.enable:
            self.send_stop_force()
            return

        if self.hold:
            if self.init_control:
                self.init_control = False
                self.target = self._current_depth
        else:
            self.target = self.goal_depth

        out, dic = self._pid.update(
            self.target, self._current_depth, feedforward=self.flotability / 10)

        if abs(self._current_depth - self.target) < self.depth_th:
            self.status = "stable"
        else:
            self.status = "diving"

        status_msg = String()
        status_msg.data = self.status
        self._output_status_pub.publish(status_msg)

        force = out if self.inverted else -out

        msg = Float64()
        msg.data = force
        self._output_pub.publish(msg)

    def send_stop_force(self):
        msg_force = Float64()
        msg_force.data = 0.0
        self._output_pub.publish(msg_force)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = Bluerov2DepthControl()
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