#!/usr/bin/env python3
"""Republish an IMU topic with its covariance matrices filled in.

Gazebo leaves all IMU covariances at 0. This node copies each message and sets diagonal
covariances from the sensor noise (1-sigma per sample, as in the SDF <noise><stddev>).
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu


def diag(std):
    v = float(std) ** 2
    return [v, 0.0, 0.0, 0.0, v, 0.0, 0.0, 0.0, v]


class ImuCovariance(Node):
    def __init__(self):
        super().__init__('imu_covariance')
        self.declare_parameter('input_topic', '/imu')
        self.declare_parameter('output_topic', '/imu/data')
        self.declare_parameter('orientation_std', 0.02)   # rad
        self.declare_parameter('gyro_std', 0.009)         # rad/s   (SDF angular_velocity stddev)
        self.declare_parameter('accel_std', 0.02)         # m/s^2   (SDF linear_acceleration stddev)
        self.declare_parameter('has_orientation', True)   # False: mark orientation as not provided

        g = lambda n: self.get_parameter(n).value
        self.orientation_cov = diag(g('orientation_std')) if g('has_orientation') \
            else [-1.0] + [0.0] * 8                         # ROS convention: -1 = no orientation
        self.gyro_cov = diag(g('gyro_std'))
        self.accel_cov = diag(g('accel_std'))

        self.pub = self.create_publisher(Imu, g('output_topic'), qos_profile_sensor_data)
        self.create_subscription(Imu, g('input_topic'), self.cb, qos_profile_sensor_data)
        self.get_logger().info(f'{g("input_topic")} -> {g("output_topic")} with covariances: '
                               f'orientation {g("orientation_std")} rad, gyro {g("gyro_std")} rad/s, '
                               f'accel {g("accel_std")} m/s^2')

    def cb(self, msg: Imu):
        msg.orientation_covariance = self.orientation_cov
        msg.angular_velocity_covariance = self.gyro_cov
        msg.linear_acceleration_covariance = self.accel_cov
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = ImuCovariance()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
