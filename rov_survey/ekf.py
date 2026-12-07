#!/usr/bin/env python3

import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TwistWithCovarianceStamped, PoseWithCovarianceStamped
from scipy.spatial.transform import Rotation
from tf2_ros import Buffer, TransformListener, TransformException


P_, V_, A_ = slice(0, 3), slice(3, 6), slice(6, 9)
N = 9
GRAVITY = np.array([0.0, 0.0, -9.81])     


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def rot(phi, th, psi):
    # rotation matrix
    return Rotation.from_euler('ZYX', [psi, th, phi]).as_matrix()


def euler_rate_matrix(phi, th):
    # T matrix
    return np.array([[1, math.sin(phi) * math.tan(th), math.cos(phi) * math.tan(th)],
                     [0, math.cos(phi), -math.sin(phi)],
                     [0, math.sin(phi) / math.cos(th), math.cos(phi) / math.cos(th)]])


def dR_deuler(phi, th, psi):
    # paraital drivatives of the rotation matrix 
    cph, sph = math.cos(phi), math.sin(phi)
    cth, sth = math.cos(th), math.sin(th)
    cps, sps = math.cos(psi), math.sin(psi)
    dR_dphi = np.array([
        [0, cps*sth*cph + sps*sph, -cps*sth*sph + sps*cph],
        [0, sps*sth*cph - cps*sph, -sps*sth*sph - cps*cph],
        [0, cth*cph,               -cth*sph]])
    dR_dth = np.array([
        [-cps*sth, cps*cth*sph, cps*cth*cph],
        [-sps*sth, sps*cth*sph, sps*cth*cph],
        [-cth,     -sth*sph,    -sth*cph]])
    dR_dpsi = np.array([
        [-sps*cth, -sps*sth*sph - cps*cph, -sps*sth*cph + cps*sph],
        [ cps*cth,  cps*sth*sph - sps*cph,  cps*sth*cph + sps*sph],
        [0, 0, 0]])
    return dR_dphi, dR_dth, dR_dpsi


class EKF(Node):
    def __init__(self):
        super().__init__('imu_dvl_ekf')

        self.declare_parameter('imu_topic', '/imu/data')
        self.declare_parameter('dvl_topic', '/dvl/velocity')
        self.declare_parameter('depth_topic', '/depth/pose')
        self.declare_parameter('init_odom_topic', '/odometry')
        self.declare_parameter('output_topic', '/imu_dvl_ekf/odometry')
        self.declare_parameter('world_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('rate', 50.0)              # output rate [Hz]

        # IMU noise: taken from the message covariances; these densities are only the
        # fallback when a message has no valid covariance
        self.declare_parameter('accel_noise', 0.05)    # (m/s^2)/sqrt(Hz)
        self.declare_parameter('gyro_noise', 0.005)    # (rad/s)/sqrt(Hz)

        # initial 1-sigma uncertainty
        self.declare_parameter('init_pos_std', 0.1)          # m
        self.declare_parameter('init_vel_std', 0.05)         # m/s
        self.declare_parameter('init_att_std', 0.02)         # rad

        # measurement noise, used when a message carries no valid covariance
        self.declare_parameter('dvl_noise_std', 0.01)         # m/s
        self.declare_parameter('depth_noise_std', 0.02)       # m

        g = lambda n: self.get_parameter(n).value
        self.world_frame = g('world_frame')
        self.base_frame = g('base_frame')
        self.dvl_R_default = np.eye(3) * g('dvl_noise_std')**2
        self.depth_R_default = np.array([[g('depth_noise_std')**2]])
        self.init_std = [g('init_pos_std')] * 3 + [g('init_vel_std')] * 3 + [g('init_att_std')] * 3

        self.accel_density2 = g('accel_noise')**2
        self.gyro_density2 = g('gyro_noise')**2
        self.gyro_cov = np.eye(3) * self.gyro_density2   # last per-sample gyro covariance (output)

        self.X = np.zeros(N)
        self.P = np.eye(N)
        self.initialized = False

        self.omega = np.zeros(3)          # last body angular rate (DVL lever arm, output)
        self.last_time = None             # time of the last prediction [s]
        self.last_stamp = None            # its ROS stamp, used for the output

        # sensor mounting from TF, cached per frame_id: (R sensor->base, sensor position in base)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.mounts = {}

        self.init_sub = self.create_subscription(
            Odometry, g('init_odom_topic'), self.init_callback, 10)
        self.create_subscription(Imu, g('imu_topic'), self.imu_callback, qos_profile_sensor_data)
        self.create_subscription(TwistWithCovarianceStamped, g('dvl_topic'), self.dvl_callback,
                                 qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, g('depth_topic'), self.depth_callback, 10)
        self.pub = self.create_publisher(Odometry, g('output_topic'), 10)
        self.create_timer(1.0 / g('rate'), self.publish)

        self.get_logger().info(
            f'EKF: imu {g("imu_topic")}, dvl {g("dvl_topic")}, depth {g("depth_topic")} '
            f'-> {g("output_topic")}; waiting for initial state on {g("init_odom_topic")}')

    def mount(self, frame_id):
        if frame_id in self.mounts:
            return self.mounts[frame_id]
        try:
            tf = self.tf_buffer.lookup_transform(self.base_frame, frame_id, Time())
        except TransformException as e:
            self.get_logger().warn(f'No TF {self.base_frame} <- {frame_id}: {e}',
                                   throttle_duration_sec=5.0)
            return None
        q, t = tf.transform.rotation, tf.transform.translation
        m = (Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix(), np.array([t.x, t.y, t.z]))
        self.mounts[frame_id] = m          # static mounting: look it up once
        self.get_logger().info(f'Mounting of {frame_id}: t={np.round(m[1], 3)}, '
                               f'rpy={np.round(Rotation.from_matrix(m[0]).as_euler("xyz"), 3)}')
        return m

    # ------------------------------------------------------------------ init
    def init_callback(self, msg: Odometry):
        if self.initialized:
            return
        p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist.linear
        yaw, pitch, roll = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler('ZYX')
        self.X[:] = 0.0
        self.X[P_] = [p.x, p.y, p.z]
        self.X[A_] = [roll, pitch, yaw]
        self.X[V_] = rot(roll, pitch, yaw) @ np.array([v.x, v.y, v.z])   # body twist -> world
        self.P = np.diag(np.square(self.init_std))
        self.last_time = None
        self.initialized = True
        self.destroy_subscription(self.init_sub)
        self.get_logger().info(
            f'Initialized: pos={np.round(self.X[P_], 3)}, rpy={np.round(self.X[A_], 3)}')

    def imu_callback(self, msg: Imu):
        if not self.initialized:
            return
        m = self.mount(msg.header.frame_id)
        if m is None:
            return
        R_bs, _ = m
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        if self.last_time is None:
            self.last_time, self.last_stamp = t, msg.header.stamp
            return

        dt = t - self.last_time
        if dt <= 0.0:
            return
        a = msg.linear_acceleration
        w = msg.angular_velocity

        # per-sample noise covariance of this reading, rotated into base_link;
        # fallback: density^2 / dt (same white noise expressed per sample)
        cov_a = np.array(msg.linear_acceleration_covariance).reshape(3, 3)
        cov_g = np.array(msg.angular_velocity_covariance).reshape(3, 3)
        if not np.all(np.diag(cov_a) > 0):
            cov_a = np.eye(3) * self.accel_density2 / dt
        if not np.all(np.diag(cov_g) > 0):
            cov_g = np.eye(3) * self.gyro_density2 / dt
        Sigma = np.zeros((6, 6))
        Sigma[0:3, 0:3] = R_bs @ cov_a @ R_bs.T
        Sigma[3:6, 3:6] = R_bs @ cov_g @ R_bs.T
        self.gyro_cov = Sigma[3:6, 3:6]

        self.predict(R_bs @ np.array([a.x, a.y, a.z]), R_bs @ np.array([w.x, w.y, w.z]), dt, Sigma)
        self.last_time, self.last_stamp = t, msg.header.stamp

    def predict(self, f, w, dt, Sigma):
        """f, w: specific force and angular rate in base_link.
        Sigma: 6x6 per-sample covariance of [f, w] (base_link)."""
        x = self.X
        phi, th, psi = x[A_]
        R = rot(phi, th, psi)
        T = euler_rate_matrix(phi, th)
        a = R @ f + GRAVITY                     # world acceleration

        # Jacobian at the state before the step
        dRp, dRt, dRy = dR_deuler(phi, th, psi)
        G = np.column_stack([dRp @ f, dRt @ f, dRy @ f])
        cph, sph = math.cos(phi), math.sin(phi)
        cth, sth, tth = math.cos(th), math.sin(th), math.tan(th)
        _, wy, wz = w
        W = np.zeros((3, 3))
        W[:, 0] = [cph*tth*wy - sph*tth*wz, -sph*wy - cph*wz, (cph*wy - sph*wz) / cth]
        W[:, 1] = [(sph*wy + cph*wz) / cth**2, 0.0, (sph*wy + cph*wz) * sth / cth**2]

        I3 = np.eye(3)
        F = np.eye(N)
        F[P_, V_] = I3 * dt
        F[P_, A_] = 0.5 * dt**2 * G
        F[V_, A_] = dt * G
        F[A_, A_] = I3 + dt * W

        # noise: accel -> v (through R), gyro -> attitude (through T)
        L = np.zeros((N, 6))
        L[V_, 0:3] = R
        L[A_, 3:6] = T

        x[P_] += x[V_] * dt + 0.5 * a * dt**2
        x[V_] += a * dt
        x[A_] += T @ w * dt
        x[A_] = wrap(x[A_])

        # a reading with noise covariance Sigma, held for dt: velocity / attitude error = noise * dt
        self.P = F @ self.P @ F.T + L @ Sigma @ L.T * dt**2
        self.P = 0.5 * (self.P + self.P.T)
        self.omega = w

    def update(self, y, H, R_meas):
        S = H @ self.P @ H.T + R_meas
        K = self.P @ H.T @ np.linalg.inv(S)
        self.X = self.X + K @ y
        self.X[A_] = wrap(self.X[A_])
        I_KH = np.eye(N) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R_meas @ K.T
        self.P = 0.5 * (self.P + self.P.T)

    def dvl_callback(self, msg: TwistWithCovarianceStamped):
        if not self.initialized or self.last_time is None:
            return
        m = self.mount(msg.header.frame_id)
        if m is None:
            return
        R_bd, r = m                             
        C = R_bd.T                             

        v = msg.twist.twist.linear
        z = np.array([v.x, v.y, v.z])           
        cov = np.array(msg.twist.covariance).reshape(6, 6)[0:3, 0:3]
        R_meas = cov if np.all(np.diag(cov) > 0) else self.dvl_R_default

        x = self.X
        phi, th, psi = x[A_]
        R = rot(phi, th, psi)
        h = C @ (R.T @ x[V_] + np.cross(self.omega, r))
        dRp, dRt, dRy = dR_deuler(phi, th, psi)
        H = np.zeros((3, N))
        H[:, V_] = C @ R.T
        H[:, 6] = C @ (dRp.T @ x[V_])
        H[:, 7] = C @ (dRt.T @ x[V_])
        H[:, 8] = C @ (dRy.T @ x[V_])
        self.update(z - h, H, R_meas)

    def depth_callback(self, msg: PoseWithCovarianceStamped):
        if not self.initialized or self.last_time is None:
            return
        var = msg.pose.covariance[14]
        R_meas = np.array([[var]]) if var > 0 else self.depth_R_default
        H = np.zeros((1, N))
        H[0, 2] = 1.0
        self.update(np.array([msg.pose.pose.position.z - self.X[2]]), H, R_meas)

    # ------------------------------------------------------------------ output
    def publish(self):
        if not self.initialized or self.last_stamp is None:
            return
        x = self.X
        phi, th, psi = x[A_]
        R = rot(phi, th, psi)

        msg = Odometry()
        msg.header.stamp = self.last_stamp
        msg.header.frame_id = self.world_frame
        msg.child_frame_id = self.base_frame
        p = msg.pose.pose.position
        p.x, p.y, p.z = (float(c) for c in x[P_])
        qx, qy, qz, qw = Rotation.from_euler('ZYX', [psi, th, phi]).as_quat()
        o = msg.pose.pose.orientation
        o.x, o.y, o.z, o.w = float(qx), float(qy), float(qz), float(qw)

        v_body = R.T @ x[V_]                    # Odometry twist is in the child (body) frame
        t = msg.twist.twist
        t.linear.x, t.linear.y, t.linear.z = (float(c) for c in v_body)
        t.angular.x, t.angular.y, t.angular.z = (float(c) for c in self.omega)

        pose_idx = [0, 1, 2, 6, 7, 8]
        msg.pose.covariance = self.P[np.ix_(pose_idx, pose_idx)].flatten().tolist()
        twist_cov = np.zeros((6, 6))
        twist_cov[0:3, 0:3] = R.T @ self.P[V_, V_] @ R
        twist_cov[3:6, 3:6] = self.gyro_cov          # angular rate is the raw gyro reading
        msg.twist.covariance = twist_cov.flatten().tolist()
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = EKF()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
