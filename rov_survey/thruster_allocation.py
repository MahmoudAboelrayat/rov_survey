#!/usr/bin/env python3
import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64, Int16


class ThrusterAllocation(Node):
    def __init__(self):
        super().__init__('thruster_allocation')

        # ---- parameters ----
        self.declare_parameter('model', 'bluerov2_heavy')
        # self.declare_parameter('n_thrusters', 8)
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('f_max', 40.0)       # max thrust from each thruster 
        self.declare_parameter('f_min', -30.0)      # min thrust from each thruster
        self.declare_parameter('cmd_timeout', 0.5)   #timeout for cmd_vel 

        model = self.get_parameter('model').value
        self.f_max = self.get_parameter('f_max').value
        self.f_min = self.get_parameter('f_min').value
        self.timeout = self.get_parameter('cmd_timeout').value

        if model == "bluerov2_heavy":
            self.n = 8
        else:
            self.n = 6
    
        c = np.cos(np.pi / 4)
        self.B = np.array([
            [  c,    c,   -c,   -c,    0.0,    0.0,    0.0,    0.0  ],  
            [  c,   -c,    c,   -c,    0.0,    0.0,    0.0,    0.0  ],   
            [ 0.0,  0.0,  0.0,  0.0,  -1.0,   -1.0,   -1.0,   -1.0  ],   
            [ 0.0,  0.0,  0.0,  0.0,   0.215, -0.215,  0.215, -0.215],   
            [ 0.0,  0.0,  0.0,  0.0,   0.118,  0.118, -0.118, -0.118],   
            [ 0.232 * c,  -0.232 * c,  -0.232 * c,   0.232 * c,    0.0,    0.0,    0.0,    0.0  ],   
        ])
     
        self.B_pinv = np.linalg.pinv(self.B)

        ####### Create Publishers ########
        self.pubs = [
            self.create_publisher(
                Float64, f'/thruster{i}/cmd', 10)
            for i in range(1, self.n + 1)
        ]

        ##### cmd subscriber ########
        self.cmd = Twist()
        self.cmd_time = self.get_clock().now()
        self.create_subscription(
            Twist, self.get_parameter('cmd_vel_topic').value, self.cmd_cb, 10)

        ###### Thrust calculation and publishing ########
        self.create_timer(0.02, self.update)          # 50 Hz
        self.get_logger().info(f'Thruster allocator ready ({self.n} thrusters)')

    def cmd_cb(self, msg: Twist):
        self.cmd = msg
        self.cmd_time = self.get_clock().now()

    def update(self):
        # watchdog: no recent command -> zero thrust
        age = (self.get_clock().now() - self.cmd_time).nanoseconds * 1e-9
        if age > self.timeout:
            self.publish_force(np.zeros(self.n))
            return

        c = self.cmd
        v = np.array([c.linear.x, c.linear.y, c.linear.z,
                      c.angular.x, c.angular.y, c.angular.z])

        # tau = self.velocity_to_force(v)              
        f = self.allocate(v)    
        self.publish_force(f)

    # def velocity_to_force(self, v_des: np.ndarray) -> np.ndarray:
    #     """TODO: /cmd_vel is a velocity, not a force. Convert it to a body-frame
    #     wrench [Fx Fy Fz Mx My Mz], e.g. with a P/PID velocity loop or a
    #     simple feed-forward (damping) term."""
    #     return np.zeros(6)

    def allocate(self, tau):
        f = self.B_pinv @ tau
        return np.clip(f, self.f_min, self.f_max)
    
    def force_to_pwm(self, f):
        if f > 0:
            pwm = 1536 + 9.7 * f
        elif f ==0:
            pwm = 1500
        else: 
            pwm = 1464 + 12.781 * f
        
        pwm = np.clip(pwm,1100,1900)


        return int(pwm)    

    def publish_force(self, f):
        for pub, fi in zip(self.pubs, f):
            msg = Float64()
            msg.data = float(fi)
            pub.publish(msg)   
    

    def publish_pwm(self, f):
        for pub, fi in zip(self.pubs, f):
            pwm = self.force_to_pwm(fi) #convert force to pwm
            msg = Float64()
            msg.data = float(pwm)
            pub.publish(msg)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = ThrusterAllocation()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_force(np.zeros(node.n))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()