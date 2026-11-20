"""Gazebo gyro -> FRD, plus a switchable bias (step + random walk) for the estimator.

    sub /imu/raw   pub /imu/gyro, /imu_drift/bias (true bias)   srv /imu_drift/enable
"""
import numpy as np
import rclpy
from geometry_msgs.msg import Vector3Stamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_srvs.srv import SetBool

from .frames import flu_to_frd

# 250 Hz: a deep reliable queue, so a busy Python node gets samples late instead of losing them
IMU_QOS = QoSProfile(depth=250, reliability=ReliabilityPolicy.RELIABLE)


class ImuDriftNode(Node):
    def __init__(self):
        super().__init__('imu_drift')
        self.bias_step = np.array(self.declare_parameter('bias', [0.005, -0.004, 0.0025]).value)
        self.random_walk = self.declare_parameter('bias_random_walk', 0.0001).value
        self.enabled = self.declare_parameter('start_enabled', False).value
        self.seed = self.declare_parameter('seed', 1).value     # < 0: random
        self.bias = self.bias_step.copy() if self.enabled else np.zeros(3)
        self.last_t = None
        self.rng = self.new_rng()

        self.create_subscription(Imu, 'imu/raw', self.on_imu, IMU_QOS)
        self.pub_imu = self.create_publisher(Imu, 'imu/gyro', IMU_QOS)
        self.pub_bias = self.create_publisher(Vector3Stamped, 'imu_drift/bias', 10)
        self.create_service(SetBool, 'imu_drift/enable', self.on_switch)

    def new_rng(self):
        return np.random.default_rng(self.seed if self.seed >= 0 else None)

    def on_switch(self, request, response):
        self.enabled = request.data
        self.bias = self.bias_step.copy() if self.enabled else np.zeros(3)
        self.rng = self.new_rng()      # the same drift after every switch-on
        response.success = True
        response.message = f'IMU drift {"ON" if self.enabled else "OFF"}, bias = {self.bias} rad/s'
        self.get_logger().warn(response.message)
        return response

    def on_imu(self, msg):
        t = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        dt = 0.0 if self.last_t is None else max(0.0, t - self.last_t)
        self.last_t = t
        if self.enabled:
            self.bias += self.random_walk * np.sqrt(dt) * self.rng.standard_normal(3)

        w = msg.angular_velocity
        out = Imu()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'base_link_frd'
        out.angular_velocity.x, out.angular_velocity.y, out.angular_velocity.z = flu_to_frd(w.x, w.y, w.z) + self.bias
        out.orientation_covariance[0] = -1.0
        self.pub_imu.publish(out)

        b = Vector3Stamped()
        b.header = out.header
        b.vector.x, b.vector.y, b.vector.z = self.bias
        self.pub_bias.publish(b)


def main():
    rclpy.init()
    rclpy.spin(ImuDriftNode())


if __name__ == '__main__':
    main()
