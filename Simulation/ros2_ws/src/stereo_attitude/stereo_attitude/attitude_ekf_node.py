"""Vision-aided roll/pitch EKF (Section 5.4, Figure 5.2).

The gyro drives the prediction, the stereo roll/pitch the update. For
comparison the node also integrates the same gyro without any correction
("gyro only"), which is what drifts when the IMU bias is switched on.

    sub  /imu/gyro            sensor_msgs/Imu  (FRD, from imu_drift)
    sub  /vision/attitude     geometry_msgs/Vector3Stamped
    pub  /ekf/attitude        geometry_msgs/Vector3Stamped  x=roll, y=pitch [rad]
    pub  /ekf/bias            geometry_msgs/Vector3Stamped  estimated gyro bias [rad/s]
    pub  /ekf/nis             std_msgs/Float64              NIS of every vision update
    pub  /gyro_only/attitude  geometry_msgs/Vector3Stamped
"""
import numpy as np
import rclpy
from geometry_msgs.msg import Vector3Stamped
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64

from .attitude_ekf import AttitudeEKF, euler_rates
from .frames import wrap_angle
from .imu_drift_node import IMU_QOS


def stamp_to_sec(stamp):
    return stamp.sec + 1e-9 * stamp.nanosec


class AttitudeEkfNode(Node):
    def __init__(self):
        super().__init__('attitude_ekf')
        sigma_gyro = self.declare_parameter('sigma_gyro', 0.002).value
        sigma_bias_walk = self.declare_parameter('sigma_bias_walk', 0.0005).value
        sigma_vision = np.radians(self.declare_parameter('sigma_vision_deg', [0.5, 0.5]).value)
        self.max_rejects = self.declare_parameter('max_consecutive_rejects', 30).value
        publish_rate = self.declare_parameter('publish_rate', 50.0).value

        self.ekf = AttitudeEKF(sigma_gyro, sigma_bias_walk, np.diag(sigma_vision ** 2))
        self.initialized = False
        self.gyro_only = np.zeros(2)     # [phi, theta] integrated without correction
        self.last_gyro_t = None
        self.rejects = 0
        self.publish_every = max(1, int(round(250.0 / publish_rate)))   # IMU runs at 250 Hz
        self.n_gyro = 0

        # Deep queue: if the node is briefly busy, gyro samples wait instead of
        # being dropped (a dropped sample is rotation lost from the integration)
        self.create_subscription(Imu, 'imu/gyro', self.on_gyro, IMU_QOS)
        self.create_subscription(Vector3Stamped, 'vision/attitude', self.on_vision, 10)
        self.pub_att = self.create_publisher(Vector3Stamped, 'ekf/attitude', 10)
        self.pub_bias = self.create_publisher(Vector3Stamped, 'ekf/bias', 10)
        self.pub_nis = self.create_publisher(Float64, 'ekf/nis', 10)
        self.pub_gyro_only = self.create_publisher(Vector3Stamped, 'gyro_only/attitude', 10)
        self.get_logger().info('waiting for the first vision measurement to initialise')

    def on_gyro(self, msg):
        t = stamp_to_sec(msg.header.stamp)
        dt = 0.0 if self.last_gyro_t is None else t - self.last_gyro_t
        self.last_gyro_t = t
        if not self.initialized or not 0.0 < dt < 0.5:
            return
        if dt > 0.05:
            self.get_logger().warn(f'gyro gap of {dt:.2f} s', throttle_duration_sec=2)

        w = msg.angular_velocity
        gyro = np.array([w.x, w.y, w.z])
        self.ekf.predict(gyro, dt)

        phi_dot, theta_dot = euler_rates(*self.gyro_only, *gyro)
        self.gyro_only += dt * np.array([phi_dot, theta_dot])
        self.gyro_only[0] = wrap_angle(self.gyro_only[0])

        self.n_gyro += 1
        if self.n_gyro % self.publish_every == 0:
            self.publish(msg.header)

    def on_vision(self, msg):
        y = np.array([msg.vector.x, msg.vector.y])
        if not self.initialized:
            self.ekf.initialize(*y)
            self.gyro_only = y.copy()
            self.initialized = True
            self.get_logger().info(f'initialised at roll {np.degrees(y[0]):.1f} deg, '
                                   f'pitch {np.degrees(y[1]):.1f} deg')
            return

        # NOTE: the image is a few ms older than the latest gyro sample; this
        # latency is ignored to keep the filter simple.
        accepted, nis = self.ekf.update(y)
        self.pub_nis.publish(Float64(data=nis))
        if accepted:
            self.rejects = 0
            return
        self.rejects += 1
        self.get_logger().warn(f'vision update rejected (NIS {nis:.1f})', throttle_duration_sec=2)
        if self.rejects >= self.max_rejects:
            # The filter has lost track of the vision measurement for too long; restart
            # the attitude from vision but keep the bias estimate.
            bias = self.ekf.bias.copy()
            self.ekf.initialize(*y)
            self.ekf.x[2:5] = bias
            self.rejects = 0
            self.get_logger().error('too many rejected updates, re-initialised attitude from vision')

    def publish(self, header):
        for pub, values in [(self.pub_att, (*self.ekf.x[:2], 0.0)),
                            (self.pub_bias, self.ekf.bias),
                            (self.pub_gyro_only, (*self.gyro_only, 0.0))]:
            m = Vector3Stamped()
            m.header = header
            m.vector.x, m.vector.y, m.vector.z = (float(v) for v in values)
            pub.publish(m)


def main():
    rclpy.init()
    rclpy.spin(AttitudeEkfNode())


if __name__ == '__main__':
    main()
