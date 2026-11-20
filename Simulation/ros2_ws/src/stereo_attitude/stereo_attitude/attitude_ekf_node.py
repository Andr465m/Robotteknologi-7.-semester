"""GNSS-free attitude EKF: gyro prediction, stereo roll/pitch and magnetometer updates;
the barometric height scales the vision noise. Also integrates the same gyro uncorrected.

    sub /imu/gyro, /vision/attitude, /mag/field, /baro/pressure, /gyro_only/reset
    pub /ekf/attitude, /ekf/attitude_std, /ekf/bias, /ekf/mag_bias, /ekf/nis, /ekf/mag_nis,
        /ekf/vision_delay, /gyro_only/attitude, /baro/height
"""
import numpy as np
import rclpy
from geometry_msgs.msg import Vector3Stamped
from rclpy.node import Node
from sensor_msgs.msg import FluidPressure, Imu, MagneticField
from std_msgs.msg import Empty, Float64

from .attitude_ekf import DISTURBED, AttitudeEKF, VisionConsistency, VisionDelay, euler_rates
from .frames import wrap_angle
from .imu_drift_node import IMU_QOS

TESLA_TO_UT = 1e6


def stamp_to_sec(stamp):
    return stamp.sec + 1e-9 * stamp.nanosec


def pressure_altitude(p, p0):
    """Height above the pressure p0 (standard atmosphere) [m]."""
    return 44330.8 * (1.0 - (p / p0) ** 0.190263)


class AttitudeEkfNode(Node):
    def __init__(self):
        super().__init__('attitude_ekf')
        par = self.declare_parameter
        self.sigma_vision_ref = np.radians(par('sigma_vision_deg', [1.0, 1.0]).value)
        self.vision_ref_altitude = par('vision_ref_altitude', 3000.0).value
        self.max_rejects = par('max_consecutive_rejects', 10).value
        self.mag_bias0 = np.array(par('mag_bias_prior_uT', [0.0, 0.0, 0.0]).value)
        self.sigma_mag_bias0 = par('sigma_mag_bias0_uT', 8.0).value
        self.mag_every = 1.0 / par('mag_fuse_rate', 10.0).value
        self.vision_every = 1.0 / par('vision_fuse_rate', 1.0).value
        self.compensate_delay = par('compensate_vision_delay', True).value
        self.publish_every = max(1, int(round(250.0 / par('publish_rate', 50.0).value)))

        self.ekf = AttitudeEKF(
            par('sigma_gyro', 0.002).value, par('sigma_bias_walk', 0.0005).value,
            np.diag(self.sigma_vision_ref ** 2), par('mag_field_ned_uT', [21.6, 1.0, 42.9]).value,
            par('sigma_mag_uT', 0.5).value, par('sigma_mag_bias_walk', 0.1).value,
            par('mag_norm_tol', 0.05).value, np.radians(par('mag_dip_tol_deg', 3.0).value),
            par('mag_max_rejects', 5).value, par('sigma_mag_jump_uT', 3.0).value,
            par('vision_max_rejects', 5).value, np.radians(par('sigma_bias_jump_deg', 0.6).value))
        self.consistency = VisionConsistency(par('consistency_frames', 3).value,
                                             max_gap=par('consistency_max_gap', 2.0).value)
        self.consistency_tol = np.radians(par('consistency_tol_deg', 2.0).value)
        self.delay = VisionDelay()

        self.initialized = False
        self.gyro_only = np.zeros(3)
        self.last_gyro_t = None
        self.n_gyro = 0
        self.rejects = 0
        self.last_vision_fused = -np.inf
        self.last_mag = None
        self.last_mag_fused = -np.inf
        self.p0 = None
        self.altitude = None

        self.create_subscription(Imu, 'imu/gyro', self.on_gyro, IMU_QOS)
        self.create_subscription(Vector3Stamped, 'vision/attitude', self.on_vision, 10)
        self.create_subscription(MagneticField, 'mag/field', self.on_mag, 50)
        self.create_subscription(FluidPressure, 'baro/pressure', self.on_baro, 10)
        self.create_subscription(Empty, 'gyro_only/reset', self.on_gyro_only_reset, 10)
        self.pub_att = self.create_publisher(Vector3Stamped, 'ekf/attitude', 10)
        self.pub_std = self.create_publisher(Vector3Stamped, 'ekf/attitude_std', 10)
        self.pub_bias = self.create_publisher(Vector3Stamped, 'ekf/bias', 10)
        self.pub_mag_bias = self.create_publisher(Vector3Stamped, 'ekf/mag_bias', 10)
        self.pub_nis = self.create_publisher(Float64, 'ekf/nis', 10)
        self.pub_delay = self.create_publisher(Float64, 'ekf/vision_delay', 10)
        self.pub_mag_nis = self.create_publisher(Float64, 'ekf/mag_nis', 10)
        self.pub_gyro_only = self.create_publisher(Vector3Stamped, 'gyro_only/attitude', 10)
        self.pub_baro_height = self.create_publisher(Float64, 'baro/height', 10)
        self.get_logger().info('waiting for vision and magnetometer to initialise')

    def on_gyro(self, msg):
        t = stamp_to_sec(msg.header.stamp)
        dt = 0.0 if self.last_gyro_t is None else t - self.last_gyro_t
        self.last_gyro_t = t
        if not 0.0 < dt < 0.5:
            return
        w = msg.angular_velocity
        gyro = np.array([w.x, w.y, w.z])
        self.consistency.add_gyro(t, gyro, dt)
        if not self.initialized:
            return
        if dt > 0.05:
            self.get_logger().warn(f'gyro gap of {dt:.2f} s', throttle_duration_sec=2)

        self.ekf.predict(gyro, dt)
        self.delay.add(t, self.ekf.tilt_rates, dt)
        self.gyro_only += dt * np.array(euler_rates(*self.gyro_only[:2], *gyro))
        self.gyro_only[[0, 2]] = wrap_angle(self.gyro_only[[0, 2]])

        self.n_gyro += 1
        if self.n_gyro % self.publish_every == 0:
            self.publish(msg.header)

    def on_gyro_only_reset(self, _msg):
        if self.initialized:
            self.gyro_only = self.ekf.attitude.copy()

    def on_baro(self, msg):
        if self.p0 is None:
            self.p0 = msg.fluid_pressure
        self.altitude = pressure_altitude(msg.fluid_pressure, self.p0)
        self.pub_baro_height.publish(Float64(data=self.altitude))

    def vision_noise(self):
        """Constant up to vision_ref_altitude, then growing with the height (disparity ~ 1/h)."""
        h = self.vision_ref_altitude if self.altitude is None else self.altitude
        return np.diag((self.sigma_vision_ref * max(1.0, h / self.vision_ref_altitude)) ** 2)

    def on_mag(self, msg):
        f = msg.magnetic_field
        self.last_mag = np.array([f.x, f.y, f.z]) * TESLA_TO_UT
        t = stamp_to_sec(msg.header.stamp)
        if not self.initialized or t - self.last_mag_fused < self.mag_every:
            return
        self.last_mag_fused = t
        status, nis = self.ekf.update_mag(self.last_mag)
        if status == DISTURBED:
            self.get_logger().warn('magnetometer rejected: field does not match the model',
                                   throttle_duration_sec=2)
            return
        self.pub_mag_nis.publish(Float64(data=nis))

    def on_vision(self, msg):
        y = np.array([msg.vector.x, msg.vector.y])
        t_image = stamp_to_sec(msg.header.stamp)
        self.ekf.R_vision = self.vision_noise()
        sigma = np.sqrt(np.max(np.diag(self.ekf.R_vision)))
        consistent = self.consistency.add_frame(t_image, y, self.consistency_tol + 3 * np.sqrt(2) * sigma)

        if not self.initialized:
            if self.last_mag is None or not consistent:
                return
            self.ekf.initialize(*y, self.last_mag, self.mag_bias0, self.sigma_mag_bias0)
            self.gyro_only = self.ekf.attitude.copy()
            self.initialized = True
            r, p, yaw = np.degrees(self.ekf.attitude)
            self.get_logger().info(f'initialised at roll {r:.1f}, pitch {p:.1f}, yaw {yaw:.1f} deg')
            return

        # The terrain error changes only over seconds: fusing every frame would count it many times
        if t_image - self.last_vision_fused < self.vision_every:
            return
        self.last_vision_fused = t_image

        self.pub_delay.publish(Float64(data=1000.0 * self.delay.delay(t_image)))
        if self.compensate_delay:
            y = self.delay.compensate(y, t_image)
        jumps = self.ekf.bias_jumps
        accepted, nis = self.ekf.update_vision(y, consistent=consistent)
        self.pub_nis.publish(Float64(data=nis))
        if self.ekf.bias_jumps > jumps:
            self.get_logger().warn('vision rejected repeatedly: gyro bias jumped? widening its std',
                                   throttle_duration_sec=2)
        if accepted:
            self.rejects = 0
            return
        self.rejects += 1
        self.get_logger().warn(f'vision update rejected (NIS {nis:.1f})', throttle_duration_sec=2)
        if self.rejects >= self.max_rejects and consistent:
            self.ekf.reset_tilt(*y)
            self.rejects = 0
            self.get_logger().error('lost the vision: roll/pitch re-initialised from vision')

    def publish(self, header):
        for pub, values in [(self.pub_att, self.ekf.attitude),
                            (self.pub_std, self.ekf.attitude_std),
                            (self.pub_bias, self.ekf.bias),
                            (self.pub_mag_bias, self.ekf.mag_bias),
                            (self.pub_gyro_only, self.gyro_only)]:
            m = Vector3Stamped()
            m.header = header
            m.vector.x, m.vector.y, m.vector.z = (float(v) for v in values)
            pub.publish(m)


def main():
    rclpy.init()
    rclpy.spin(AttitudeEkfNode())


if __name__ == '__main__':
    main()
