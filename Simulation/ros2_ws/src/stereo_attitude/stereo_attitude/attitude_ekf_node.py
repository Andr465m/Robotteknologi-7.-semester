"""GNSS-free attitude EKF: gyro + stereo vision + 3-D magnetometer + barometer.

The gyro drives the prediction, the stereo roll/pitch and the magnetometer
field the updates. The barometric altitude sets the vision noise (the plane
fit gets worse with height). For comparison the node also integrates the
same gyro without any correction ("gyro only").

    sub  /imu/gyro            sensor_msgs/Imu            (FRD, from imu_drift)
    sub  /vision/attitude     geometry_msgs/Vector3Stamped
    sub  /mag/field           sensor_msgs/MagneticField  (FRD, from mag_iron)
    sub  /baro/pressure       sensor_msgs/FluidPressure  (from the gz bridge)
    pub  /ekf/attitude        geometry_msgs/Vector3Stamped  x=roll, y=pitch, z=yaw [rad]
    pub  /ekf/attitude_std    geometry_msgs/Vector3Stamped  1-sigma of the above [rad]
    pub  /ekf/bias            geometry_msgs/Vector3Stamped  estimated gyro bias [rad/s]
    pub  /ekf/mag_bias        geometry_msgs/Vector3Stamped  estimated magnetometer bias [uT]
    pub  /ekf/nis             std_msgs/Float64              NIS of every vision update
    pub  /ekf/mag_nis         std_msgs/Float64              NIS of every magnetometer update
    pub  /ekf/vision_delay    std_msgs/Float64              image age at its update [ms]
    pub  /gyro_only/attitude  geometry_msgs/Vector3Stamped
    pub  /baro/height         std_msgs/Float64              barometric height above start [m]
    sub  /gyro_only/reset     std_msgs/Empty   restart the gyro-only integration from the EKF
                              attitude (nav_node does this when the drift is switched on)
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
    """Height [m] above the reference pressure p0 (standard atmosphere)."""
    return 44330.8 * (1.0 - (p / p0) ** 0.190263)


class AttitudeEkfNode(Node):
    def __init__(self):
        super().__init__('attitude_ekf')
        par = self.declare_parameter
        sigma_gyro = par('sigma_gyro', 0.002).value
        sigma_bias_walk = par('sigma_bias_walk', 0.0005).value
        self.sigma_vision_ref = np.radians(par('sigma_vision_deg', [0.3, 0.3]).value)
        self.vision_ref_altitude = par('vision_ref_altitude', 30.0).value
        self.max_rejects = par('max_consecutive_rejects', 30).value
        m_ned = par('mag_field_ned_uT', [21.6, 1.0, 42.9]).value
        sigma_mag = par('sigma_mag_uT', 0.5).value
        sigma_mag_bias_walk = par('sigma_mag_bias_walk', 0.1).value
        self.mag_bias0 = np.array(par('mag_bias_prior_uT', [0.0, 0.0, 0.0]).value)
        self.sigma_mag_bias0 = par('sigma_mag_bias0_uT', 8.0).value
        mag_norm_tol = par('mag_norm_tol', 0.05).value
        mag_dip_tol = np.radians(par('mag_dip_tol_deg', 3.0).value)
        mag_max_rejects = par('mag_max_rejects', 5).value
        sigma_mag_jump = par('sigma_mag_jump_uT', 3.0).value
        vision_max_rejects = par('vision_max_rejects', 5).value
        sigma_bias_jump = np.radians(par('sigma_bias_jump_deg', 0.6).value)
        self.mag_every = 1.0 / par('mag_fuse_rate', 10.0).value
        publish_rate = par('publish_rate', 50.0).value

        self.ekf = AttitudeEKF(sigma_gyro, sigma_bias_walk, np.diag(self.sigma_vision_ref ** 2),
                               m_ned, sigma_mag, sigma_mag_bias_walk, mag_norm_tol, mag_dip_tol,
                               mag_max_rejects, sigma_mag_jump, vision_max_rejects, sigma_bias_jump)
        self.initialized = False
        self.gyro_only = np.zeros(3)     # [phi, theta, psi] integrated without correction
        self.last_gyro_t = None
        self.rejects = 0
        self.last_mag = None             # newest field sample [uT]
        self.last_mag_fused = -np.inf
        self.p0 = None                   # pressure at start-up (ground) [Pa]
        self.altitude = None             # barometric height above start [m]
        self.publish_every = max(1, int(round(250.0 / publish_rate)))   # IMU runs at 250 Hz
        self.compensate_delay = par('compensate_vision_delay', True).value
        self.delay = VisionDelay()
        self.n_gyro = 0
        # Vision self-consistency (VisionConsistency): n frames in a row must agree
        # (after the gyro rotation between them) before they start or restart the
        # filter (with fuse_consistent_only also before they update it). Tolerance: consistency_tol_deg + 3 sigma of the
        # difference of two frames at the current height.
        self.consistency = VisionConsistency(par('consistency_frames', 3).value,
                                             max_gap=par('consistency_max_gap', 1.0).value)
        self.consistency_tol = np.radians(par('consistency_tol_deg', 2.0).value)
        self.fuse_consistent_only = par('fuse_consistent_only', False).value

        # Deep queue: if the node is briefly busy, gyro samples wait instead of
        # being dropped (a dropped sample is rotation lost from the integration)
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
        self.get_logger().info('waiting for the first vision and magnetometer samples to initialise')

    def on_gyro(self, msg):
        t = stamp_to_sec(msg.header.stamp)
        dt = 0.0 if self.last_gyro_t is None else t - self.last_gyro_t
        self.last_gyro_t = t
        if not 0.0 < dt < 0.5:
            return
        w = msg.angular_velocity
        gyro = np.array([w.x, w.y, w.z])
        self.consistency.add_gyro(t, gyro, dt)       # runs before the start, too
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
        """From now on: what would the gyro alone give, starting from our best attitude?"""
        if self.initialized:
            self.gyro_only = self.ekf.attitude.copy()
            self.get_logger().info('gyro-only integration restarted from the EKF attitude')

    def on_baro(self, msg):
        if self.p0 is None:
            self.p0 = msg.fluid_pressure
        self.altitude = pressure_altitude(msg.fluid_pressure, self.p0)
        self.pub_baro_height.publish(Float64(data=self.altitude))

    def vision_noise(self):
        """Vision covariance at the barometric altitude: above the reference altitude
        the disparity-plane angle error grows linearly with height (disparity ~ 1 /
        height). Below it the measured std is kept (not assumed to get better)."""
        h = self.vision_ref_altitude if self.altitude is None else self.altitude
        scale = max(1.0, h / self.vision_ref_altitude)
        return np.diag((self.sigma_vision_ref * scale) ** 2)

    def on_mag(self, msg):
        f = msg.magnetic_field
        self.last_mag = np.array([f.x, f.y, f.z]) * TESLA_TO_UT
        t = stamp_to_sec(msg.header.stamp)
        # 100 Hz in, fused at mag_fuse_rate: the field model error is not white,
        # fusing every sample would make the filter overconfident
        if not self.initialized or t - self.last_mag_fused < self.mag_every:
            return
        self.last_mag_fused = t
        jumps = self.ekf.mag_jumps
        status, nis = self.ekf.update_mag(self.last_mag)
        if status == DISTURBED:
            self.get_logger().warn('magnetometer rejected: field strength/dip does not match the '
                                   'model (disturbance?)', throttle_duration_sec=2)
            return
        self.pub_mag_nis.publish(Float64(data=nis))
        if self.ekf.mag_jumps > jumps:
            self.get_logger().warn('magnetometer bias jumped (throttle change?), widening its '
                                   'uncertainty', throttle_duration_sec=2)

    def on_vision(self, msg):
        y = np.array([msg.vector.x, msg.vector.y])
        t_image = stamp_to_sec(msg.header.stamp)
        self.ekf.R_vision = self.vision_noise()
        sigma = np.sqrt(np.max(np.diag(self.ekf.R_vision)))
        consistent = self.consistency.add_frame(t_image, y, self.consistency_tol + 3 * np.sqrt(2) * sigma)
        if not self.initialized:
            if self.last_mag is None:
                self.get_logger().warn('vision is up, waiting for the magnetometer', throttle_duration_sec=5)
                return
            if not consistent:
                self.get_logger().info(f'vision frame {self.consistency.count} of '
                                       f'{self.consistency.n_frames} that agree: waiting to initialise',
                                       throttle_duration_sec=2)
                return
            self.ekf.initialize(*y, self.last_mag, self.mag_bias0, self.sigma_mag_bias0)
            self.gyro_only = self.ekf.attitude.copy()
            self.initialized = True
            r, p, yaw = np.degrees(self.ekf.attitude)
            self.get_logger().info(f'initialised at roll {r:.1f}, pitch {p:.1f}, yaw {yaw:.1f} deg '
                                   f'(yaw std {np.degrees(self.ekf.attitude_std[2]):.1f} deg until '
                                   'the first turns make the magnetometer bias observable)')
            return

        if self.fuse_consistent_only and not consistent:
            # A lone frame (after a gap) or one that disagrees with the frames
            # before it: likely an outlier, and the gate cannot always tell
            self.get_logger().warn('vision frame does not agree with the frames before it: skipped',
                                   throttle_duration_sec=2)
            return

        # The image is older than the gyro-propagated state: bring the measurement
        # to the current time with the attitude change since the image was taken
        self.pub_delay.publish(Float64(data=1000.0 * self.delay.delay(t_image)))
        if self.compensate_delay:
            y = self.delay.compensate(y, t_image)
        jumps = self.ekf.bias_jumps
        accepted, nis = self.ekf.update_vision(y, consistent=consistent)
        self.pub_nis.publish(Float64(data=nis))
        if self.ekf.bias_jumps > jumps:
            self.get_logger().warn('vision rejected repeatedly: gyro bias jumped? widening its uncertainty',
                                   throttle_duration_sec=2)
        if accepted:
            self.rejects = 0
            return
        self.rejects += 1
        self.get_logger().warn(f'vision update rejected (NIS {nis:.1f})', throttle_duration_sec=2)
        if self.rejects >= self.max_rejects and consistent:
            # The filter has lost track of a vision that agrees with itself for too
            # long: restart roll/pitch from vision (yaw and the biases are kept, the
            # gyro bias std is widened). Never from a frame the others disagree with.
            self.ekf.reset_tilt(*y)
            self.rejects = 0
            self.get_logger().error('too many rejected updates, re-initialised roll/pitch from vision '
                                    '(gyro bias uncertainty widened)')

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
