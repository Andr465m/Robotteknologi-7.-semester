"""Compares every estimate with the Gazebo ground truth.

Prints a status line every second, writes a CSV log (plot it with
scripts/evaluate.py) and keeps statistics of the vision error, from which
it suggests R for the EKF (Section 5.4.7).

    sub  /ground_truth/odom   nav_msgs/Odometry (Gazebo, ENU/FLU)
    sub  /vision/attitude, /vision/quality, /ekf/attitude, /ekf/attitude_std,
         /gyro_only/attitude, /ekf/bias, /imu_drift/bias, /ekf/mag_bias, /mag_iron/offset,
         /motor/throttle, /ekf/nis, /ekf/mag_nis, /ekf/vision_delay, /baro/height, /pilot/setpoint
    pub  /ground_truth/attitude  geometry_msgs/Vector3Stamped  x=roll, y=pitch, z=yaw [rad]
"""
import csv
import math
import os
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64

from .frames import gz_quat_to_euler, wrap_angle

NAN3 = (math.nan, math.nan, math.nan)
COLUMNS = ['t', 'drift_on', 'iron_on', 'throttle',
           'true_roll', 'true_pitch', 'true_yaw', 'vis_roll', 'vis_pitch', 'vis_height',
           'ekf_roll', 'ekf_pitch', 'ekf_yaw', 'std_roll', 'std_pitch', 'std_yaw',
           'gyro_roll', 'gyro_pitch', 'gyro_yaw',
           'true_bp', 'true_bq', 'true_br', 'ekf_bp', 'ekf_bq', 'ekf_br',
           'true_bmx', 'true_bmy', 'true_bmz', 'ekf_bmx', 'ekf_bmy', 'ekf_bmz',
           # absolute sim time (to merge with the nav / phase logs), heights, vision quality
           # and NIS (only in the row where they arrived), the pilot's attitude setpoint
           'stamp', 'true_height', 'baro_height', 'vis_inliers', 'vis_residual_px', 'vis_ms',
           'nis_vision', 'nis_mag', 'roll_sp', 'pitch_sp', 'vis_delay_ms',
           # ground truth at the image time (the vision columns refer to it, not to the row's time)
           'vis_true_roll', 'vis_true_pitch']


def vec(msg):
    return (msg.vector.x, msg.vector.y, msg.vector.z)


def stamp_to_sec(stamp):
    return stamp.sec + 1e-9 * stamp.nanosec


class MonitorNode(Node):
    def __init__(self):
        super().__init__('monitor')
        log_dir = os.path.expanduser(self.declare_parameter('log_dir', '~/stereo_attitude_logs').value)
        os.makedirs(log_dir, exist_ok=True)
        self.path = os.path.join(log_dir, time.strftime('run_%Y%m%d_%H%M%S.csv'))
        self.file = open(self.path, 'w', newline='')
        self.csv = csv.writer(self.file)
        self.csv.writerow(COLUMNS)

        self.truth_history = deque(maxlen=150)   # (stamp, euler), 3 s at 50 Hz
        self.truth = self.vision = self.ekf = self.gyro = None
        self.ekf_std = NAN3
        self.true_bias = self.ekf_bias = (0.0, 0.0, 0.0)
        self.true_mag_bias = self.ekf_mag_bias = (0.0, 0.0, 0.0)
        self.throttle = math.nan
        self.height = self.baro_height = math.nan
        self.setpoint = (math.nan, math.nan)
        self.new_vision = self.new_quality = None
        self.nis = {'vision': math.nan, 'mag': math.nan}
        self.vis_delay = math.nan
        self.vis_truth = None
        self.vision_errors = []
        self.t0 = None
        self.n_status = 0

        def keep(name):
            return lambda m: setattr(self, name, vec(m))

        self.pub_truth = self.create_publisher(Vector3Stamped, 'ground_truth/attitude', 10)
        self.create_subscription(Odometry, 'ground_truth/odom', self.on_truth, 10)
        self.create_subscription(Vector3Stamped, 'vision/attitude', self.on_vision, 10)
        self.create_subscription(Vector3Stamped, 'ekf/attitude', self.on_ekf, 100)
        self.create_subscription(Vector3Stamped, 'ekf/attitude_std', keep('ekf_std'), 100)
        self.create_subscription(Vector3Stamped, 'gyro_only/attitude', keep('gyro'), 10)
        self.create_subscription(Vector3Stamped, 'ekf/bias', keep('ekf_bias'), 10)
        self.create_subscription(Vector3Stamped, 'imu_drift/bias', keep('true_bias'), 10)
        self.create_subscription(Vector3Stamped, 'ekf/mag_bias', keep('ekf_mag_bias'), 10)
        self.create_subscription(Vector3Stamped, 'mag_iron/offset', keep('true_mag_bias'), 10)
        self.create_subscription(Float64, 'motor/throttle',
                                 lambda m: setattr(self, 'throttle', m.data), 10)
        self.create_subscription(Vector3Stamped, 'vision/quality', keep('new_quality'), 10)
        self.create_subscription(Float64, 'ekf/nis', lambda m: self.nis.update(vision=m.data), 10)
        self.create_subscription(Float64, 'ekf/mag_nis', lambda m: self.nis.update(mag=m.data), 10)
        self.create_subscription(Float64, 'baro/height', lambda m: setattr(self, 'baro_height', m.data), 10)
        self.create_subscription(Vector3Stamped, 'pilot/setpoint',
                                 lambda m: setattr(self, 'setpoint', (m.vector.x, m.vector.y)), 10)
        self.create_subscription(Float64, 'ekf/vision_delay', lambda m: setattr(self, 'vis_delay', m.data), 10)
        self.create_timer(1.0, self.print_status)
        self.get_logger().info(f'logging to {self.path}')

    def on_truth(self, msg):
        q = msg.pose.pose.orientation
        euler = gz_quat_to_euler(q.x, q.y, q.z, q.w)
        self.truth_history.append((stamp_to_sec(msg.header.stamp), euler))
        self.height = msg.pose.pose.position.z
        out = Vector3Stamped()
        out.header = msg.header
        out.vector.x, out.vector.y, out.vector.z = euler
        self.pub_truth.publish(out)

    def truth_at(self, t):
        """Ground truth at stamp t, interpolated between the 50 Hz samples, so that the
        pipeline's latency does not show up as an estimation error in fast manoeuvres."""
        if not self.truth_history:
            return None
        h = self.truth_history
        if t <= h[0][0] or t >= h[-1][0]:
            return min(h, key=lambda s: abs(s[0] - t))[1]
        k = next(i for i in range(len(h)) if h[i][0] >= t)
        (t0, a), (t1, b) = h[k - 1], h[k]
        w = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        return tuple(float(x + w * wrap_angle(y - x)) for x, y in zip(a, b))

    def on_vision(self, msg):
        self.vision = self.new_vision = vec(msg)
        truth = self.truth_at(stamp_to_sec(msg.header.stamp))
        self.vis_truth = truth[:2] if truth is not None else (math.nan, math.nan)
        if truth is not None:
            self.vision_errors.append(wrap_angle(np.array(self.vision[:2]) - truth[:2]))

    def on_ekf(self, msg):
        """Write one CSV row per EKF output (50 Hz)."""
        self.ekf = vec(msg)
        t = stamp_to_sec(msg.header.stamp)
        self.truth = self.truth_at(t)
        if self.truth is None:
            return
        self.t0 = t if self.t0 is None else self.t0
        vis = self.new_vision or NAN3   # vision only in the row where it arrived
        quality = self.new_quality or NAN3
        self.new_vision = self.new_quality = None
        nis = self.nis['vision'], self.nis['mag']
        self.nis = {'vision': math.nan, 'mag': math.nan}
        delay, self.vis_delay = self.vis_delay, math.nan
        vis_truth, self.vis_truth = (self.vis_truth if vis is not NAN3 else None), None
        gyro = self.gyro or NAN3
        self.csv.writerow([round(t - self.t0, 4), int(self.drift_on), int(self.iron_on),
                           self.throttle, *self.truth, *vis, *self.ekf, *self.ekf_std, *gyro,
                           *self.true_bias, *self.ekf_bias, *self.true_mag_bias, *self.ekf_mag_bias,
                           round(t, 4), self.height, self.baro_height, *quality, *nis, *self.setpoint, delay,
                           *(vis_truth or (math.nan, math.nan))])

    @property
    def drift_on(self):
        return any(abs(b) > 0 for b in self.true_bias)

    @property
    def iron_on(self):
        return any(abs(b) > 0 for b in self.true_mag_bias)

    def print_status(self):
        if self.truth is None:
            self.get_logger().info('waiting for ground truth and the EKF (it starts once '
                                   'the cameras see the ground, i.e. after take-off)...',
                                   throttle_duration_sec=10)
            return
        self.file.flush()
        deg = math.degrees

        def err(est, n=3):
            if est is None:
                return ' '.join(['  --  '] * n)
            e = wrap_angle(np.array(est[:n]) - self.truth[:n])
            return ' '.join(f'{deg(x):+6.2f}' for x in e)

        line = (f'[drift {"ON " if self.drift_on else "OFF"} iron {"ON " if self.iron_on else "OFF"} '
                f'thr {self.throttle:4.2f}] truth R {deg(self.truth[0]):+6.1f} P {deg(self.truth[1]):+6.1f} '
                f'Y {deg(self.truth[2]):+6.1f} | error [deg]: vision R/P {err(self.vision, 2)}  '
                f'ekf R/P/Y {err(self.ekf)} (yaw 3sd {3 * deg(self.ekf_std[2]):4.1f})  '
                f'gyro-only R/P/Y {err(self.gyro)}')
        biases = (f'    gyro bias [deg/s] true {self.fmt(self.true_bias, deg)} ekf {self.fmt(self.ekf_bias, deg)}'
                  f' | mag bias [uT] true {self.fmt(self.true_mag_bias)} ekf {self.fmt(self.ekf_mag_bias)}')
        self.get_logger().info(line)
        self.get_logger().info(biases)

        self.n_status += 1
        if self.n_status % 10 == 0 and len(self.vision_errors) >= 50:
            e = np.degrees(np.array(self.vision_errors))
            self.get_logger().info(
                f'vision error over {len(e)} frames: mean R {e[:, 0].mean():+.2f} P {e[:, 1].mean():+.2f}, '
                f'std R {e[:, 0].std():.2f} P {e[:, 1].std():.2f} deg  '
                f'-> sigma_vision_deg: [{e[:, 0].std():.2f}, {e[:, 1].std():.2f}]')

    @staticmethod
    def fmt(b, f=lambda x: x):
        return '[' + ' '.join(f'{f(x):+5.2f}' for x in b) + ']'

    def destroy_node(self):
        self.file.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = MonitorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()


if __name__ == '__main__':
    main()
