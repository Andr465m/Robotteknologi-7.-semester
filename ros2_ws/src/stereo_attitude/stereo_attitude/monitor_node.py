"""Compares every estimate with the Gazebo ground truth.

Prints a status line every second, writes a CSV log (plot it with
scripts/plot_log.py) and keeps statistics of the vision error, from which
it suggests R for the EKF (Section 5.4.7).

    sub  /ground_truth/odom   nav_msgs/Odometry (Gazebo, ENU/FLU)
    sub  /vision/attitude, /ekf/attitude, /gyro_only/attitude, /ekf/bias, /imu_drift/bias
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

from .frames import gz_quat_to_euler, wrap_angle

NAN3 = (math.nan, math.nan, math.nan)
COLUMNS = ['t', 'drift_on',
           'true_roll', 'true_pitch', 'vis_roll', 'vis_pitch', 'vis_height',
           'ekf_roll', 'ekf_pitch', 'gyro_roll', 'gyro_pitch',
           'true_bp', 'true_bq', 'true_br', 'ekf_bp', 'ekf_bq', 'ekf_br']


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
        self.true_bias = self.ekf_bias = (0.0, 0.0, 0.0)
        self.new_vision = None
        self.vision_errors = []
        self.t0 = None
        self.n_status = 0

        self.pub_truth = self.create_publisher(Vector3Stamped, 'ground_truth/attitude', 10)
        self.create_subscription(Odometry, 'ground_truth/odom', self.on_truth, 10)
        self.create_subscription(Vector3Stamped, 'vision/attitude', self.on_vision, 10)
        self.create_subscription(Vector3Stamped, 'ekf/attitude', self.on_ekf, 100)
        self.create_subscription(Vector3Stamped, 'gyro_only/attitude',
                                 lambda m: setattr(self, 'gyro', vec(m)), 10)
        self.create_subscription(Vector3Stamped, 'ekf/bias',
                                 lambda m: setattr(self, 'ekf_bias', vec(m)), 10)
        self.create_subscription(Vector3Stamped, 'imu_drift/bias',
                                 lambda m: setattr(self, 'true_bias', vec(m)), 10)
        self.create_timer(1.0, self.print_status)
        self.get_logger().info(f'logging to {self.path}')

    def on_truth(self, msg):
        q = msg.pose.pose.orientation
        euler = gz_quat_to_euler(q.x, q.y, q.z, q.w)
        self.truth_history.append((stamp_to_sec(msg.header.stamp), euler))
        out = Vector3Stamped()
        out.header = msg.header
        out.vector.x, out.vector.y, out.vector.z = euler
        self.pub_truth.publish(out)

    def truth_at(self, t):
        """Ground truth closest in time to stamp t, so that the pipeline's latency
        does not show up as an estimation error during fast manoeuvres."""
        if not self.truth_history:
            return None
        return min(self.truth_history, key=lambda h: abs(h[0] - t))[1]

    def on_vision(self, msg):
        self.vision = self.new_vision = vec(msg)
        truth = self.truth_at(stamp_to_sec(msg.header.stamp))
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
        self.new_vision = None
        gyro = self.gyro or NAN3
        self.csv.writerow([round(t - self.t0, 4), int(self.drift_on),
                           *self.truth[:2], *vis, *self.ekf[:2], *gyro[:2],
                           *self.true_bias, *self.ekf_bias])

    @property
    def drift_on(self):
        return any(abs(b) > 0 for b in self.true_bias)

    def print_status(self):
        if self.truth is None:
            self.get_logger().info('waiting for ground truth and the EKF (it starts once '
                                   'the cameras see the ground, i.e. after take-off)...',
                                   throttle_duration_sec=10)
            return
        self.file.flush()
        deg = math.degrees

        def err(est):
            if est is None:
                return '   --      --  '
            e = wrap_angle(np.array(est[:2]) - self.truth[:2])
            return f'{deg(e[0]):+6.2f} {deg(e[1]):+6.2f}'

        line = (f'[drift {"ON " if self.drift_on else "OFF"}] '
                f'truth R {deg(self.truth[0]):+6.1f} P {deg(self.truth[1]):+6.1f} | '
                f'error R/P [deg]: vision {err(self.vision)}  ekf {err(self.ekf)}  '
                f'gyro-only {err(self.gyro)} | bias [deg/s] '
                f'true {self.fmt_bias(self.true_bias)} ekf {self.fmt_bias(self.ekf_bias)}')
        self.get_logger().info(line)

        self.n_status += 1
        if self.n_status % 10 == 0 and len(self.vision_errors) >= 50:
            e = np.degrees(np.array(self.vision_errors))
            self.get_logger().info(
                f'vision error over {len(e)} frames: mean R {e[:, 0].mean():+.2f} P {e[:, 1].mean():+.2f}, '
                f'std R {e[:, 0].std():.2f} P {e[:, 1].std():.2f} deg  '
                f'-> sigma_vision_deg: [{e[:, 0].std():.2f}, {e[:, 1].std():.2f}]')

    @staticmethod
    def fmt_bias(b):
        return '[' + ' '.join(f'{math.degrees(x):+5.2f}' for x in b) + ']'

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
