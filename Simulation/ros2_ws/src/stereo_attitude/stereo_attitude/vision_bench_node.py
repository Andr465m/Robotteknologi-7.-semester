"""Monte Carlo test of the stereo attitude (Section 5.4.7).

Runs against worlds/vision_bench.sdf: the static stereo rig is teleported to
random positions and attitudes over the landscape, and the roll/pitch from
/vision/attitude is compared with the commanded attitude. The result is the
measurement noise R of the EKF:  R = diag(var(phi_vis - phi), var(theta_vis - theta)).

    ros2 run stereo_attitude vision_bench --ros-args -p samples:=200

The altitude is drawn uniformly from altitude_range, so the log also gives the
error as a function of height (the usable altitude range), and /vision/quality
gives the inliers, the disparity residual and the processing time per frame.
"""
import csv
import math
import os
import subprocess
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Vector3Stamped
from rclpy.node import Node

from .frames import euler_to_gz_quat, wrap_angle


class VisionBenchNode(Node):
    def __init__(self):
        super().__init__('vision_bench')
        self.world = self.declare_parameter('world', 'vision_bench').value
        self.model = self.declare_parameter('model', 'stereo_rig').value
        self.samples = self.declare_parameter('samples', 200).value
        self.max_roll = math.radians(self.declare_parameter('max_roll_deg', 30.0).value)
        self.max_pitch = math.radians(self.declare_parameter('max_pitch_deg', 15.0).value)
        self.alt_range = (self.declare_parameter('min_altitude', 20.0).value,
                          self.declare_parameter('max_altitude', 50.0).value)
        self.tag = self.declare_parameter('tag', '').value      # e.g. orb / sift, in the file name
        self.settle_time = self.declare_parameter('settle_time', 0.5).value   # wall-clock [s]
        log_dir = os.path.expanduser(self.declare_parameter('log_dir', '~/stereo_attitude_logs').value)
        os.makedirs(log_dir, exist_ok=True)
        name = time.strftime('bench_%Y%m%d_%H%M%S') + (f'_{self.tag}' if self.tag else '')
        self.path = os.path.join(log_dir, name + '.csv')

        self.rng = np.random.default_rng(1)
        self.rows = []
        self.truth = None
        self.set_time = 0.0
        self.quality = {}                       # stamp -> (inliers, residual px, ms)
        self.create_subscription(Vector3Stamped, 'vision/quality', self.on_quality, 10)
        self.create_subscription(Vector3Stamped, 'vision/attitude', self.on_vision, 10)
        self.create_timer(0.1, self.check_timeout)
        self.next_pose()

    def next_pose(self):
        roll = self.rng.uniform(-self.max_roll, self.max_roll)
        pitch = self.rng.uniform(-self.max_pitch, self.max_pitch)
        yaw = self.rng.uniform(-math.pi, math.pi)
        x, y = self.rng.uniform(-500, 500, 2)
        z = self.rng.uniform(*self.alt_range)
        qx, qy, qz, qw = euler_to_gz_quat(roll, pitch, yaw)
        req = (f'name: "{self.model}", position: {{x: {x}, y: {y}, z: {z}}}, '
               f'orientation: {{x: {qx}, y: {qy}, z: {qz}, w: {qw}}}')
        subprocess.run(['gz', 'service', '-s', f'/world/{self.world}/set_pose',
                        '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                        '--timeout', '2000', '--req', req], capture_output=True)
        self.truth = (roll, pitch, z)
        self.set_time = time.monotonic()

    def on_quality(self, msg):
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        self.quality[stamp] = (msg.vector.x, msg.vector.y, msg.vector.z)
        if len(self.quality) > 50:
            self.quality.pop(next(iter(self.quality)))

    def on_vision(self, msg):
        # Ignore images that may have been rendered before the rig moved
        if self.truth is None or time.monotonic() - self.set_time < self.settle_time:
            return
        roll, pitch, z = self.truth
        err = wrap_angle(np.array([msg.vector.x - roll, msg.vector.y - pitch]))
        # the quality message is published right after the attitude (same stamp)
        quality = self.quality.get((msg.header.stamp.sec, msg.header.stamp.nanosec), (np.nan,) * 3)
        self.rows.append([roll, pitch, z, msg.vector.x, msg.vector.y, msg.vector.z, *err, *quality])
        n = len(self.rows)
        if n % 20 == 0:
            self.get_logger().info(f'{n}/{self.samples} samples')
        if n >= self.samples:
            self.finish()
        else:
            self.next_pose()

    def check_timeout(self):
        # No (good enough) vision measurement for this pose -> try another one
        if self.truth is not None and time.monotonic() - self.set_time > 5.0:
            self.get_logger().warn('no vision measurement for this pose, skipping it')
            self.next_pose()

    def finish(self):
        with open(self.path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['true_roll', 'true_pitch', 'altitude', 'vis_roll', 'vis_pitch',
                        'vis_height', 'err_roll', 'err_pitch', 'inliers', 'residual_px', 'ms'])
            w.writerows(self.rows)
        e = np.degrees(np.array(self.rows)[:, 6:8])
        self.get_logger().info(
            f'\n  {len(e)} samples written to {self.path}\n'
            f'  roll  error: mean {e[:, 0].mean():+.3f}  std {e[:, 0].std():.3f}  max {np.abs(e[:, 0]).max():.3f} deg\n'
            f'  pitch error: mean {e[:, 1].mean():+.3f}  std {e[:, 1].std():.3f}  max {np.abs(e[:, 1]).max():.3f} deg\n'
            f'  -> set sigma_vision_deg: [{e[:, 0].std():.2f}, {e[:, 1].std():.2f}] in config/params.yaml')
        self.truth = None
        raise SystemExit


def main():
    rclpy.init()
    try:
        rclpy.spin(VisionBenchNode())
    except SystemExit:
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
