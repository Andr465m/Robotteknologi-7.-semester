"""Repeatable experiment flight for the report: the same flight on every map and height.

    ./run.sh experiment                                   # aau + pokrovsk at 1, 2 and 3 km (from the host)
    ros2 run stereo_attitude experiment --altitude 2000   # one flight in the running simulation

  G ground   on the ground, IMU drift and iron offset switched on                    --ground s
  C climb    take-off, then circling over home up to --altitude (m above home); the EKF
             initialises from its first stereo fix on the way up (~120 m)
  P pattern  survey ("lawnmower") centred on home: east-west legs of --width m,
             --spacing m apart, flown until --distance km (counted from the end of the
             climb, so the run-in from home to the first leg is included)

The drift (step + random walk with a fixed seed, params.yaml) and the pattern are the
same in every run, so runs differ only in the map and the height. Writes, next to the
monitor and nav logs (STEREO_LOG_DIR): phases_*.csv and experiment.json (world, height,
pattern, timing). scripts/evaluate.py makes the figures and tables of one run;
evaluate.py --summary <folder> compares the runs.
"""
import argparse
import json
import math
import os
import threading
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String

from .scenario_node import Scenario


class Experiment(Scenario):
    def __init__(self, log_dir, args):
        super().__init__(log_dir, name='experiment')
        self.args = args
        self.alt0 = args.altitude
        self.flown = 0.0                      # horizontal distance flown (ground truth) [m]
        self.last_xy = None
        self.stage = None                     # G, C, P while flying (progress reports)
        self.ground_end = self.climb_t0 = self.pattern_t0 = self.pattern_start = 0.0
        self.create_subscription(Odometry, 'ground_truth/odom', self.on_odom, 50)
        self.status = ''                      # pilot status line: PX4 mode first
        self.create_subscription(String, 'pilot/status', lambda m: setattr(self, 'status', m.data), 10)
        self.meta_path = os.path.join(log_dir, 'experiment.json')
        self.meta = {'world': os.environ.get('PX4_GZ_WORLD', 'stereo_field'), 'altitude_m': args.altitude,
                     'distance_km': args.distance, 'pattern': 'survey', 'survey_width_m': args.width,
                     'survey_spacing_m': args.spacing, 'ground_s': args.ground, 'plane_span_m': self.s,
                     'speed_factor': float(os.environ.get('PX4_SIM_SPEED_FACTOR') or 1.0),
                     'started': time.strftime('%Y-%m-%d %H:%M:%S'), 'phases_csv': os.path.basename(self.path),
                     'completed': False}
        self.save_meta()

    def save_meta(self):
        with open(self.meta_path, 'w') as f:
            json.dump(self.meta, f, indent=1)

    def on_odom(self, msg):
        p = msg.pose.pose.position
        if self.last_xy is not None:
            self.flown += math.hypot(p.x - self.last_xy[0], p.y - self.last_xy[1])
        self.last_xy = (p.x, p.y)

    def wait_until(self, done, timeout, what):
        """Wait (sim time) until done() is true; give up after `timeout` s."""
        end = self.now() + timeout
        while not done():
            if self.now() > end:
                raise SystemExit(f'{what}: not done after {timeout:.0f} s of sim time')
            self.check_clock()
            time.sleep(0.2)

    def check_clock(self, limit=120.0):
        """The sim-time timeouts cannot fire if the ROS clock stops (e.g. the gz -> ROS
        bridge stalls while Gazebo runs on): give up after `limit` s of real time."""
        now, wall = self.now(), time.monotonic()
        if now != getattr(self, 'clock_seen', None):
            self.clock_seen, self.clock_wall = now, wall
        elif wall - self.clock_wall > limit:
            raise SystemExit(f'the ROS clock has not moved for {limit:.0f} s of real time (sim time '
                             f'{now:.0f} s): the gz -> ROS bridge stalled? (see ros.log)')

    # ----------------------------------------------------------- progress
    CLIMB_RATE, GROUND_SPEED, TAKEOFF_S, EVALUATION_S = 6.0, 33.0, 40.0, 90.0   # first guesses

    def remaining(self):
        """(phase text, sim seconds left) from what is done so far and the rates measured."""
        now, goal = self.now(), 1000.0 * self.args.distance
        climb_full = self.TAKEOFF_S + self.alt0 / self.CLIMB_RATE
        if self.stage == 'G':
            return 'ground', max(0.0, self.ground_end - now) + climb_full + goal / self.GROUND_SPEED
        if self.stage == 'C':
            h = self.height if math.isfinite(self.height) else 0.0
            dt = now - self.climb_t0
            rate = h / dt if dt > 60 and h > 30 else self.CLIMB_RATE
            left = max(0.0, 0.98 * self.alt0 - h) / max(rate, 0.5) + (self.TAKEOFF_S if dt < 60 else 0.0)
            return f'climb {h:.0f}/{self.alt0:.0f} m', left + goal / self.GROUND_SPEED
        done, dt = self.flown - self.pattern_start, now - self.pattern_t0
        speed = done / dt if dt > 60 and done > 1000 else self.GROUND_SPEED
        return f'pattern {done / 1000:.1f}/{self.args.distance:.0f} km', max(0.0, goal - done) / speed

    def report_progress(self):
        """Every 20 s: percentage done and the time until the results are written."""
        while self.stage is not None:
            time.sleep(20.0)
            if self.stage is None:
                break
            text, left = self.remaining()
            elapsed, wall = self.now() - self.t0, time.monotonic() - self.wall0
            speed = elapsed / wall if wall > 30 else self.meta['speed_factor']
            pct = 100.0 * elapsed / max(elapsed + left, 1e-6)
            minutes = (left / max(speed, 0.05) + self.EVALUATION_S) / 60.0
            self.get_logger().info(f'[{pct:3.0f} %] {text} | ~{minutes:.0f} min left '
                                   f'(sim x{speed:.1f} real time)')

    # ------------------------------------------------------------- phases
    def ground(self):
        self.ground_end = self.now() + self.args.ground
        self.stage = 'G'
        self.switch('imu_drift', True)                 # nav restarts its tracks by itself
        self.switch('mag_iron', True)
        self.wait_until(lambda: self.now() >= self.ground_end, self.args.ground + 60, 'ground phase')

    def climb(self):
        self.climb_t0, self.stage = self.now(), 'C'
        self.set_height(self.alt0)
        self.get_logger().info(f'taking off, climbing to {self.alt0:.0f} m ...')
        self.pilot('takeoff', retries=200)             # waits for PX4 to be ready
        self.wait_until(lambda: self.height >= 0.98 * self.alt0, 900 + self.alt0 / 2.0, 'climb')

    def pattern(self):
        self.set_pilot_param('survey_width', self.args.width)
        self.set_pilot_param('survey_spacing', self.args.spacing)
        self.reset_tracks()                            # dead reckoning over the pattern only
        self.pilot('survey')
        # The pilot uploads and starts the mission in the background: make sure PX4
        # flies it (else the circling over home would be counted as the pattern)
        self.wait_until(lambda: self.status.startswith('MISSION'), 120, 'survey start (see ros.log)')
        start, goal = self.flown, 1000.0 * self.args.distance
        self.pattern_start, self.pattern_t0, self.stage = start, self.now(), 'P'
        # Generous timeout: half the trim airspeed of the 4.8 m plane
        end = self.now() + goal / 15.0 + 600
        t_mission = self.now()
        while self.flown - start < goal:
            if self.now() > end:
                raise SystemExit(f'pattern: only {(self.flown - start) / 1000:.1f} km flown')
            if self.status.startswith('MISSION'):
                t_mission = self.now()
            elif self.now() - t_mission > 30:           # e.g. a PX4 failsafe (Return)
                raise SystemExit(f'pattern: PX4 left the mission ({self.status.split("|")[0].strip()}) '
                                 f'after {(self.flown - start) / 1000:.1f} km')
            self.check_clock()
            time.sleep(0.5)
        self.meta['pattern_distance_km'] = round((self.flown - start) / 1000.0, 2)

    def pilot_ready(self):
        """PX4 connected and its home position known (the pilot's status shows the mode)."""
        return bool(self.status) and not self.status.startswith(('connecting', 'waiting'))

    def run(self):
        # Not the EKF: it initialises from its first stereo fix, which needs height
        # (the disparity is too large on the ground), so it starts during the climb
        self.get_logger().info('waiting for PX4 (pilot connected, home position) ...')
        self.wait_until(self.pilot_ready, 1200, 'PX4 start')
        self.t0, self.wall0 = t0, wall0 = self.now(), time.monotonic()
        self.stage = 'G'
        threading.Thread(target=self.report_progress, daemon=True).start()
        try:
            for key, name, step in [('G', 'ground', self.ground), ('C', 'climb', self.climb),
                                    ('P', 'pattern', self.pattern)]:
                self.phase(key, name, step)
        finally:
            self.stage = None                          # ends the progress reports
        self.pilot('circle')                           # loiter over home at the same height
        sim, wall = self.now() - t0, time.monotonic() - wall0
        self.meta.update(completed=True, sim_duration_s=round(sim, 1), wall_duration_s=round(wall, 1),
                         achieved_speed=round(sim / wall, 2), finished=time.strftime('%Y-%m-%d %H:%M:%S'))
        self.save_meta()
        self.get_logger().info(f'experiment done: {self.meta_path}')


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--altitude', type=float, default=3000.0, help='flight height above home [m]')
    parser.add_argument('--distance', type=float, default=80.0, help='pattern length [km]')
    parser.add_argument('--width', type=float, default=8000.0, help='survey leg length [m]')
    parser.add_argument('--spacing', type=float, default=1000.0, help='survey leg spacing [m]')
    parser.add_argument('--ground', type=float, default=30.0, help='time on the ground with drift [s]')
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = Experiment(os.environ.get('STEREO_LOG_DIR', os.path.expanduser('~/stereo_attitude_logs')), args)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin)
    spinner.start()
    try:
        node.run()
    finally:
        node.file.close()
        executor.shutdown(timeout_sec=2.0)
        spinner.join(timeout=3.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
