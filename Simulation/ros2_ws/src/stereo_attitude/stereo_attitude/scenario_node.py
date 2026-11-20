"""Scripted evaluation flight (phases A-F), phase times in phases_*.csv.

    ros2 run stereo_attitude scenario [--only D,E]

  A baseline      circle, drift off                         90 s
  B drift_circle  drift on, circle                         120 s
  C drift_line    straight east-west legs                  180 s
  D attitude      scripted stick: bank +20/-30, pitch +5/-3 deg
  E outage        camera off for 30 s in a 15 deg bank
  F climb         circle at 0.5x, 1.5x and 1x the cruise height, 60 s each
Durations scale with sqrt(PLANE_SPAN).
"""
import argparse
import csv
import math
import os
import threading
import time

import rclpy
from geometry_msgs.msg import Vector3, Vector3Stamped
from rcl_interfaces.msg import Parameter as ParameterMsg
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_srvs.srv import SetBool, Trigger

PHASES = 'ABCDEF'


class Scenario(Node):
    def __init__(self, log_dir, name='scenario'):
        super().__init__(name, parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.s = float(os.environ.get('PLANE_SPAN') or 4.8)
        self.alt0 = 3000.0               # cruise height (pilot default)
        self.height = math.nan
        self.h_ref = self.alt0           # held by the scripted stick in phase D
        self.ekf_up = False
        self.create_subscription(Vector3Stamped, 'pilot/airspeed',
                                 lambda m: setattr(self, 'height', m.vector.z), 10)
        self.create_subscription(Vector3Stamped, 'ekf/attitude', lambda m: setattr(self, 'ekf_up', True), 10)
        self.pub_sp = self.create_publisher(Vector3, 'pilot/attitude_setpoint', 10)
        self.service_clients = {}
        os.makedirs(log_dir, exist_ok=True)
        self.path = os.path.join(log_dir, time.strftime('phases_%Y%m%d_%H%M%S.csv'))
        self.file = open(self.path, 'w', newline='')
        self.csv = csv.writer(self.file)
        self.csv.writerow(['phase', 'name', 't_start', 't_end'])

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def wait(self, seconds):
        """Sim time x sqrt(span): the plane's own time scale."""
        end = self.now() + seconds * math.sqrt(self.s)
        while self.now() < end:
            time.sleep(0.05)

    def call(self, srv_type, name, request, retries=1):
        if name not in self.service_clients:
            self.service_clients[name] = self.create_client(srv_type, name)
        client = self.service_clients[name]
        for _ in range(retries):
            if not client.wait_for_service(timeout_sec=30.0):
                raise SystemExit(f'{name} not available: is the simulation running (./run.sh)?')
            future = client.call_async(request)
            while not future.done():
                time.sleep(0.05)
            result = future.result()
            if getattr(result, 'success', True):
                return result
            self.get_logger().warn(f'{name}: {result.message}, retrying')
            time.sleep(3.0)
        raise SystemExit(f'{name} failed: {result.message}')

    def pilot(self, action, retries=1):
        return self.call(Trigger, f'/pilot/{action}', Trigger.Request(), retries)

    def switch(self, what, on):
        self.call(SetBool, f'/{what}/enable', SetBool.Request(data=on))
        self.get_logger().info(f'{what} {"ON" if on else "OFF"}')

    def reset_tracks(self):
        self.call(Trigger, '/nav/reset', Trigger.Request())

    def set_height(self, height):
        self.set_pilot_param('altitude', height)

    def set_pilot_param(self, name, number):
        value = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(number))
        self.call(SetParameters, '/pilot/set_parameters',
                  SetParameters.Request(parameters=[ParameterMsg(name=name, value=value)]))

    def stick(self, roll_deg, pitch_deg, seconds):
        """Hold (roll, pitch) relative to level flight, plus a slow height correction towards h_ref."""
        end = self.now() + seconds * math.sqrt(self.s)
        while True:
            dh = self.h_ref - self.height if math.isfinite(self.height) else 0.0
            pitch = pitch_deg + max(-4.0, min(4.0, 0.15 * dh / self.s))
            self.pub_sp.publish(Vector3(x=math.radians(roll_deg), y=math.radians(pitch)))
            if self.now() >= end:
                break
            time.sleep(0.1)

    def phase(self, key, name, run):
        self.get_logger().info(f'=== phase {key}: {name}')
        t0 = self.now()
        run()
        self.csv.writerow([key, name, f'{t0:.3f}', f'{self.now():.3f}'])
        self.file.flush()

    def start(self):
        self.get_logger().info('taking off ...')
        self.pilot('takeoff', retries=60)            # until PX4 is ready
        while self.height < 0.9 * self.alt0 or not self.ekf_up:
            time.sleep(0.2)
        self.pilot('circle')
        self.wait(20)

    def a_baseline(self):
        self.switch('imu_drift', False)
        self.switch('mag_iron', True)
        self.wait(90)

    def b_drift_circle(self):
        self.switch('imu_drift', True)
        self.wait(120)

    def c_drift_line(self):
        self.reset_tracks()
        self.pilot('line')
        self.wait(180)

    def d_attitude(self):
        self.pilot('circle')
        self.wait(25)
        self.reset_tracks()
        self.h_ref = self.alt0
        self.pilot('attitude')
        for roll, pitch, seconds in [(0, 0, 20), (20, 2, 15), (0, 0, 10), (-30, 3, 15), (0, 0, 10),
                                     (0, 5, 10), (0, -3, 10), (0, 0, 20)]:
            self.stick(roll, pitch, seconds)

    def e_outage(self):
        self.stick(15, 1, 5)
        self.switch('vision', False)
        self.stick(15, 1, 30)
        self.switch('vision', True)
        self.stick(15, 1, 30)
        self.stick(0, 0, 0)

    def f_climb(self):
        self.reset_tracks()
        for factor in (0.5, 1.5, 1):
            target = factor * self.alt0
            self.set_height(target)
            self.pilot('circle')
            while abs(self.height - target) > 0.05 * target:
                time.sleep(0.5)
            self.wait(60)

    def run(self, only):
        steps = {'A': ('baseline', self.a_baseline), 'B': ('drift_circle', self.b_drift_circle),
                 'C': ('drift_line', self.c_drift_line), 'D': ('attitude', self.d_attitude),
                 'E': ('outage', self.e_outage), 'F': ('climb', self.f_climb)}
        self.start()
        for key in only:
            self.phase(key, *steps[key])
        self.switch('imu_drift', False)
        self.set_height(self.alt0)
        self.pilot('circle')
        self.get_logger().info(f'done. Phases: {self.path}\n'
                               '  python3 /workspace/Simulation/scripts/evaluate.py')


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--only', default=','.join(PHASES), help='phases, e.g. A,B,D')
    args, _ = parser.parse_known_args()
    only = [p.strip().upper() for p in args.only.split(',') if p.strip()]

    rclpy.init()
    node = Scenario(os.environ.get('STEREO_LOG_DIR', os.path.expanduser('~/stereo_attitude_logs')))
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin)
    spinner.start()
    try:
        node.run(only)
    finally:
        node.file.close()
        executor.shutdown(timeout_sec=2.0)
        spinner.join(timeout=3.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
