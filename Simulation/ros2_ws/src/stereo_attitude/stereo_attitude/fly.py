"""Fly from the command line: the same as the buttons in Foxglove.

    ros2 run stereo_attitude fly takeoff
    ros2 run stereo_attitude fly circle                 # (takes off first if needed)
    ros2 run stereo_attitude fly line --length 600
    ros2 run stereo_attitude fly survey                 # 8 x 8 km lawnmower over home (params.yaml)
    ros2 run stereo_attitude fly attitude               # attitude flight: stick in Foxglove
    ros2 run stereo_attitude fly hold
    ros2 run stereo_attitude fly circle --altitude 2000 # new height setpoint (default 3000 m)

The pilot node (pilot_node.py, started with the simulation) owns the MAVLink
link to PX4; this only sets its parameters and calls its services.
"""
import argparse

import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from std_srvs.srv import Trigger


def call(node, client, request, timeout=10.0):
    if not client.wait_for_service(timeout_sec=timeout):
        raise SystemExit(f'{client.srv_name} not available: is the simulation running (./run.sh)?')
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    return future.result()


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('action', choices=['takeoff', 'circle', 'line', 'survey', 'attitude', 'hold', 'level'])
    parser.add_argument('--altitude', type=float, help='height setpoint above home [m]')
    parser.add_argument('--radius', type=float, help='circle radius [m]')
    parser.add_argument('--length', type=float, help='line leg length [m]')
    args = parser.parse_args()

    rclpy.init()
    node = rclpy.create_node('fly')
    params = [Parameter(name=name, value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE,
                                                         double_value=value))
              for name, value in [('altitude', args.altitude), ('circle_radius', args.radius),
                                  ('line_length', args.length)] if value is not None]
    if params:
        call(node, node.create_client(SetParameters, '/pilot/set_parameters'),
             SetParameters.Request(parameters=params))
    result = call(node, node.create_client(Trigger, f'/pilot/{args.action}'), Trigger.Request())
    print(result.message if result else 'no answer from the pilot node')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
