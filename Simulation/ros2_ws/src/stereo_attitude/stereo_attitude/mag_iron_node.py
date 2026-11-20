"""Gazebo magnetometer -> FRD, plus a switchable iron offset for the estimator:

    b_m = hard_iron + motor_offset * (w / w_max)^2      (motor current ~ torque ~ w^2)

    sub /mag/raw, /motor/speed   pub /mag/field, /mag_iron/offset (true b_m), /motor/throttle
    srv /mag_iron/enable
"""
import numpy as np
import rclpy
from actuator_msgs.msg import Actuators
from geometry_msgs.msg import Vector3Stamped
from rclpy.node import Node
from sensor_msgs.msg import MagneticField
from std_msgs.msg import Float64
from std_srvs.srv import SetBool

from .frames import flu_to_frd

TESLA_TO_UT = 1e6


class MagIronNode(Node):
    def __init__(self):
        super().__init__('mag_iron')
        self.hard_iron = np.array(self.declare_parameter('hard_iron_uT', [4.0, -3.0, 5.0]).value)
        self.motor_offset = np.array(self.declare_parameter('motor_offset_uT', [0.5, 2.0, -5.0]).value)
        self.max_motor_speed = self.declare_parameter('max_motor_speed', 1000.0).value
        self.enabled = self.declare_parameter('start_enabled', True).value
        self.throttle = 0.0

        self.create_subscription(MagneticField, 'mag/raw', self.on_mag, 10)
        self.create_subscription(Actuators, 'motor/speed', self.on_motor, 10)
        self.pub_mag = self.create_publisher(MagneticField, 'mag/field', 10)
        self.pub_offset = self.create_publisher(Vector3Stamped, 'mag_iron/offset', 10)
        self.pub_throttle = self.create_publisher(Float64, 'motor/throttle', 10)
        self.create_service(SetBool, 'mag_iron/enable', self.on_switch)

    def on_switch(self, request, response):
        self.enabled = request.data
        response.success = True
        response.message = f'iron offset {"ON" if self.enabled else "OFF"}'
        self.get_logger().warn(response.message)
        return response

    def on_motor(self, msg):
        if msg.velocity:
            self.throttle = min(1.0, abs(msg.velocity[0]) / self.max_motor_speed)

    def offset(self):
        if not self.enabled:
            return np.zeros(3)
        return self.hard_iron + self.motor_offset * self.throttle ** 2

    def on_mag(self, msg):
        f = msg.magnetic_field
        b_m = self.offset()
        field = flu_to_frd(f.x, f.y, f.z) * TESLA_TO_UT + b_m

        out = MagneticField()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'base_link_frd'
        out.magnetic_field.x, out.magnetic_field.y, out.magnetic_field.z = field / TESLA_TO_UT
        self.pub_mag.publish(out)

        o = Vector3Stamped()
        o.header = out.header
        o.vector.x, o.vector.y, o.vector.z = b_m
        self.pub_offset.publish(o)
        self.pub_throttle.publish(Float64(data=self.throttle))


def main():
    rclpy.init()
    rclpy.spin(MagIronNode())


if __name__ == '__main__':
    main()
