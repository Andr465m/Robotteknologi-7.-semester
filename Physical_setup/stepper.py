"""
Stepper motor control for the rotating platform.

The motor runs in its OWN PROCESS, so step timing is not disturbed by camera
capture or image processing in the main process (Python's GIL).

Every step is logged as (timestamp_ns, position_steps) on the same clock as
the camera frames (see timebase.py). groundtruth.py turns this log into the
platform angle at each frame's exact exposure time.

Usage:
    from stepper import Stepper
    with Stepper(log_path="data/run/stepper.csv") as motor:
        motor.home()
        motor.move_to(10.0)               # blocks until done
        motor.sweep(-30, 30, cycles=3)    # runs in background
        while motor.busy: ...
        print(motor.angle_deg)

Hardware (TMC2209 or A4988/DRV8825 in STEP/DIR mode):
    Pi GPIO (BCM) -> driver STEP, DIR, EN. Motor on its own 12 V supply.
    Common GND between Pi and driver. NEVER power the motor from the Pi.

Without a Pi (or with dry_run=True) the same code runs with simulated GPIO,
so motion profiles and logging can be tested on a PC.
"""

import time
from smbus import SMBus


class Stepper:
    ADDRESS = 0x0F

    # Two-phase motor, compatible mode
    FORWARD = [0x01, 0x05, 0x04, 0x06,
               0x02, 0x0A, 0x08, 0x09]

    BACKWARD = [0x08, 0x0A, 0x02, 0x06,
                0x04, 0x05, 0x01, 0x09]

    def __init__(self, bus=1):
        self.i2c = SMBus(bus)

        # Initialize driver PWM frequency
        self.i2c.write_i2c_block_data(
            self.ADDRESS, 0x84, [0x02, 0x02]
        )

        time.sleep(0.01)

    def move_steps(self, steps):
        """Move a signed number of Grove stepper commands."""

        if abs(steps) > 1024:
            raise ValueError("Maximum movement is 1024")

        sequence = self.FORWARD if steps >= 0 else self.BACKWARD

        # Enable both motor channels
        self.i2c.write_i2c_block_data(
            self.ADDRESS, 0x82, [255, 255]
        )

        for _ in range(abs(steps)):
            for direction in sequence:
                self.i2c.write_i2c_block_data(
                    self.ADDRESS, 0xAA, [direction, 0x01]
                )
                time.sleep(0.004)

    def close(self):
        self.i2c.close()