"""Control a stepper through the Seeed Grove I2C Motor Driver v1.3.

The Grove board contains its own microcontroller.  The Pi must therefore send
the same I2C direction-register writes as Seeed's Arduino library; it must not
try to generate coil phases with Raspberry Pi GPIO pins.
"""

from __future__ import annotations

import argparse
import csv
import errno
import threading
import time
from pathlib import Path

from smbus2 import SMBus, i2c_msg

from config import CONFIG
from timebase import now_ns


class Stepper:
    """Grove I2C motor driver with the API used by ``main.py``.

    ``move_to`` uses the driver's fine two-phase sequence (one motor step per
    sequence index).  ``run_compatible`` reproduces the Arduino call
    ``StepperRun(steps, 1, 0)`` exactly: eight I2C direction writes per count.
    """

    PWM = 0x82
    FREQUENCY = 0x84
    DIRECTION = 0xAA
    NOTHING = 0x01

    # Fine mode from Seeed's StepperRun(..., type=1, mode=1).  Each index
    # comprises two direction patterns and advances one motor full step.
    FORWARD = (
        (0b0001, 0b0101),
        (0b0100, 0b0110),
        (0b0010, 0b1010),
        (0b1000, 0b1001),
    )
    BACKWARD = (
        (0b1000, 0b1010),
        (0b0010, 0b0110),
        (0b0100, 0b0101),
        (0b0001, 0b1001),
    )

    # The eight patterns used by the Arduino library in compatible mode.
    COMPAT_FORWARD = (0b0001, 0b0101, 0b0100, 0b0110,
                      0b0010, 0b1010, 0b1000, 0b1001)
    COMPAT_BACKWARD = (0b1000, 0b1010, 0b0010, 0b0110,
                       0b0100, 0b0101, 0b0001, 0b1001)
    PHASE_DELAY_S = 0.004

    def __init__(self, cfg=CONFIG.stepper, log_path=None, dry_run=False):
        self.cfg = cfg
        self.address = cfg.i2c_address
        self.dry_run = dry_run
        self.i2c = None

        self.position = 0  # full motor steps, relative to the manual home mark
        self.phase_index = 0
        self._busy = threading.Event()
        self._stop = threading.Event()
        self._thread = None
        self._error = None

        if not dry_run:
            self.i2c = SMBus(cfg.i2c_bus)
            # Match Motor.begin(address): 10 ms startup wait, then PWM frequency
            # value 0x0202 (written low byte first).
            time.sleep(0.010)
            self._write(self.FREQUENCY, [0x02, 0x02])

        self.log_file = None
        self.logger = None
        if log_path:
            path = Path(log_path)
            path.parent.mkdir(parents=True, exist_ok=True)
            new_file = not path.exists() or path.stat().st_size == 0
            self.log_file = path.open("a", newline="")
            self.logger = csv.writer(self.log_file)
            if new_file:
                self.logger.writerow(["t_ns", "steps", "deg_per_step"])
            self._log()

    def _write(self, command, data):
        if not self.dry_run:
            # Seeed's Arduino library sends a plain I2C transaction:
            # command byte followed immediately by payload bytes. SMBus block
            # writes insert a length byte, which this controller does not use.
            payload = [command, *data]
            for attempt in range(3):
                try:
                    message = i2c_msg.write(self.address, payload)
                    self.i2c.i2c_rdwr(message)
                    return
                except OSError as error:
                    # Linux reports an I2C NACK as EREMOTEIO (121). Retrying
                    # the same register value is safe and handles brief bus
                    # contention or a just-recovering driver controller.
                    if error.errno != errno.EREMOTEIO or attempt == 2:
                        raise OSError(
                            error.errno,
                            f"I2C write to 0x{self.address:02X} failed "
                            f"(command 0x{command:02X}, data {data}): {error}",
                        ) from error
                    time.sleep(0.005)

    def _set_power(self, power):
        power = max(0, min(255, int(power)))
        self._write(self.PWM, [power, power])

    def _set_direction(self, pattern):
        # DirectionSet expects three bytes: command, pattern, Nothing.
        self._write(self.DIRECTION, [pattern, self.NOTHING])

    @property
    def deg_per_step(self):
        return self.cfg.deg_per_step

    @property
    def angle_deg(self):
        return self.position * self.deg_per_step

    @property
    def busy(self):
        return self._busy.is_set()

    @property
    def homed(self):
        # There is no home switch; home() defines the current physical angle as 0.
        return True

    def _log(self):
        if self.logger:
            self.logger.writerow([now_ns(), self.position, self.deg_per_step])
            self.log_file.flush()

    def _run_steps(self, count, direction, speed_deg_s=None):
        if count <= 0:
            return

        sequence = self.FORWARD if direction > 0 else self.BACKWARD
        self._set_power(255)
        speed = min(speed_deg_s or self.cfg.max_speed_deg_s,
                    self.cfg.max_speed_deg_s)
        phase_delay = max(
            self.PHASE_DELAY_S,
            self.deg_per_step / (2 * speed) if speed > 0 else self.PHASE_DELAY_S,
        )

        for _ in range(count):
            if self._stop.is_set():
                break
            for pattern in sequence[self.phase_index]:
                if self._stop.is_set():
                    break
                self._set_direction(pattern)
                time.sleep(phase_delay)
            if self._stop.is_set():
                break

            # Seeed's fine-mode implementation advances its phase counter in
            # both directions; the reverse table provides the reverse sequence.
            self.phase_index = (self.phase_index + 1) % 4
            self.position += direction
            self._log()

    def _run_compatible(self, count, direction):
        """Run the Arduino library's type=1, mode=0 sequence."""
        if count <= 0:
            return
        sequence = self.COMPAT_FORWARD if direction > 0 else self.COMPAT_BACKWARD
        self._set_power(255)
        for _ in range(count):
            if self._stop.is_set():
                break
            for pattern in sequence:
                if self._stop.is_set():
                    break
                self._set_direction(pattern)
                time.sleep(self.PHASE_DELAY_S)
            if self._stop.is_set():
                break
            # Compatible mode's one count contains four fine-mode steps.
            self.position += direction * 4
            self.phase_index = (self.phase_index + (4 if direction > 0 else -4)) % 4
            self._log()

    def run_compatible(self, steps, wait=True):
        """Equivalent to ``Motor.StepperRun(steps, 1, 0)``.

        The Arduino library accepts -1024..1024 and clamps outside that range.
        A positive count rotates clockwise according to the driver convention.
        """
        steps = max(-1024, min(1024, int(steps)))
        self._start(
            lambda: self._run_compatible(abs(steps), 1 if steps >= 0 else -1),
            wait,
        )

    def _move_to(self, angle, speed_deg_s=None):
        angle = max(self.cfg.min_angle_deg, min(self.cfg.max_angle_deg, angle))
        target = round(angle / self.deg_per_step)
        delta = target - self.position
        if delta:
            self._run_steps(
                abs(delta), 1 if delta > 0 else -1, speed_deg_s
            )

    def _start(self, function, wait):
        if self.busy:
            raise RuntimeError("Motor is already moving")
        self._stop.clear()
        self._error = None
        self._busy.set()
        self._thread = threading.Thread(
            target=self._worker, args=(function,), daemon=True
        )
        self._thread.start()
        if wait:
            self.wait()

    def _worker(self, function):
        try:
            function()
        except Exception as error:
            self._error = error
        finally:
            self._busy.clear()

    def wait(self, timeout=None):
        if self._thread:
            self._thread.join(timeout)
        if self.busy:
            return False
        if self._error:
            error = self._error
            self._error = None
            raise RuntimeError("Stepper movement failed") from error
        return True

    def home(self, wait=True):
        def action():
            print("[stepper] No home switch; treating the current angle as zero.")
            self.position = 0
            self.phase_index = 0
            self._log()

        self._start(action, wait)

    def move_to(self, deg, speed_deg_s=None, wait=True):
        self._start(lambda: self._move_to(deg, speed_deg_s), wait)

    def sweep(self, a, b, cycles=1, speed_deg_s=None, dwell_s=0.5, wait=False):
        def action():
            for _ in range(cycles):
                for target in (a, b):
                    if self._stop.is_set():
                        return
                    self._move_to(target, speed_deg_s)
                    if self._stop.wait(dwell_s):
                        return

        self._start(action, wait)

    def stop(self):
        self._stop.set()
        self.wait()

    def close(self):
        self.stop()
        if self.i2c:
            # Release the windings and close the bus.  L298 direction 0 de-energizes
            # both bridges on the Grove driver's documented direction register.
            self._set_direction(0)
            self._set_power(0)
            self.i2c.close()
            self.i2c = None
        if self.log_file:
            self.log_file.close()
            self.log_file = None

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()


def main():
    parser = argparse.ArgumentParser(description="Test the Grove I2C stepper driver")
    parser.add_argument("--angle", type=float, default=10.0,
                        help="angle to move to in degrees (default: 10)")
    parser.add_argument("--dry-run", action="store_true",
                        help="run without opening the I2C bus")
    args = parser.parse_args()

    with Stepper(dry_run=args.dry_run) as motor:
        motor.home()
        motor.move_to(args.angle)
        print(f"Finished at {motor.angle_deg:.2f} degrees")


if __name__ == "__main__":
    main()
