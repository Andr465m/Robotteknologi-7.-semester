
import csv
import math
import threading
import time
from pathlib import Path

from smbus2 import SMBus
from config import CONFIG
from timebase import now_ns


class Stepper:

    # Grove driver commands
    PWM = 0x82
    FREQUENCY = 0x84
    DIRECTION = 0xAA

    # Fine-mode sequence for a two-phase motor
    FORWARD = [
        (0x01, 0x05),
        (0x04, 0x06),
        (0x02, 0x0A),
        (0x08, 0x09)
    ]

    BACKWARD = [
        (0x08, 0x0A),
        (0x02, 0x06),
        (0x04, 0x05),
        (0x01, 0x09)
    ]

    def __init__(self, cfg=CONFIG.stepper, log_path=None,
                 dry_run=False):

        self.cfg = cfg
        self.address = cfg.i2c_address
        self.dry_run = dry_run

        self.position = 0
        self.phase_index = 0

        self._busy = threading.Event()
        self._stop = threading.Event()
        self._thread = None
        self._error = None

        self.i2c = None

        if not dry_run:
            self.i2c = SMBus(cfg.i2c_bus)

            # Initialize Grove motor driver
            self.i2c.write_i2c_block_data(
                self.address, self.FREQUENCY, [0x02, 0x02]
            )

        # CSV logging
        self.log_file = None
        self.logger = None

        if log_path:
            path = Path(log_path)
            path.parent.mkdir(parents=True, exist_ok=True)

            new_file = not path.exists() or path.stat().st_size == 0

            self.log_file = open(path, "a", newline="")
            self.logger = csv.writer(self.log_file)

            if new_file:
                self.logger.writerow(
                    ["t_ns", "steps", "deg_per_step"]
                )

            self._log()

    # --------------------------------------------------
    # I2C communication
    # --------------------------------------------------

    def _write(self, command, data):
        if not self.dry_run:
            self.i2c.write_i2c_block_data(
                self.address, command, data
            )

    def _set_power(self, power):
        self._write(self.PWM, [power, power])

    def _set_direction(self, direction):
        self._write(self.DIRECTION, [direction, 0x01])

    # --------------------------------------------------
    # Position and logging
    # --------------------------------------------------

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
        # No physical home switch is configured.
        return True

    def _log(self):
        if self.logger:
            self.logger.writerow([
                now_ns(),
                self.position,
                self.deg_per_step
            ])
            self.log_file.flush()

    # --------------------------------------------------
    # Motor movement
    # --------------------------------------------------

    def _run_steps(self, count, direction, speed):

        if count <= 0:
            return

        sequence = self.FORWARD if direction > 0 else self.BACKWARD

        self._set_power(255)

        max_speed = min(speed, self.cfg.max_speed_deg_s)
        acceleration = self.cfg.accel_deg_s2

        for i in range(count):

            if self._stop.is_set():
                break

            # Trapezoidal acceleration profile
            if acceleration > 0:
                v_acc = math.sqrt(
                    2 * acceleration * (i + 1) * self.deg_per_step
                )
                v_dec = math.sqrt(
                    2 * acceleration * (count - i) * self.deg_per_step
                )
                velocity = min(max_speed, v_acc, v_dec)
            else:
                velocity = max_speed

            # Two I2C direction commands per full motor step.
            delay = max(
                0.004,
                self.deg_per_step / (2 * velocity)
            )

            for phase in sequence[self.phase_index]:
                if self._stop.is_set():
                    break

                self._set_direction(phase)
                time.sleep(delay)

            if self._stop.is_set():
                break

            self.phase_index = (self.phase_index + 1) % 4

            self.position += direction
            self._log()

    def _move_to(self, angle, speed):

        angle = max(
            self.cfg.min_angle_deg,
            min(self.cfg.max_angle_deg, angle)
        )

        target = round(angle / self.deg_per_step)

        delta = target - self.position

        if delta:
            self._run_steps(
                abs(delta),
                1 if delta > 0 else -1,
                speed or self.cfg.max_speed_deg_s
            )

    # --------------------------------------------------
    # Background execution
    # --------------------------------------------------

    def _start(self, function, wait):

        if self.busy:
            raise RuntimeError("Motor is already moving")

        self._stop.clear()
        self._error = None
        self._busy.set()

        self._thread = threading.Thread(
            target=self._worker,
            args=(function,),
            daemon=True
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

    # --------------------------------------------------
    # Public API - compatible with main.py
    # --------------------------------------------------

    def home(self, wait=True):

        def action():
            print(
                "[stepper] No home switch. "
                "Align platform manually before starting."
            )

            self.position = 0
            self.phase_index = 0
            self._log()

        self._start(action, wait)

    def move_to(self, deg, speed_deg_s=None, wait=True):

        self._start(
            lambda: self._move_to(deg, speed_deg_s),
            wait
        )

    def sweep(self, a, b, cycles=1, speed_deg_s=None,
              dwell_s=0.5, wait=False):

        def action():

            for _ in range(cycles):

                for target in (a, b):

                    if self._stop.is_set():
                        return

                    self._move_to(target, speed_deg_s)

                    if self._stop.is_set():
                        return

                    self._log()

                    if self._stop.wait(dwell_s):
                        return

        self._start(action, wait)

    def stop(self):
        self._stop.set()
        self.wait()

    def close(self):

        self.stop()

        if self.i2c:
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
