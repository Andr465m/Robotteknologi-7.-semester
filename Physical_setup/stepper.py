"""Simple stepper control for the Seeed Grove I2C Motor Driver.

Uses the same eight-pattern sequence as:
    Motor.StepperRun(steps, 1, 0)

The Grove board generates the motor coil signals. The Raspberry Pi sends
I2C direction commands; it does not drive the motor coils directly.
"""

import csv
import errno
import threading
import time
from pathlib import Path

from smbus2 import SMBus, i2c_msg

from config import CONFIG
from timebase import now_ns


class Stepper:
    PWM = 0x82
    FREQUENCY = 0x84
    DIRECTION = 0xAA
    NOTHING = 0x01

    # Exact compatible-mode patterns used by the Seeed Arduino library.
    FORWARD = (0x1, 0x5, 0x4, 0x6, 0x2, 0xA, 0x8, 0x9)
    BACKWARD = (0x8, 0xA, 0x2, 0x6, 0x4, 0x5, 0x1, 0x9)

    # This is the timing used by the working Arduino-compatible test.
    PHASE_DELAY_S = 0.006

    def __init__(self, cfg=CONFIG.stepper, log_path=None, dry_run=False):
        self.cfg = cfg
        self.address = cfg.i2c_address
        self.dry_run = dry_run
        self.bus = None

        # Position is stored in fine motor steps (1.8 degrees each).
        self.position = 0

        self._stop = threading.Event()
        self._busy = threading.Event()
        self._thread = None
        self._error = None

        self.log_file = None
        self.logger = None

        if not dry_run:
            self.bus = SMBus(cfg.i2c_bus)
            time.sleep(0.01)
            self._write(self.FREQUENCY, [0x02, 0x02])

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
        if self.dry_run:
            return

        # Raw I2C write: command byte followed by payload (no SMBus length byte).
        # The Grove controller can occasionally NACK a transaction. Retry the
        # same register write, as the original implementation did.
        for attempt in range(3):
            try:
                message = i2c_msg.write(self.address, [command, *data])
                self.bus.i2c_rdwr(message)
                return
            except OSError as error:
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
        # No physical home switch: home() defines the current position as zero.
        return True

    def _log(self):
        if self.logger:
            self.logger.writerow([now_ns(), self.position, self.deg_per_step])
            self.log_file.flush()

    def _run_compatible(self, counts, direction):
        """Run Arduino StepperRun-compatible counts (eight patterns per count)."""
        if counts <= 0:
            return

        patterns = self.FORWARD if direction > 0 else self.BACKWARD
        self._set_power(255)
        # Log the standstill position just before moving. Otherwise the interpolated
        # ground truth would ramp slowly through the whole pause before this move.
        self._log()

        for _ in range(counts):
            for pattern in patterns:
                if self._stop.is_set():
                    return
                self._set_direction(pattern)
                time.sleep(self.PHASE_DELAY_S)

            # One compatible count corresponds to four 1.8-degree steps.
            self.position += direction * 4
            self._log()

    def _move_to(self, angle, speed_deg_s=None):
        """Move to the nearest position supported by compatible mode.

        speed_deg_s is accepted for compatibility with main.py, but deliberately
        does not alter the 4 ms pattern timing. Changing it caused the slow,
        uneven stepping that was absent in the standalone Arduino-compatible test.
        """
        angle = max(self.cfg.min_angle_deg, min(self.cfg.max_angle_deg, angle))

        # One count = 4 motor steps = 7.2 deg at the motor (divided by gear_ratio at the platform).
        steps_per_count = 4
        count_angle = steps_per_count * self.deg_per_step
        target = round(angle / count_angle) * steps_per_count
        delta = target - self.position

        if delta:
            direction = 1 if delta > 0 else -1
            self._run_compatible(abs(delta) // steps_per_count, direction)

    def _worker(self, function):
        try:
            function()
        except Exception as exc:
            self._error = exc
        finally:
            self._busy.clear()

    def _start(self, function, wait=True):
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
            print("[stepper] Setting current physical position to zero.")
            self.position = 0
            self._log()

        self._start(action, wait)

    def run_compatible(self, steps, wait=True):
        """Equivalent to Motor.StepperRun(steps, 1, 0)."""
        steps = max(-1024, min(1024, int(steps)))
        direction = 1 if steps >= 0 else -1
        self._start(
            lambda: self._run_compatible(abs(steps), direction), wait
        )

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

        if self.bus is not None:
            self._set_direction(0)
            self._set_power(0)
            self.bus.close()
            self.bus = None

        if self.log_file:
            self.log_file.close()
            self.log_file = None

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()