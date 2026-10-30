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
from __future__ import annotations

import csv
import math
import multiprocessing as mp
import os
import time
from array import array
from pathlib import Path

from config import CONFIG, StepperConfig
from timebase import now_ns, busy_wait_until


# ==========================================================================
# GPIO backends
# ==========================================================================
class _DryRunGpio:
    """Simulated GPIO - prints nothing, just lets the timing code run."""
    def __init__(self, cfg: StepperConfig):
        self.cfg = cfg
        self._switch_after_steps = None
    def write(self, pin: int, level: int) -> None: pass
    def read_switch(self) -> bool: return False
    def close(self) -> None: pass


class _LgpioGpio:
    """Real GPIO on the Raspberry Pi 5 via lgpio (RPi.GPIO does NOT work on Pi 5)."""
    def __init__(self, cfg: StepperConfig):
        import lgpio
        self.lg = lgpio
        self.cfg = cfg
        self.h = lgpio.gpiochip_open(self._find_chip())
        for pin in (cfg.step_pin, cfg.dir_pin):
            lgpio.gpio_claim_output(self.h, pin, 0)
        if cfg.enable_pin is not None:
            # start DISABLED
            lgpio.gpio_claim_output(self.h, cfg.enable_pin, 1 if cfg.enable_active_low else 0)
        if cfg.home_switch_pin is not None:
            lgpio.gpio_claim_input(self.h, cfg.home_switch_pin, lgpio.SET_PULL_UP)

    def _find_chip(self) -> int:
        if self.cfg.gpiochip is not None:
            return self.cfg.gpiochip
        # Pi 5 header GPIOs live on the RP1 chip: gpiochip0 on new kernels, gpiochip4 on old.
        for chip in (0, 4):
            try:
                h = self.lg.gpiochip_open(chip)
                info = str(self.lg.gpio_get_chip_info(h))
                self.lg.gpiochip_close(h)
                if "rp1" in info.lower():
                    return chip
            except Exception:
                continue
        return 0

    def write(self, pin: int, level: int) -> None:
        self.lg.gpio_write(self.h, pin, level)

    def read_switch(self) -> bool:
        level = self.lg.gpio_read(self.h, self.cfg.home_switch_pin)
        return (level == 0) if self.cfg.home_switch_active_low else (level == 1)

    def close(self) -> None:
        try:
            if self.cfg.enable_pin is not None:
                self.write(self.cfg.enable_pin, 1 if self.cfg.enable_active_low else 0)
            self.lg.gpiochip_close(self.h)
        except Exception:
            pass


def _make_gpio(cfg: StepperConfig, dry_run: bool):
    if dry_run:
        return _DryRunGpio(cfg)
    try:
        return _LgpioGpio(cfg)
    except ImportError:
        print("[stepper] lgpio not available -> DRY RUN (no motor movement)")
        return _DryRunGpio(cfg)


# ==========================================================================
# Motion profile
# ==========================================================================
def step_intervals_ns(n_steps: int, max_steps_s: float, accel_steps_s2: float):
    """Yield the time (ns) to wait before each step of a trapezoidal move."""
    for i in range(n_steps):
        v_acc = math.sqrt(2.0 * accel_steps_s2 * (i + 1))
        v_dec = math.sqrt(2.0 * accel_steps_s2 * (n_steps - i))
        v = min(max_steps_s, v_acc, v_dec)
        yield int(1e9 / v)


# ==========================================================================
# Worker process
# ==========================================================================
class _Worker:
    def __init__(self, cfg, dry_run, cmd_q, position, busy, stop_evt, homed, log_path):
        self.cfg = cfg
        self.gpio = _make_gpio(cfg, dry_run)
        self.cmd_q = cmd_q
        self.position = position          # mp.Value('q'): current step count
        self.busy = busy                  # mp.Event
        self.stop_evt = stop_evt          # mp.Event: abort current move
        self.homed = homed                # mp.Event
        self.log_path = Path(log_path) if log_path else None
        self.log_t = array("q")
        self.log_p = array("q")
        self.enabled = False

    # ---- helpers ---------------------------------------------------------
    def _deg_to_steps(self, deg: float) -> int:
        return int(round(deg / self.cfg.deg_per_step))

    def _log(self) -> None:
        self.log_t.append(now_ns())
        self.log_p.append(self.position.value)

    def _flush_log(self) -> None:
        if not self.log_path or not self.log_t:
            return
        new = not self.log_path.exists()
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        with open(self.log_path, "a", newline="") as f:
            w = csv.writer(f)
            if new:
                w.writerow(["t_ns", "steps", "deg_per_step"])
            for t, p in zip(self.log_t, self.log_p):
                w.writerow([t, p, self.cfg.deg_per_step])
        self.log_t = array("q")
        self.log_p = array("q")

    def _enable(self, on: bool) -> None:
        c = self.cfg
        if c.enable_pin is None or on == self.enabled:
            return
        level = (0 if on else 1) if c.enable_active_low else (1 if on else 0)
        self.gpio.write(c.enable_pin, level)
        self.enabled = on
        if on:
            time.sleep(0.01)              # let the driver wake up

    def _run_steps(self, n: int, direction: int, speed_deg_s: float,
                   stop_on_switch: bool = False) -> bool:
        """Execute n steps (+1/-1 direction). Returns False if aborted."""
        c = self.cfg
        if n <= 0:
            return True
        self._enable(True)
        dir_level = 1 if (direction > 0) != c.invert_direction else 0
        self.gpio.write(c.dir_pin, dir_level)
        time.sleep(0.0001)                # DIR setup time

        max_sps = speed_deg_s / c.deg_per_step
        acc_sps2 = c.accel_deg_s2 / c.deg_per_step
        pulse_ns = int(c.min_pulse_us * 1000)

        self._log()                       # start of move (position held until now)
        t_next = now_ns()
        for dt in step_intervals_ns(n, max_sps, acc_sps2):
            if self.stop_evt.is_set():
                self._log()
                return False
            if stop_on_switch and self.gpio.read_switch():
                self._log()
                return False
            t_next += dt
            busy_wait_until(t_next)
            self.gpio.write(c.step_pin, 1)
            busy_wait_until(now_ns() + pulse_ns)
            self.gpio.write(c.step_pin, 0)
            self.position.value += direction
            self._log()
        return True

    # ---- commands -------------------------------------------------------
    def move_to(self, deg: float, speed: float | None = None) -> None:
        c = self.cfg
        deg = max(c.min_angle_deg, min(c.max_angle_deg, deg))
        target = self._deg_to_steps(deg)
        delta = target - self.position.value
        self._run_steps(abs(delta), 1 if delta > 0 else -1, speed or c.max_speed_deg_s)

    def home(self) -> None:
        c = self.cfg
        if c.home_switch_pin is None or isinstance(self.gpio, _DryRunGpio):
            print("[stepper] No home switch: current position is defined as 0 deg. "
                  "Align the platform manually before starting!")
            self.position.value = self._deg_to_steps(0.0)
        else:
            # drive towards the switch (negative direction) until it triggers
            max_steps = int(c.steps_per_platform_rev)   # never more than one rev
            self._run_steps(max_steps, -1, c.home_speed_deg_s, stop_on_switch=True)
            if not self.gpio.read_switch():
                raise RuntimeError("Homing failed: switch never triggered")
            self.position.value = self._deg_to_steps(c.home_offset_deg)
            self.move_to(0.0, c.home_speed_deg_s)
        self._log()
        self.homed.set()

    def sweep(self, a: float, b: float, cycles: int, speed: float | None,
              dwell_s: float) -> None:
        for _ in range(cycles):
            for target in (a, b):
                if self.stop_evt.is_set():
                    return
                self.move_to(target, speed)
                self._log()
                time.sleep(dwell_s)
                self._log()

    def run(self) -> None:
        try:                               # keep the motor process on its own core
            os.sched_setaffinity(0, {3})
        except Exception:
            pass
        try:
            while True:
                cmd, *args = self.cmd_q.get()
                if cmd == "quit":
                    break
                self.stop_evt.clear()
                self.busy.set()
                try:
                    if cmd == "home":
                        self.home()
                    elif cmd == "move_to":
                        self.move_to(*args)
                    elif cmd == "sweep":
                        self.sweep(*args)
                    elif cmd == "disable":
                        self._enable(False)
                finally:
                    self._log()
                    self._flush_log()
                    self.busy.clear()
        finally:
            self._flush_log()
            self._enable(False)
            self.gpio.close()


def _worker_main(*args) -> None:
    import signal
    signal.signal(signal.SIGINT, signal.SIG_IGN)   # Ctrl+C is handled by the main process
    _Worker(*args).run()


# ==========================================================================
# Public API (used from the main process)
# ==========================================================================
class Stepper:
    def __init__(self, cfg: StepperConfig = CONFIG.stepper, log_path=None,
                 dry_run: bool = False):
        self.cfg = cfg
        ctx = mp.get_context("spawn")
        self._cmd_q = ctx.Queue()
        self._position = ctx.Value("q", 0)
        self._busy = ctx.Event()
        self._stop = ctx.Event()
        self._homed = ctx.Event()
        self._proc = ctx.Process(
            target=_worker_main, daemon=True,
            args=(cfg, dry_run, self._cmd_q, self._position, self._busy,
                  self._stop, self._homed, str(log_path) if log_path else None))
        self._proc.start()

    # -- state --
    @property
    def steps(self) -> int:
        return self._position.value

    @property
    def angle_deg(self) -> float:
        """Commanded platform angle right now (approximate - use the log for ground truth)."""
        return self._position.value * self.cfg.deg_per_step

    @property
    def busy(self) -> bool:
        return self._busy.is_set()

    @property
    def homed(self) -> bool:
        return self._homed.is_set()

    # -- commands --
    def _send(self, *cmd, wait: bool) -> None:
        self._busy.set()                   # mark busy immediately, worker clears it
        self._cmd_q.put(cmd)
        if wait:
            self.wait()

    def wait(self, timeout: float | None = None) -> bool:
        t0 = time.monotonic()
        while self._busy.is_set():
            if not self._proc.is_alive():
                raise RuntimeError("Stepper process died - check the error above")
            if timeout is not None and time.monotonic() - t0 > timeout:
                return False
            time.sleep(0.005)
        return True

    def home(self, wait: bool = True) -> None:
        self._send("home", wait=wait)

    def move_to(self, deg: float, speed_deg_s: float | None = None, wait: bool = True) -> None:
        self._send("move_to", deg, speed_deg_s, wait=wait)

    def sweep(self, a: float, b: float, cycles: int = 1, speed_deg_s: float | None = None,
              dwell_s: float = 0.5, wait: bool = False) -> None:
        """Move a -> b -> a ... `cycles` times. Non-blocking by default."""
        self._send("sweep", a, b, cycles, speed_deg_s, dwell_s, wait=wait)

    def stop(self) -> None:
        """Abort the current move (decelerates abruptly - fine at low speed)."""
        self._stop.set()

    def disable(self) -> None:
        self._send("disable", wait=True)

    def close(self) -> None:
        self.stop()
        self.wait(timeout=5)
        self._cmd_q.put(("quit",))
        self._proc.join(timeout=5)
        if self._proc.is_alive():
            self._proc.terminate()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


if __name__ == "__main__":
    # Quick hardware test:  python stepper.py [--dry-run]
    import argparse
    p = argparse.ArgumentParser(description="Stepper test: home, then sweep")
    p.add_argument("--dry-run", action="store_true")
    p.add_argument("--angle", type=float, default=20.0)
    p.add_argument("--cycles", type=int, default=2)
    a = p.parse_args()
    with Stepper(log_path="data/stepper_test.csv", dry_run=a.dry_run) as m:
        m.home()
        m.sweep(-a.angle, a.angle, cycles=a.cycles)
        while m.busy:
            print(f"\r{m.angle_deg:7.2f} deg", end="", flush=True)
            time.sleep(0.1)
        m.move_to(0)
        print(f"\nDone at {m.angle_deg:.2f} deg. Log: data/stepper_test.csv")
