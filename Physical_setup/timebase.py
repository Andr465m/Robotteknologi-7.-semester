"""Clock shared with libcamera's SensorTimestamp, so the images and the stepper log match."""
import time

try:
    _CLOCK = time.CLOCK_BOOTTIME          # Linux
except AttributeError:                    # Windows/macOS (offline analysis only)
    _CLOCK = None


def now_ns() -> int:
    """Current time in ns on the same clock as libcamera's SensorTimestamp."""
    if _CLOCK is not None:
        return time.clock_gettime_ns(_CLOCK)
    return time.monotonic_ns()


def busy_wait_until(t_ns: int) -> None:
    """Precise wait: sleep most of the way, then spin. Used for step pulses."""
    while True:
        remaining = t_ns - now_ns()
        if remaining <= 0:
            return
        if remaining > 2_000_000:          # > 2 ms: let the OS sleep
            time.sleep((remaining - 1_000_000) / 1e9)


if __name__ == "__main__":
    a = now_ns()
    print(f"BOOTTIME now: {a} ns ({a / 1e9:.3f} s since boot)")
    print(f"MONOTONIC   : {time.monotonic_ns()} ns")
