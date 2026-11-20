import time
from stepper import Stepper

print("1. Starting test", flush=True)

with Stepper() as motor:
    print("2. Grove driver initialized", flush=True)

    print("3. Moving forward", flush=True)
    motor.run_compatible(10, wait=True)
    print("4. Forward complete", flush=True)

    time.sleep(1)

    print("5. Moving backwards", flush=True)
    motor.run_compatible(-10, wait=True)
    print("6. Backwards complete", flush=True)

print("7. Test finished", flush=True)