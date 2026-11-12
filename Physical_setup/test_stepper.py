
from stepper import Stepper
import time

with Stepper(log_path="test_stepper.csv") as motor:

    motor.home()

    print("Starting movement")

    motor.move_to(10)

    print("Current angle:", motor.angle_deg)

    time.sleep(1)

    motor.move_to(-10)

    print("Current angle:", motor.angle_deg)

    motor.move_to(0)

    print("Finished:", motor.angle_deg)
