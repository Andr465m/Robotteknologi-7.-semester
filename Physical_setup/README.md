# Physical setup

Raspberry Pi 5 with two Camera Module 3s on a platform turned by a stepper motor. The visual roll and pitch are compared with the angle of the motor.

## Install

On the Pi:

```bash
sudo apt install -y python3-picamera2 python3-opencv python3-lgpio python3-matplotlib
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
pip install smbus2
```

On a PC (analysis only): `pip install -r requirements.txt`

## Wiring

| Grove I2C Motor Driver | Raspberry Pi |
|---|---|
| SDA | GPIO 2 (pin 3) |
| SCL | GPIO 3 (pin 5) |
| GND | GND (pin 6) |
| VCC | 3.3 V |

`i2cdetect -y 1` must show `0f`.

## Use

```bash
python camera.py                                                # test the cameras
python test_stepper.py                                          # test the motor
python calibrate.py capture --cols 9 --rows 6                   # checkerboard pairs
python calibrate.py compute --cols 9 --rows 6 --square 0.025
python main.py --sweep 20 --cycles 2 --dwell 1                  # record a run
python analyze.py data/<run> --plot
```

- Set the platform to 0° by hand before a run: there is no home switch, and skipped steps are not detected.
- The top of the images must point forward.
- Recalibrate when a camera, the focus or the resolution changes.

Settings: `config.py`.
