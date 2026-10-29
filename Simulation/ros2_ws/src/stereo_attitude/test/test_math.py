"""Offline tests of the maths (no ROS, no Gazebo):  python3 -m pytest test/"""
import math

import numpy as np

from stereo_attitude.attitude_ekf import AttitudeEKF, euler_rates
from stereo_attitude.disparity_plane import fit_disparity_plane
from stereo_attitude.frames import (euler_to_gz_quat, euler_to_rotmat,
                                    gz_quat_to_euler)

F, B = 320.0, 0.7


def synthetic_features(roll, pitch, h, n=300, pixel_noise=0.1, seed=0):
    """Ground points seen by the down-looking stereo pair, eq. 5.45 - 5.48."""
    rng = np.random.default_rng(seed)
    n_body = euler_to_rotmat(roll, pitch, 0.3).T @ [0, 0, 1]     # eq. 5.46
    u = rng.uniform(-320, 320, n)
    v = rng.uniform(-240, 240, n)
    Z = h * F / (n_body[0] * v + n_body[1] * u + n_body[2] * F)  # eq. 5.47
    d = F * B / Z + rng.normal(0, pixel_noise, n)
    return u, v, d


def test_frames_round_trip():
    for rpy in [(0.3, -0.2, 1.0), (-0.5, 0.1, -2.5)]:
        assert np.allclose(gz_quat_to_euler(*euler_to_gz_quat(*rpy)), rpy)


def test_level_flight_in_gazebo_frame_is_zero():
    # Gazebo identity orientation = level, nose east -> NED yaw = 90 deg
    roll, pitch, yaw = gz_quat_to_euler(0, 0, 0, 1)
    assert abs(roll) < 1e-9 and abs(pitch) < 1e-9 and abs(yaw - math.pi / 2) < 1e-9


def test_plane_fit_recovers_attitude():
    for roll, pitch in [(0.0, 0.0), (0.3, 0.05), (-0.25, -0.1)]:
        fit = fit_disparity_plane(*synthetic_features(roll, pitch, 30.0), F, B)
        # 0.1 px disparity noise gives ~0.1 deg std on the angles
        assert abs(fit.roll - roll) < math.radians(0.4)
        assert abs(fit.pitch - pitch) < math.radians(0.4)
        assert abs(fit.height - 30.0) < 0.5


def test_plane_fit_rejects_outliers():
    u, v, d = synthetic_features(0.2, 0.0, 30.0)
    d[:30] += 5.0                                 # 10 % gross mismatches
    fit = fit_disparity_plane(u, v, d, F, B)
    assert abs(fit.roll - 0.2) < math.radians(0.4)
    assert fit.n_used <= 270


def test_ekf_estimates_gyro_bias():
    """Steady turn at 15 deg roll with a biased gyro; vision corrects it."""
    rng = np.random.default_rng(1)
    dt, roll, pitch = 1 / 250, math.radians(15), math.radians(2)
    true_bias = np.array([0.01, -0.008, 0.005])
    yaw_rate = 9.81 * math.tan(roll) / 15.0      # coordinated turn at 15 m/s
    # body rates that keep roll and pitch constant while turning
    omega = np.array([-math.sin(pitch), math.sin(roll) * math.cos(pitch),
                      math.cos(roll) * math.cos(pitch)]) * yaw_rate
    assert np.allclose(euler_rates(roll, pitch, *omega), 0, atol=1e-12)

    ekf = AttitudeEKF(0.002, 0.0005, np.diag([math.radians(0.3) ** 2] * 2))
    ekf.initialize(roll, pitch)
    for k in range(250 * 120):                   # 2 minutes
        ekf.predict(omega + true_bias + rng.normal(0, 3e-4, 3), dt)
        if k % 17 == 0:                          # ~15 Hz vision
            ekf.update([roll + rng.normal(0, math.radians(0.3)),
                        pitch + rng.normal(0, math.radians(0.3))])
    assert abs(ekf.x[0] - roll) < math.radians(0.5)
    assert abs(ekf.x[1] - pitch) < math.radians(0.5)
    assert abs(ekf.bias[0] - true_bias[0]) < 0.002   # bp observable directly
