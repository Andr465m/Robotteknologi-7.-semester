"""Offline tests of the maths (no ROS, no Gazebo):  python3 -m pytest test/"""
import math

import numpy as np

from stereo_attitude.attitude_ekf import (AttitudeEKF, VisionConsistency, VisionDelay, euler_rates,
                                          kinematics_jacobians, mag_model)
from stereo_attitude.disparity_plane import fit_disparity_plane
from stereo_attitude.frames import (euler_to_gz_quat, euler_to_rotmat, flu_to_frd,
                                    gz_quat_to_euler, wrap_angle)

F, B = 320.0, 0.7
M_NED = np.array([21.6, 1.0, 42.9])        # Gazebo's field at the world's lat/lon [uT]
HARD_IRON = np.array([4.0, -3.0, 5.0])     # as in params.yaml [uT]
MOTOR_OFFSET = np.array([0.5, 2.0, -5.0])
GYRO_BIAS = np.array([0.01, -0.008, 0.005])


def synthetic_features(roll, pitch, h, n=300, pixel_noise=0.1, seed=0):
    """Ground points seen by the down-looking stereo pair, eq. 5.45 - 5.49."""
    rng = np.random.default_rng(seed)
    n_body = euler_to_rotmat(roll, pitch, 0.3).T @ [0, 0, 1]     # eq. 5.47
    u = rng.uniform(-320, 320, n)
    v = rng.uniform(-240, 240, n)
    Z = h * F / (n_body[0] * v + n_body[1] * u + n_body[2] * F)  # eq. 5.48
    d = F * B / Z + rng.normal(0, pixel_noise, n)
    return u, v, d


def make_ekf():
    return AttitudeEKF(0.002, 0.0005, np.diag([math.radians(0.3) ** 2] * 2), M_NED, 0.5, 0.1)


def smooth(t, t0, t1):
    s = np.clip((t - t0) / (t1 - t0), 0, 1)
    return s * s * (3 - 2 * s)


def flight(T=150.0, dt=1 / 250, V=15.0):
    """Climb wings level at full throttle, roll into a 15 deg coordinated circle at
    65 % throttle, then a full-throttle climb inside the circle (100 - 110 s)."""
    t = np.arange(0, T, dt)
    phi = math.radians(15) * smooth(t, 20, 25)
    theta = (math.radians(8) * (1 - smooth(t, 18, 22)) + math.radians(2) * smooth(t, 18, 22)
             + math.radians(6) * (smooth(t, 100, 103) - smooth(t, 110, 113)))
    throttle = 1.0 - 0.35 * smooth(t, 20, 22) + 0.35 * (smooth(t, 100, 101) - smooth(t, 110, 111))
    psi_dot = 9.81 * np.tan(phi) / V
    psi = math.radians(30) + np.concatenate([[0], np.cumsum(psi_dot[:-1]) * dt])
    phi_dot, theta_dot = np.gradient(phi, dt), np.gradient(theta, dt)
    # Euler rates -> body rates
    p = phi_dot - psi_dot * np.sin(theta)
    q = theta_dot * np.cos(phi) + psi_dot * np.sin(phi) * np.cos(theta)
    r = -theta_dot * np.sin(phi) + psi_dot * np.cos(phi) * np.cos(theta)
    return t, dt, np.vstack([phi, theta, psi]).T, np.vstack([p, q, r]).T, throttle


def test_frames_round_trip():
    for rpy in [(0.3, -0.2, 1.0), (-0.5, 0.1, -2.5)]:
        assert np.allclose(gz_quat_to_euler(*euler_to_gz_quat(*rpy)), rpy)


def test_level_flight_in_gazebo_frame_is_zero():
    # Gazebo identity orientation = level, nose east -> NED yaw = 90 deg
    roll, pitch, yaw = gz_quat_to_euler(0, 0, 0, 1)
    assert abs(roll) < 1e-9 and abs(pitch) < 1e-9 and abs(yaw - math.pi / 2) < 1e-9


def test_gazebo_magnetometer_matches_field_model():
    # Measured with gz-sim 8.15 (server.config settings), FLU, tesla:
    # identity pose (nose east) and yawed +90 deg in ENU (nose north)
    for gz_field, yaw_ned in [((0.968e-6, 21.614e-6, -42.930e-6), math.pi / 2),
                              ((21.614e-6, -0.968e-6, -42.930e-6), 0.0)]:
        measured = flu_to_frd(*gz_field) * 1e6
        assert np.allclose(measured, euler_to_rotmat(0, 0, yaw_ned).T @ M_NED, atol=0.1)


def test_plane_fit_recovers_attitude():
    for roll, pitch in [(0.0, 0.0), (0.3, 0.05), (-0.25, -0.1)]:
        fit = fit_disparity_plane(*synthetic_features(roll, pitch, 30.0), F, B,
                                  rng=np.random.default_rng(0))
        # 0.1 px disparity noise gives ~0.1 deg std on the angles
        assert abs(fit.roll - roll) < math.radians(0.4)
        assert abs(fit.pitch - pitch) < math.radians(0.4)
        assert abs(fit.height - 30.0) < 0.5


def test_plane_fit_rejects_outliers():
    u, v, d = synthetic_features(0.2, 0.0, 30.0)
    d[:30] += 5.0                                 # 10 % gross mismatches
    fit = fit_disparity_plane(u, v, d, F, B, rng=np.random.default_rng(0))
    assert abs(fit.roll - 0.2) < math.radians(0.4)
    assert fit.n_used <= 270


def stereo_pair(roll, pitch, h, W=640, H=480, seed=0):
    """Left: a low-contrast random texture (as a field from 1 km); right: the same
    shifted by the disparity plane of a flat ground seen at roll/pitch (eq. 5.49)."""
    import cv2
    rng = np.random.default_rng(seed)
    tex = cv2.GaussianBlur(rng.normal(0, 1, (H, W)).astype(np.float32), (0, 0), 2.0)
    left = np.clip(100 + 12 * tex / tex.std(), 0, 255).astype(np.float32)
    n = np.array([-math.sin(pitch), math.sin(roll) * math.cos(pitch), math.cos(roll) * math.cos(pitch)]) * B / h
    u, v = np.meshgrid(np.arange(W) - W / 2, -(np.arange(H) - H / 2))
    d = n[0] * v + n[1] * u + n[2] * F
    map_x = (np.arange(W)[None, :] + d).astype(np.float32)
    map_y = np.repeat(np.arange(H, dtype=np.float32)[:, None], W, axis=1)
    right = cv2.remap(left, map_x, map_y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
    return left.astype(np.uint8), right.astype(np.uint8)


def check_matcher(name, min_matches, tol_deg):
    from stereo_attitude.disparity_plane import make_matcher
    matcher = make_matcher(name)
    for roll, pitch in [(0.0, 0.0), (0.3, 0.1), (-0.2, -0.15)]:
        left, right = stereo_pair(roll, pitch, 30.0)
        col, row, d = matcher.match(left, right)
        assert len(d) > min_matches
        fit = fit_disparity_plane(col - 320, -(row - 240), d, F, B, rng=np.random.default_rng(0))
        assert abs(fit.roll - roll) < math.radians(tol_deg)
        assert abs(fit.pitch - pitch) < math.radians(tol_deg)


def test_sift_matcher_recovers_attitude_on_low_contrast_ground():
    check_matcher('sift', 100, 0.5)


def test_klt_matcher_recovers_attitude_on_low_contrast_ground():
    check_matcher('klt', 200, 0.3)


def test_mag_jacobian_matches_finite_differences():
    x = np.array([0.3, -0.2, 2.0, 0, 0, 0, 1.0, -2.0, 3.0])
    h, H = mag_model(x, M_NED)
    for i in [0, 1, 2, 6, 7, 8]:
        dx = np.zeros(9)
        dx[i] = 1e-6
        assert np.allclose((mag_model(x + dx, M_NED)[0] - h) / 1e-6, H[:, i], atol=1e-4)


def test_kinematics_jacobians_match_finite_differences():
    x = np.array([0.3, -0.2, 2.0, 0.01, -0.02, 0.005, 1.0, -2.0, 3.0])
    gyro = np.array([0.1, 0.05, -0.2])

    def x_dot(x, u):
        return np.r_[euler_rates(x[0], x[1], *(u - x[3:6])), np.zeros(6)]

    A, Bu = kinematics_jacobians(x, gyro)
    for i in range(9):
        dx = np.zeros(9)
        dx[i] = 1e-7
        assert np.allclose((x_dot(x + dx, gyro) - x_dot(x, gyro)) / 1e-7, A[:, i], atol=1e-5)
    for i in range(3):
        du = np.zeros(3)
        du[i] = 1e-7
        assert np.allclose((x_dot(x, gyro + du) - x_dot(x, gyro)) / 1e-7, Bu[:, i], atol=1e-5)


def test_initial_yaw_from_magnetometer():
    roll, pitch, yaw = math.radians(10), math.radians(-5), math.radians(-120)
    y = euler_to_rotmat(roll, pitch, yaw).T @ M_NED + HARD_IRON
    ekf = make_ekf()
    ekf.initialize(roll, pitch, y, HARD_IRON, 1.0)       # b_m known -> exact yaw
    assert abs(wrap_angle(ekf.x[2] - yaw)) < 1e-9
    ekf.initialize(roll, pitch, y, np.zeros(3), 8.0)     # b_m unknown -> covered by P
    assert abs(wrap_angle(ekf.x[2] - yaw)) < 3 * ekf.attitude_std[2]


def test_straight_flight_keeps_yaw_honest():
    """Without turns, yaw and b_m cannot be separated: the filter must say so
    (large yaw std, error inside it), also after a vision re-initialisation."""
    rng = np.random.default_rng(0)

    def mag():
        return euler_to_rotmat(0, 0, math.pi / 2).T @ M_NED + HARD_IRON + rng.normal(0, 0.3, 3)

    ekf = make_ekf()
    ekf.initialize(*rng.normal(0, math.radians(0.3), 2), mag(), np.zeros(3), 8.0)
    for k in range(1, 250 * 20):
        ekf.predict(rng.normal(0, 3e-4, 3), 1 / 250)
        if k % 17 == 0:
            ekf.update_vision(rng.normal(0, math.radians(0.3), 2))
        if k % 25 == 0:
            ekf.update_mag(mag())
        if k == 250 * 10:
            ekf.reset_tilt(0.0, 0.0)
    assert ekf.attitude_std[2] > math.radians(5)
    assert abs(wrap_angle(ekf.x[2] - math.pi / 2)) < 3 * ekf.attitude_std[2]


def test_ekf_estimates_yaw_and_both_biases():
    """GNSS-free flight with a biased gyro and an iron offset that steps with the
    throttle: vision + magnetometer find the attitude, the gyro bias and b_m."""
    rng = np.random.default_rng(1)
    t, dt, att, rates, throttle = flight()

    def mag_bias(k):
        return HARD_IRON + MOTOR_OFFSET * throttle[k] ** 2

    def mag(k):
        return euler_to_rotmat(*att[k]).T @ M_NED + mag_bias(k) + rng.normal(0, 0.3, 3)

    ekf = make_ekf()
    ekf.initialize(*(att[0, :2] + rng.normal(0, math.radians(0.3), 2)), mag(0), np.zeros(3), 8.0)
    yaw_err, yaw_std, bm_err = [], [], []
    for k in range(1, len(t)):
        ekf.predict(rates[k] + GYRO_BIAS + rng.normal(0, 3.4e-4, 3), dt)
        if k % 17 == 0:                                  # ~15 Hz vision
            ekf.update_vision(att[k, :2] + rng.normal(0, math.radians(0.3), 2))
        if k % 25 == 0:                                  # 10 Hz magnetometer
            ekf.update_mag(mag(k))
        yaw_err.append(wrap_angle(ekf.x[2] - att[k, 2]))
        yaw_std.append(ekf.attitude_std[2])
        bm_err.append(np.linalg.norm(ekf.mag_bias - mag_bias(k)))
    yaw_err, yaw_std, bm_err = map(np.array, (yaw_err, yaw_std, bm_err))

    circling = t[1:] > 40                                # after the first turns
    assert np.sqrt(np.mean(yaw_err[circling] ** 2)) < math.radians(0.6)
    assert np.mean(np.abs(yaw_err) < 3 * yaw_std) > 0.97  # consistent, incl. throttle steps
    assert np.mean(bm_err[t[1:] > 120]) < 0.5            # b_m tracked [uT]
    assert np.all(np.abs(ekf.x[:2] - att[-1, :2]) < math.radians(0.5))
    assert np.all(np.abs(ekf.bias - GYRO_BIAS) < 0.002)   # all three gyro biases [rad/s]


def test_gyro_bias_step_does_not_lock_out_the_vision():
    """A sudden gyro bias step during a short vision gap: without the bias-jump
    handling the NIS gate rejects every following (correct) vision update."""
    def fly(vision_max_rejects):
        rng = np.random.default_rng(3)
        t, dt, att, rates, _ = flight(T=100.0)
        ekf = AttitudeEKF(0.002, 0.0005, np.diag([math.radians(0.2) ** 2] * 2), M_NED, 0.5, 0.1,
                          vision_max_rejects=vision_max_rejects)
        mag = lambda k: euler_to_rotmat(*att[k]).T @ M_NED + HARD_IRON + rng.normal(0, 0.3, 3)  # noqa: E731
        ekf.initialize(*att[0, :2], mag(0), HARD_IRON, 1.0)
        bias, rejects = np.radians([2.0, -1.6, 1.0]), 0
        for k in range(1, len(t)):
            ekf.predict(rates[k] + (bias if t[k] > 50 else 0) + rng.normal(0, 3.4e-4, 3), dt)
            if k % 17 == 0 and not 50 < t[k] < 51.5:            # 1.5 s without vision at the step
                ok, _ = ekf.update_vision(att[k, :2] + rng.normal(0, math.radians(0.15), 2))
                rejects += not ok
            if k % 25 == 0:
                ekf.update_mag(mag(k))
        return rejects, np.degrees(np.linalg.norm(ekf.bias - bias))

    rejects, bias_err = fly(5)
    assert rejects <= 10 and bias_err < 0.1
    assert fly(10 ** 9)[0] > 50                                 # locked out without it


def test_vision_delay_brings_the_measurement_to_now():
    """Rolling at 50 deg/s: a 60 ms old roll measurement is 3 deg behind; after the
    extrapolation it matches the current attitude."""
    delay, dt, rate = VisionDelay(), 1 / 250, math.radians(50)
    t = np.arange(0, 1, dt)
    for ti in t:
        delay.add(ti, (rate, 0.0), dt)
    t_image = t[-1] - 0.06
    roll_then, roll_now = rate * (t_image + dt), rate * (t[-1] + dt)
    y = delay.compensate([roll_then, 0.0], t_image)
    assert abs(y[0] - roll_now) < math.radians(0.3)
    assert np.allclose(delay.compensate([0.1, 0.2], t[-1] + 1.0), [0.1, 0.2])   # outside: unchanged


def feed_consistency(frames, rate_deg=(0.0, -1.0), dt=1 / 250, lag=0.15):
    """Constant body pitch-down rate; frames = [(t_image, [roll, pitch] or None for the
    truth)]. Returns the consistency flag of every frame."""
    check, rate, t, out = VisionConsistency(), np.radians(rate_deg), 0.0, []
    for t_image, y in frames:
        while t < t_image + lag:                        # gyro up to when the frame arrives
            t += dt
            check.add_gyro(t, [rate[0], rate[1], 0.0], dt)
        truth = np.radians([0.0, 14.0]) + rate * t_image
        out.append(check.add_frame(t_image, truth if y is None else np.radians(y)))
    return out


def test_vision_consistency_skips_a_bad_first_frame():
    """The stereo_field flight: the first fix after take-off was 18 deg off in pitch.
    It never starts the filter; three good frames in a row do."""
    frames = [(0.0, [-0.3, -4.5])] + [(0.1 * k, None) for k in range(1, 5)]
    assert feed_consistency(frames) == [False, False, False, True, True]


def test_vision_consistency_outlier_and_gap_break_the_run():
    good = [(0.2 * k, None) for k in range(4)]
    out = feed_consistency(good + [(0.8, [30.0, 9.0])] + [(0.2 * k, None) for k in range(5, 8)])
    assert out == [False, False, True, True, False, False, False, True]
    out = feed_consistency(good + [(3.0, None), (3.2, None), (3.4, None)])   # 2.4 s gap
    assert out == [False, False, True, True, False, False, True]


def test_reset_tilt_widens_the_gyro_bias_uncertainty():
    ekf = AttitudeEKF(0.002, 0.0005, np.diag([math.radians(0.3) ** 2] * 2), M_NED, 0.5, 0.1,
                      sigma_bias_jump=math.radians(0.6))
    ekf.initialize(0.1, 0.05, M_NED, np.zeros(3), 1.0)
    before = np.diag(ekf.P)[3:6].copy()
    ekf.reset_tilt(0.2, 0.0)
    assert np.allclose(np.diag(ekf.P)[3:6], before + math.radians(0.6) ** 2)
