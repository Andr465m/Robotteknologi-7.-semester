"""EKF for the full attitude, the gyro bias and the magnetometer bias.

State       x = [phi, theta, psi, bp, bq, br, bmx, bmy, bmz]
                attitude (ZYX Euler, FRD body -> NED) [rad], gyro bias [rad/s],
                magnetometer bias (hard iron + motor field) in body axes [uT]
Input       u = [pm, qm, rm]       measured body rates (FRD) [rad/s]
Measurements
  vision    y = [phi_vis, theta_vis]        disparity-plane fit
  mag       y = R^T m_N + b_m + noise       3-D field (FRD) [uT], m_N = Earth field in NED

The gyro, the camera and the magnetometer are the only inputs (no GNSS, no
accelerometer). b_m is observable once the attitude changes (turns): R^T m_N
rotates with the aircraft, b_m does not. No ROS in here.
"""
import bisect
from collections import deque

import numpy as np

from .frames import euler_to_rotmat, wrap_angle

CHI2_2DOF_99 = 9.21    # 99 % gate for a 2-d innovation (vision)
CHI2_3DOF_99 = 11.34   # 99 % gate for a 3-d innovation (magnetometer)
N = 9                  # state size

# Result of a magnetometer update
ACCEPTED, REJECTED, DISTURBED = 'accepted', 'rejected', 'disturbed'


def euler_rates(phi, theta, p, q, r):
    """ZYX Euler-angle kinematics: body rates -> (phi_dot, theta_dot, psi_dot)."""
    s = q * np.sin(phi) + r * np.cos(phi)
    phi_dot = p + s * np.tan(theta)
    theta_dot = q * np.cos(phi) - r * np.sin(phi)
    psi_dot = s / np.cos(theta)
    return phi_dot, theta_dot, psi_dot


def kinematics_jacobians(x, gyro):
    """Linearised kinematics at state x and gyro sample: A = d(x_dot)/dx (9 x 9,
    eq. 5.57 extended with yaw and b_m) and B_u = d(x_dot)/du (9 x 3, gyro noise)."""
    phi, theta = x[0], x[1]
    p, q, r = np.asarray(gyro) - x[3:6]
    sp, cp, ct, st, tt = np.sin(phi), np.cos(phi), np.cos(theta), np.sin(theta), np.tan(theta)
    s = q * sp + r * cp
    c = q * cp - r * sp
    A = np.zeros((N, N))
    A[0, :6] = [c * tt, s / ct ** 2, 0, -1, -sp * tt, -cp * tt]
    A[1, :6] = [-s, 0, 0, 0, -cp, sp]
    A[2, :6] = [c / ct, s * st / ct ** 2, 0, 0, -sp / ct, -cp / ct]
    Bu = np.zeros((N, 3))
    Bu[0] = [1, sp * tt, cp * tt]
    Bu[1] = [0, cp, -sp]
    Bu[2] = [0, sp / ct, cp / ct]
    return A, Bu


def mag_model(x, m_ned):
    """Predicted field h = R^T m_N + b_m and its Jacobian H (3 x 9)."""
    phi, theta, psi = x[:3]
    c, s = np.cos, np.sin
    Rx = np.array([[1, 0, 0], [0, c(phi), -s(phi)], [0, s(phi), c(phi)]])
    Ry = np.array([[c(theta), 0, s(theta)], [0, 1, 0], [-s(theta), 0, c(theta)]])
    Rz = np.array([[c(psi), -s(psi), 0], [s(psi), c(psi), 0], [0, 0, 1]])
    e = np.eye(3)
    m_body = Rx.T @ Ry.T @ Rz.T @ m_ned
    H = np.zeros((3, N))
    H[:, 0] = np.cross(m_body, e[0])                                # d/dphi
    H[:, 1] = Rx.T @ np.cross(Ry.T @ Rz.T @ m_ned, e[1])            # d/dtheta
    H[:, 2] = Rx.T @ Ry.T @ np.cross(Rz.T @ m_ned, e[2])            # d/dpsi
    H[:, 6:9] = np.eye(3)                                           # d/db_m
    return m_body + x[6:9], H


def tilt_heading(m, phi, theta, declination):
    """Heading from a (bias-free) body field m, levelled with roll and pitch."""
    mhx = (np.cos(theta) * m[0] + np.sin(theta) * np.sin(phi) * m[1]
           + np.sin(theta) * np.cos(phi) * m[2])
    mhy = np.cos(phi) * m[1] - np.sin(phi) * m[2]
    return np.arctan2(-mhy, mhx) + declination


class VisionDelay:
    """Measurement extrapolation for the delay of the vision measurement.

    An image is processed tens of ms after it was taken, while the EKF has been
    propagated with the gyro up to now. Comparing the old measurement with the
    current attitude turns every fast roll into an apparent error (60 ms at 50 deg/s
    = 3 deg) that the NIS gate rejects. The attitude change since the image time,
    integrated from the bias-corrected gyro alone (no updates), is added instead:

        y' = y + [phi, theta](t_now) - [phi, theta](t_image)

    so the measurement refers to the same time as the state."""

    def __init__(self, horizon=1.0):
        self.t, self.angles = [], []
        self.angle = np.zeros(2)
        self.horizon = horizon

    def add(self, t, tilt_rates, dt):
        """After each prediction: integrate the roll and pitch rates of the EKF."""
        self.angle = self.angle + dt * np.asarray(tilt_rates)
        self.t.append(t)
        self.angles.append(self.angle)
        if t - self.t[0] > 2 * self.horizon:          # drop the old half in one go
            k = bisect.bisect_left(self.t, t - self.horizon)
            del self.t[:k], self.angles[:k]

    def delay(self, t_image):
        return self.t[-1] - t_image if self.t else np.nan

    def compensate(self, y, t_image):
        y = np.asarray(y, float)
        if not self.t or not self.t[0] <= t_image <= self.t[-1]:
            return y
        k = bisect.bisect_left(self.t, t_image)
        return y + (self.angle - self.angles[k])


class VisionConsistency:
    """Does the vision agree with itself? Independent of the EKF state.

    A single plane fit can be far off (few features over a featureless field,
    disparities near the search limit just after take-off: 18 deg off in the
    flights) while the NIS gate cannot tell a bad frame from a bad filter state.
    Here every frame is compared with the previous one, carried forward to its
    image time with the raw gyro (no EKF, no bias estimate: over <= max_gap s the
    gyro bias moves it by well under a degree). n_frames frames in a row that
    agree within the tolerance are "consistent": only those may start or restart
    the filter (and count towards the bias-jump widening). An outlier breaks the
    run (and starts a new one), and so does a long gap."""

    def __init__(self, n_frames=3, tol=np.radians(2.0), max_gap=1.0, horizon=2.0):
        self.n_frames, self.tol, self.max_gap, self.horizon = n_frames, tol, max_gap, horizon
        self.tilt = np.zeros(2)          # gyro-integrated roll/pitch, anchored to the last frame
        self.t, self.tilts = [], []
        self.t_last = -np.inf            # image time of the last frame
        self.count = 0                   # frames in a row that agree

    def add_gyro(self, t, gyro, dt):
        phi_dot, theta_dot, _ = euler_rates(*self.tilt, *gyro)
        self.tilt = self.tilt + dt * np.array([phi_dot, theta_dot])
        self.t.append(t)
        self.tilts.append(self.tilt)
        if t - self.t[0] > 2 * self.horizon:          # drop the old half in one go
            k = bisect.bisect_left(self.t, t - self.horizon)
            del self.t[:k], self.tilts[:k]

    def _at(self, t_image):
        if not self.t or t_image > self.t[-1]:
            return self.tilt
        return self.tilts[max(0, bisect.bisect_left(self.t, t_image))]

    def add_frame(self, t_image, y, tol=None):
        """Feed one vision frame [roll, pitch] taken at t_image. Returns True if it
        and the n_frames - 1 frames before it agree."""
        y = np.asarray(y, float)
        tol = self.tol if tol is None else tol
        predicted = self._at(t_image)
        shift = wrap_angle(y - predicted)
        if t_image - self.t_last <= self.max_gap and np.all(np.abs(shift) <= tol):
            self.count += 1
        else:
            self.count = 1
        self.t_last = t_image
        # Re-anchor: from now on carry this frame forward instead
        self.tilt = self.tilt + shift
        self.tilts = [a + shift for a in self.tilts]
        return self.consistent

    @property
    def consistent(self):
        return self.count >= self.n_frames


class AttitudeEKF:
    def __init__(self, sigma_gyro, sigma_bias_walk, R_vision, m_ned, sigma_mag,
                 sigma_mag_bias_walk, mag_norm_tol=0.05, mag_dip_tol=np.radians(3.0),
                 mag_max_rejects=5, sigma_mag_jump=3.0, vision_max_rejects=5,
                 sigma_bias_jump=0.01):
        self.sigma_gyro = sigma_gyro                    # gyro white noise [rad/s]
        self.sigma_bias_walk = sigma_bias_walk          # gyro bias random walk [rad/s/sqrt(s)]
        self.R_vision = np.asarray(R_vision, float)     # 2x2 vision noise (may be changed per update)
        self.m_ned = np.asarray(m_ned, float)           # Earth field model (WMM) [uT]
        self.R_mag = sigma_mag ** 2 * np.eye(3)         # sensor noise + field model error [uT^2]
        self.sigma_mag_bias_walk = sigma_mag_bias_walk  # b_m random walk [uT/sqrt(s)]
        self.mag_norm_tol = mag_norm_tol                # field check: relative norm deviation
        self.mag_dip_tol = mag_dip_tol                  # field check: dip angle deviation [rad]
        # The motor part of b_m steps with the throttle, faster than a random walk:
        # after mag_max_rejects NIS rejections in a row, b_m is assumed to have
        # jumped and its std is widened by sigma_mag_jump [uT]
        self.mag_max_rejects = mag_max_rejects
        self.sigma_mag_jump = sigma_mag_jump
        self.mag_rejects = 0
        self.mag_jumps = 0                              # how often that happened
        # The same for the gyro bias: a sudden change (e.g. a temperature step, or
        # the drift switch in the sim) makes the attitude run away from the vision
        # faster than the bias random walk allows, and the NIS gate would then
        # reject every correct vision update. After vision_max_rejects in a row the
        # bias std is widened by sigma_bias_jump [rad/s] and the tilt std by the
        # size of the innovation, so the next update is accepted.
        self.vision_max_rejects = vision_max_rejects
        self.sigma_bias_jump = sigma_bias_jump
        self.vision_rejects = 0
        self.bias_jumps = 0

        self.B = np.linalg.norm(self.m_ned)                            # field strength
        self.inclination = np.arctan2(self.m_ned[2], np.linalg.norm(self.m_ned[:2]))
        self.declination = np.arctan2(self.m_ned[1], self.m_ned[0])
        self.H_vision = np.hstack([np.eye(2), np.zeros((2, N - 2))])
        self.x = np.zeros(N)
        self.P = np.eye(N)
        self.tilt_rates = (0.0, 0.0)

    # ------------------------------------------------------------------ start
    def initialize(self, phi, theta, y_mag, mag_bias0, sigma_mag_bias0, sigma_bias0=0.02):
        """TRIAD start: roll/pitch from vision, yaw from the levelled magnetometer.

        The yaw error comes from the vision tilt error and the unknown b_m, so
        P gets the matching cross-covariances (yaw becomes right as b_m does)."""
        self.x = np.zeros(N)
        self.x[:2] = phi, theta
        self.x[6:9] = mag_bias0
        self.P = np.zeros((N, N))
        self.P[:2, :2] = self.R_vision
        self.P[3:6, 3:6] = sigma_bias0 ** 2 * np.eye(3)
        self.P[6:9, 6:9] = sigma_mag_bias0 ** 2 * np.eye(3)
        self.align_yaw(y_mag)

    def align_yaw(self, y_mag):
        """Set yaw to the magnetometer heading (start, or re-alignment after a gate
        lockout), with its covariance from linear error propagation."""
        m = np.asarray(y_mag) - self.x[6:9]
        phi, theta = self.x[:2]

        def heading(m, phi, theta):
            return tilt_heading(m, phi, theta, self.declination)

        psi = heading(m, phi, theta)
        eps = 1e-6
        J_tilt = np.array([wrap_angle(heading(m, phi + eps, theta) - psi),
                           wrap_angle(heading(m, phi, theta + eps) - psi)]) / eps
        J_m = np.array([wrap_angle(heading(m + eps * e, phi, theta) - psi)
                        for e in np.eye(3)]) / eps

        # yaw error = J_tilt (tilt error) - J_m (b_m error) + J_m (noise)
        P_tt, P_bb = self.P[:2, :2], self.P[6:9, 6:9]
        self.x[2] = wrap_angle(psi)
        self.P[2, :] = self.P[:, 2] = 0.0
        self.P[2, 2] = J_tilt @ P_tt @ J_tilt + J_m @ (P_bb + self.R_mag) @ J_m
        self.P[2, :2] = self.P[:2, 2] = J_tilt @ P_tt
        self.P[2, 6:9] = self.P[6:9, 2] = -J_m @ P_bb

    def reset_tilt(self, phi, theta):
        """Restart roll/pitch from vision (after losing the vision lock). Yaw and the
        magnetometer bias keep their estimates and covariances: re-deriving yaw here
        would lose the yaw <-> b_m correlation and make yaw look better known than it
        is. The gyro bias keeps its estimate, but losing the lock usually means that
        estimate is wrong (it is what made the tilt run away), so its std is widened
        by sigma_bias_jump: otherwise the old bias drives the tilt off again."""
        self.x[:2] = phi, theta
        self.P[:2, :] = self.P[:, :2] = 0.0
        self.P[:2, :2] = self.R_vision
        self.P[3:6, 3:6] += self.sigma_bias_jump ** 2 * np.eye(3)

    # ------------------------------------------------------------- predict
    def predict(self, gyro, dt):
        """Prediction step driven by one gyro sample."""
        # Jacobians at the prior state (eq. 5.57, extended with yaw and b_m)
        A, Bu = kinematics_jacobians(self.x, gyro)
        F = np.eye(N) + dt * A       # forward Euler: F = I + dt A

        # Mean: forward-Euler integration of the kinematics (biases are constant)
        phi, theta = self.x[0], self.x[1]
        p, q, r = np.asarray(gyro) - self.x[3:6]
        phi_dot, theta_dot, psi_dot = euler_rates(phi, theta, p, q, r)
        self.tilt_rates = (phi_dot, theta_dot)        # for VisionDelay
        self.x[0] = wrap_angle(phi + dt * phi_dot)
        self.x[1] = theta + dt * theta_dot
        self.x[2] = wrap_angle(self.x[2] + dt * psi_dot)

        # Gyro noise enters through F_u = dt d(x_dot)/du (eq. 5.58); both biases are random walks
        Fu = dt * Bu
        Q = self.sigma_gyro ** 2 * Fu @ Fu.T
        Q[3:6, 3:6] += np.eye(3) * self.sigma_bias_walk ** 2 * dt
        Q[6:9, 6:9] += np.eye(3) * self.sigma_mag_bias_walk ** 2 * dt

        self.P = F @ self.P @ F.T + Q

    # -------------------------------------------------------------- updates
    def update_vision(self, y, R=None, consistent=True):
        """Roll/pitch update from the plane fit. Returns (accepted, nis).

        consistent: the frame agrees with the frames before it (VisionConsistency).
        Only rejections of consistent frames count towards the bias-jump widening:
        widening the tilt std by the innovation of an outlier would let the next
        outlier through, and that one then corrupts the gyro bias."""
        R = self.R_vision if R is None else R
        nu = wrap_angle(np.asarray(y) - self.x[:2])
        accepted, nis = self._update(nu, self.H_vision, R, CHI2_2DOF_99)
        if accepted:
            self.vision_rejects = 0
        elif consistent:
            self.vision_rejects += 1
        if self.vision_rejects >= self.vision_max_rejects:
            self.P[3:6, 3:6] += self.sigma_bias_jump ** 2 * np.eye(3)
            self.P[:2, :2] += np.diag(nu ** 2)
            self.vision_rejects = 0
            self.bias_jumps += 1
        return accepted, nis

    def update_mag(self, y):
        """3-D field update. Returns (ACCEPTED | REJECTED | DISTURBED, nis)."""
        y = np.asarray(y, float)
        if not self.field_ok(y):
            return DISTURBED, np.nan
        h, H = mag_model(self.x, self.m_ned)
        accepted, nis = self._update(y - h, H, self.R_mag, CHI2_3DOF_99)
        self.mag_rejects = 0 if accepted else self.mag_rejects + 1
        if self.mag_rejects >= self.mag_max_rejects:
            self.P[6:9, 6:9] += self.sigma_mag_jump ** 2 * np.eye(3)
            self.mag_rejects = 0
            self.mag_jumps += 1
        return (ACCEPTED if accepted else REJECTED), nis

    def field_ok(self, y):
        """Cheap disturbance detector: the bias-corrected field must have the model's
        strength and dip angle. The tolerances widen with the b_m and tilt uncertainty."""
        m = y - self.x[6:9]
        norm = np.linalg.norm(m)
        sigma_bm = np.sqrt(np.trace(self.P[6:9, 6:9]))
        phi, theta = self.x[:2]
        down = np.array([-np.sin(theta), np.sin(phi) * np.cos(theta), np.cos(phi) * np.cos(theta)])
        dip = np.arcsin(np.clip(down @ m / norm, -1, 1))
        norm_tol = self.mag_norm_tol * self.B + 3 * sigma_bm
        dip_tol = self.mag_dip_tol + 3 * np.sqrt(self.P[0, 0] + self.P[1, 1]) + 3 * sigma_bm / self.B
        return abs(norm - self.B) < norm_tol and abs(dip - self.inclination) < dip_tol

    def _update(self, nu, H, R, gate):
        """EKF update with a chi^2 gate on the NIS (Joseph form)."""
        S = H @ self.P @ H.T + R
        nis = float(nu @ np.linalg.solve(S, nu))
        if nis > gate:
            return False, nis
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ nu
        self.x[0] = wrap_angle(self.x[0])
        self.x[2] = wrap_angle(self.x[2])
        IKH = np.eye(N) - K @ H
        self.P = IKH @ self.P @ IKH.T + K @ R @ K.T
        self.P = 0.5 * (self.P + self.P.T)                   # keep it symmetric
        return True, nis

    # ----------------------------------------------------------- accessors
    @property
    def attitude(self):
        return self.x[:3]

    @property
    def bias(self):
        return self.x[3:6]

    @property
    def mag_bias(self):
        return self.x[6:9]

    @property
    def attitude_std(self):
        return np.sqrt(np.diag(self.P)[:3])

    def rotation(self):
        return euler_to_rotmat(*self.x[:3])
