"""EKF for attitude, gyro bias and magnetometer bias (report 5.4). No ROS.

    x = [phi, theta, psi, bp, bq, br, bmx, bmy, bmz]   ZYX Euler FRD -> NED [rad], [rad/s], [uT]
    u = gyro [p, q, r]
    vision: y = [phi, theta]          mag: y = R^T m_N + b_m
"""
import bisect

import numpy as np

from .frames import wrap_angle

CHI2_2DOF_99 = 9.21
CHI2_3DOF_99 = 11.34
N = 9

ACCEPTED, REJECTED, DISTURBED = 'accepted', 'rejected', 'disturbed'


def euler_rates(phi, theta, p, q, r):
    """Body rates -> (phi_dot, theta_dot, psi_dot), eq. 5.56-5.57."""
    s = q * np.sin(phi) + r * np.cos(phi)
    return p + s * np.tan(theta), q * np.cos(phi) - r * np.sin(phi), s / np.cos(theta)


def kinematics_jacobians(x, gyro):
    """A = d(x_dot)/dx (eq. 5.58 extended) and B_u = d(x_dot)/du."""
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
    H[:, 0] = np.cross(m_body, e[0])
    H[:, 1] = Rx.T @ np.cross(Ry.T @ Rz.T @ m_ned, e[1])
    H[:, 2] = Rx.T @ Ry.T @ np.cross(Rz.T @ m_ned, e[2])
    H[:, 6:9] = np.eye(3)
    return m_body + x[6:9], H


def tilt_heading(m, phi, theta, declination):
    """Heading from a bias-free body field, levelled with roll and pitch."""
    mhx = (np.cos(theta) * m[0] + np.sin(theta) * np.sin(phi) * m[1]
           + np.sin(theta) * np.cos(phi) * m[2])
    mhy = np.cos(phi) * m[1] - np.sin(phi) * m[2]
    return np.arctan2(-mhy, mhx) + declination


class VisionDelay:
    """Brings a delayed vision measurement to the current time: y' = y + tilt(now) - tilt(t_image),
    with the tilt change integrated from the bias-corrected gyro."""

    def __init__(self, horizon=1.0):
        self.t, self.angles = [], []
        self.angle = np.zeros(2)
        self.horizon = horizon

    def add(self, t, tilt_rates, dt):
        self.angle = self.angle + dt * np.asarray(tilt_rates)
        self.t.append(t)
        self.angles.append(self.angle)
        if t - self.t[0] > 2 * self.horizon:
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
    """Do the last n vision frames agree with each other (carried forward with the raw gyro)?
    Only a consistent run may start or restart the filter."""

    def __init__(self, n_frames=3, tol=np.radians(2.0), max_gap=1.0, horizon=2.0):
        self.n_frames, self.tol, self.max_gap, self.horizon = n_frames, tol, max_gap, horizon
        self.tilt = np.zeros(2)
        self.t, self.tilts = [], []
        self.t_last = -np.inf
        self.count = 0

    def add_gyro(self, t, gyro, dt):
        phi_dot, theta_dot, _ = euler_rates(*self.tilt, *gyro)
        self.tilt = self.tilt + dt * np.array([phi_dot, theta_dot])
        self.t.append(t)
        self.tilts.append(self.tilt)
        if t - self.t[0] > 2 * self.horizon:
            k = bisect.bisect_left(self.t, t - self.horizon)
            del self.t[:k], self.tilts[:k]

    def _at(self, t_image):
        if not self.t or t_image > self.t[-1]:
            return self.tilt
        return self.tilts[max(0, bisect.bisect_left(self.t, t_image))]

    def add_frame(self, t_image, y, tol=None):
        y = np.asarray(y, float)
        tol = self.tol if tol is None else tol
        shift = wrap_angle(y - self._at(t_image))
        if t_image - self.t_last <= self.max_gap and np.all(np.abs(shift) <= tol):
            self.count += 1
        else:
            self.count = 1
        self.t_last = t_image
        self.tilt = self.tilt + shift                     # re-anchor on this frame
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
        self.sigma_gyro = sigma_gyro
        self.sigma_bias_walk = sigma_bias_walk
        self.R_vision = np.asarray(R_vision, float)
        self.m_ned = np.asarray(m_ned, float)
        self.R_mag = sigma_mag ** 2 * np.eye(3)
        self.sigma_mag_bias_walk = sigma_mag_bias_walk
        self.mag_norm_tol = mag_norm_tol
        self.mag_dip_tol = mag_dip_tol
        # A bias step (throttle for b_m, temperature for the gyro) is faster than the random
        # walk, and the NIS gate would then reject every correct update: after n rejects in
        # a row the bias std is widened
        self.mag_max_rejects = mag_max_rejects
        self.sigma_mag_jump = sigma_mag_jump
        self.mag_rejects = 0
        self.mag_jumps = 0
        self.vision_max_rejects = vision_max_rejects
        self.sigma_bias_jump = sigma_bias_jump
        self.vision_rejects = 0
        self.bias_jumps = 0

        self.B = np.linalg.norm(self.m_ned)
        self.inclination = np.arctan2(self.m_ned[2], np.linalg.norm(self.m_ned[:2]))
        self.declination = np.arctan2(self.m_ned[1], self.m_ned[0])
        self.H_vision = np.hstack([np.eye(2), np.zeros((2, N - 2))])
        self.x = np.zeros(N)
        self.P = np.eye(N)
        self.tilt_rates = (0.0, 0.0)

    def initialize(self, phi, theta, y_mag, mag_bias0, sigma_mag_bias0, sigma_bias0=0.02):
        """Roll/pitch from vision, yaw from the levelled magnetometer."""
        self.x = np.zeros(N)
        self.x[:2] = phi, theta
        self.x[6:9] = mag_bias0
        self.P = np.zeros((N, N))
        self.P[:2, :2] = self.R_vision
        self.P[3:6, 3:6] = sigma_bias0 ** 2 * np.eye(3)
        self.P[6:9, 6:9] = sigma_mag_bias0 ** 2 * np.eye(3)
        self.align_yaw(y_mag)

    def align_yaw(self, y_mag):
        """Yaw from the magnetometer, with the covariance (and the yaw <-> tilt, b_m
        correlations) from linear error propagation."""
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
        P_tt, P_bb = self.P[:2, :2], self.P[6:9, 6:9]
        self.x[2] = wrap_angle(psi)
        self.P[2, :] = self.P[:, 2] = 0.0
        self.P[2, 2] = J_tilt @ P_tt @ J_tilt + J_m @ (P_bb + self.R_mag) @ J_m
        self.P[2, :2] = self.P[:2, 2] = J_tilt @ P_tt
        self.P[2, 6:9] = self.P[6:9, 2] = -J_m @ P_bb

    def reset_tilt(self, phi, theta):
        """Restart roll/pitch from vision after losing the lock. Yaw and b_m are kept (a new
        yaw would lose its b_m correlation); the gyro bias, which caused the loss, is widened."""
        self.x[:2] = phi, theta
        self.P[:2, :] = self.P[:, :2] = 0.0
        self.P[:2, :2] = self.R_vision
        self.P[3:6, 3:6] += self.sigma_bias_jump ** 2 * np.eye(3)

    def predict(self, gyro, dt):
        A, Bu = kinematics_jacobians(self.x, gyro)
        F = np.eye(N) + dt * A
        phi, theta = self.x[0], self.x[1]
        p, q, r = np.asarray(gyro) - self.x[3:6]
        phi_dot, theta_dot, psi_dot = euler_rates(phi, theta, p, q, r)
        self.tilt_rates = (phi_dot, theta_dot)
        self.x[0] = wrap_angle(phi + dt * phi_dot)
        self.x[1] = theta + dt * theta_dot
        self.x[2] = wrap_angle(self.x[2] + dt * psi_dot)

        Fu = dt * Bu
        Q = self.sigma_gyro ** 2 * Fu @ Fu.T
        Q[3:6, 3:6] += np.eye(3) * self.sigma_bias_walk ** 2 * dt
        Q[6:9, 6:9] += np.eye(3) * self.sigma_mag_bias_walk ** 2 * dt
        self.P = F @ self.P @ F.T + Q

    def update_vision(self, y, R=None, consistent=True):
        """Returns (accepted, nis). Only rejects of consistent frames count towards the bias jump."""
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
        """Returns (ACCEPTED | REJECTED | DISTURBED, nis)."""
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
        """Disturbance check: field strength and dip angle must match the model."""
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
        """EKF update with a chi^2 gate on the NIS, Joseph form."""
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
        self.P = 0.5 * (self.P + self.P.T)
        return True, nis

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
