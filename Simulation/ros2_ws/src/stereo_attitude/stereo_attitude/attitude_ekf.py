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


class AttitudeEKF:
    def __init__(self, sigma_gyro, sigma_bias_walk, R_vision, m_ned, sigma_mag,
                 sigma_mag_bias_walk, mag_norm_tol=0.05, mag_dip_tol=np.radians(3.0),
                 mag_max_rejects=5, sigma_mag_jump=3.0):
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

        self.B = np.linalg.norm(self.m_ned)                            # field strength
        self.inclination = np.arctan2(self.m_ned[2], np.linalg.norm(self.m_ned[:2]))
        self.declination = np.arctan2(self.m_ned[1], self.m_ned[0])
        self.H_vision = np.hstack([np.eye(2), np.zeros((2, N - 2))])
        self.x = np.zeros(N)
        self.P = np.eye(N)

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
        """Restart roll/pitch from vision (after losing the vision lock). Yaw and both
        biases keep their estimates and covariances: re-deriving yaw here would lose
        the yaw <-> b_m correlation and make yaw look better known than it is."""
        self.x[:2] = phi, theta
        self.P[:2, :] = self.P[:, :2] = 0.0
        self.P[:2, :2] = self.R_vision

    # ------------------------------------------------------------- predict
    def predict(self, gyro, dt):
        """Prediction step driven by one gyro sample."""
        phi, theta = self.x[0], self.x[1]
        p, q, r = np.asarray(gyro) - self.x[3:6]
        sp, cp, ct, st, tt = np.sin(phi), np.cos(phi), np.cos(theta), np.sin(theta), np.tan(theta)
        s = q * sp + r * cp
        c = q * cp - r * sp

        # Mean: forward-Euler integration of the kinematics (biases are constant)
        phi_dot, theta_dot, psi_dot = euler_rates(phi, theta, p, q, r)
        self.x[0] = wrap_angle(phi + dt * phi_dot)
        self.x[1] = theta + dt * theta_dot
        self.x[2] = wrap_angle(self.x[2] + dt * psi_dot)

        # Jacobian d(x_dot)/dx
        A = np.zeros((N, N))
        A[0, :6] = [c * tt, s / ct ** 2, 0, -1, -sp * tt, -cp * tt]
        A[1, :6] = [-s, 0, 0, 0, -cp, sp]
        A[2, :6] = [c / ct, s * st / ct ** 2, 0, 0, -sp / ct, -cp / ct]
        F = np.eye(N) + dt * A

        # Gyro noise enters through d(x_dot)/du; both biases are random walks
        Fu = np.zeros((N, 3))
        Fu[0] = [1, sp * tt, cp * tt]
        Fu[1] = [0, cp, -sp]
        Fu[2] = [0, sp / ct, cp / ct]
        Fu *= dt
        Q = self.sigma_gyro ** 2 * Fu @ Fu.T
        Q[3:6, 3:6] += np.eye(3) * self.sigma_bias_walk ** 2 * dt
        Q[6:9, 6:9] += np.eye(3) * self.sigma_mag_bias_walk ** 2 * dt

        self.P = F @ self.P @ F.T + Q

    # -------------------------------------------------------------- updates
    def update_vision(self, y, R=None):
        """Roll/pitch update from the plane fit. Returns (accepted, nis)."""
        R = self.R_vision if R is None else R
        nu = wrap_angle(np.asarray(y) - self.x[:2])
        return self._update(nu, self.H_vision, R, CHI2_2DOF_99)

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
