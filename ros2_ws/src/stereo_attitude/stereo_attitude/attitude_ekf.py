"""EKF for roll, pitch and gyro bias (Sections 5.3.1 and 5.4.4 - 5.4.6).

State       x = [phi, theta, bp, bq, br]
Input       u = [pm, qm, rm]       measured body rates (FRD) [rad/s]
Measurement y = [phi_vis, theta_vis] from the disparity-plane fit

No ROS in here.
"""
import numpy as np

from .frames import wrap_angle

CHI2_2DOF_99 = 9.21   # 99 % gate for a 2-d innovation (NIS ~ chi^2_2)


def euler_rates(phi, theta, p, q, r):
    """Euler-angle kinematics, eq. 5.54 - 5.55."""
    phi_dot = p + (q * np.sin(phi) + r * np.cos(phi)) * np.tan(theta)
    theta_dot = q * np.cos(phi) - r * np.sin(phi)
    return phi_dot, theta_dot


class AttitudeEKF:
    def __init__(self, sigma_gyro, sigma_bias_walk, R, nis_gate=CHI2_2DOF_99):
        self.sigma_gyro = sigma_gyro            # gyro white noise [rad/s]
        self.sigma_bias_walk = sigma_bias_walk  # bias random walk [rad/s/sqrt(s)]
        self.R = np.asarray(R, float)           # 2x2 vision noise covariance
        self.nis_gate = nis_gate
        self.H = np.hstack([np.eye(2), np.zeros((2, 3))])   # eq. 5.58
        self.x = np.zeros(5)
        self.P = np.eye(5)

    def initialize(self, phi, theta, sigma_bias0=0.02):
        self.x = np.array([phi, theta, 0.0, 0.0, 0.0])
        self.P = np.diag([self.R[0, 0], self.R[1, 1],
                          sigma_bias0 ** 2, sigma_bias0 ** 2, sigma_bias0 ** 2])

    def predict(self, gyro, dt):
        """Prediction step, eq. 5.38 - 5.39, driven by one gyro sample."""
        phi, theta = self.x[0], self.x[1]
        p, q, r = np.asarray(gyro) - self.x[2:5]             # eq. 5.53
        s, c, t = np.sin(phi), np.cos(phi), np.tan(theta)

        # Mean: forward-Euler integration of the kinematics (bias is constant)
        phi_dot, theta_dot = euler_rates(phi, theta, p, q, r)
        self.x[0] = wrap_angle(phi + dt * phi_dot)
        self.x[1] = theta + dt * theta_dot

        # Jacobian d(x_dot)/dx, eq. 5.56
        A = np.zeros((5, 5))
        A[0] = [(q * c - r * s) * t, (q * s + r * c) / np.cos(theta) ** 2, -1, -s * t, -c * t]
        A[1] = [-(q * s + r * c), 0, 0, -c, s]
        F = np.eye(5) + dt * A

        # Gyro noise enters through d(x_dot)/du, eq. 5.57
        Fu = np.zeros((5, 3))
        Fu[0] = [1, s * t, c * t]
        Fu[1] = [0, c, -s]
        Fu *= dt
        Q = self.sigma_gyro ** 2 * Fu @ Fu.T
        Q[2:, 2:] += np.eye(3) * self.sigma_bias_walk ** 2 * dt

        self.P = F @ self.P @ F.T + Q

    def update(self, y):
        """Measurement update, eq. 5.40 - 5.44, with NIS gating (eq. 5.60).

        Returns (accepted, nis)."""
        nu = wrap_angle(np.asarray(y) - self.H @ self.x)     # eq. 5.59
        S = self.H @ self.P @ self.H.T + self.R              # eq. 5.41
        nis = float(nu @ np.linalg.solve(S, nu))
        if nis > self.nis_gate:
            return False, nis
        K = self.P @ self.H.T @ np.linalg.inv(S)             # eq. 5.42
        self.x = self.x + K @ nu                             # eq. 5.43
        self.P = self.P - K @ S @ K.T                        # eq. 5.44
        self.P = 0.5 * (self.P + self.P.T)                   # keep it symmetric
        return True, nis

    @property
    def bias(self):
        return self.x[2:5]
