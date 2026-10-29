"""Frame conventions and small angle helpers.

Gazebo uses an ENU world frame and an FLU body frame (x forward, y left, z up).
The report (Section 5.4.2) uses NED world and FRD body (x forward, y right,
z down). Everything inside the estimator is NED/FRD; these helpers convert
the Gazebo data at the boundary.
"""
import math

import numpy as np

ENU_TO_NED = np.array([[0.0, 1.0, 0.0],
                       [1.0, 0.0, 0.0],
                       [0.0, 0.0, -1.0]])
FLU_TO_FRD = np.diag([1.0, -1.0, -1.0])   # its own inverse


def wrap_angle(a):
    """Wrap an angle (or array of angles) to [-pi, pi)."""
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def flu_to_frd(x, y, z):
    """Body vector (e.g. a gyro rate) from Gazebo FLU to FRD."""
    return np.array([x, -y, -z])


def quat_to_rotmat(x, y, z, w):
    """Rotation matrix of a unit quaternion."""
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def rotmat_to_quat(R):
    """Unit quaternion (x, y, z, w) of a rotation matrix."""
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return x, y, z, w


def euler_to_rotmat(roll, pitch, yaw):
    """R = Rz(yaw) Ry(pitch) Rx(roll), body (FRD) -> world (NED)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def rotmat_to_euler(R):
    """(roll, pitch, yaw) of a body(FRD) -> world(NED) rotation matrix."""
    roll = math.atan2(R[2, 1], R[2, 2])
    pitch = -math.asin(max(-1.0, min(1.0, R[2, 0])))
    yaw = math.atan2(R[1, 0], R[0, 0])
    return roll, pitch, yaw


def gz_quat_to_euler(x, y, z, w):
    """Gazebo orientation (FLU body -> ENU world) to NED/FRD (roll, pitch, yaw)."""
    R_enu_flu = quat_to_rotmat(x, y, z, w)
    return rotmat_to_euler(ENU_TO_NED @ R_enu_flu @ FLU_TO_FRD)


def euler_to_gz_quat(roll, pitch, yaw):
    """NED/FRD (roll, pitch, yaw) to a Gazebo orientation quaternion (x, y, z, w)."""
    R_enu_flu = ENU_TO_NED.T @ euler_to_rotmat(roll, pitch, yaw) @ FLU_TO_FRD
    return rotmat_to_quat(R_enu_flu)
