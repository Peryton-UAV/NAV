"""Frame conversions between ROS (ENU world / FLU body) and PX4 (NED world / FRD body).

Pure numpy, no ROS imports, so it can be unit-tested anywhere.

Conventions
-----------
* Quaternions are (w, x, y, z), as PX4 uses. ROS geometry_msgs uses (x, y, z, w):
  convert at the boundary with ``ros_quat_to_wxyz``.
* ROS REP-103: world = ENU (x East, y North, z Up), body = FLU (x Forward, y Left, z Up).
* PX4: world = NED (x North, y East, z Down), body = FRD (x Forward, y Right, z Down).
"""
from __future__ import annotations

import numpy as np

# World ENU -> NED: x_ned = y_enu, y_ned = x_enu, z_ned = -z_enu
R_NED_ENU = np.array([[0.0, 1.0, 0.0],
                      [1.0, 0.0, 0.0],
                      [0.0, 0.0, -1.0]])
# Body FRD <- FLU: x stays, y and z flip
R_FLU_FRD = np.diag([1.0, -1.0, -1.0])
R_FRD_FLU = R_FLU_FRD  # its own inverse


def ros_quat_to_wxyz(q_xyzw) -> np.ndarray:
    x, y, z, w = q_xyzw
    return np.array([w, x, y, z], dtype=float)


def quat_to_rot(q_wxyz) -> np.ndarray:
    w, x, y, z = np.asarray(q_wxyz, dtype=float) / np.linalg.norm(q_wxyz)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def rot_to_quat(R) -> np.ndarray:
    """Rotation matrix -> unit quaternion (w, x, y, z) with w >= 0."""
    R = np.asarray(R, dtype=float)
    tr = np.trace(R)
    if tr > 0:
        s = np.sqrt(tr + 1.0) * 2
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = [(R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s]
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = [(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s]
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = [(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s]
    q = np.array(q)
    q /= np.linalg.norm(q)
    return q if q[0] >= 0 else -q


def position_enu_to_ned(p_enu) -> np.ndarray:
    return R_NED_ENU @ np.asarray(p_enu, dtype=float)


def orientation_enu_flu_to_ned_frd(q_enu_flu_wxyz) -> np.ndarray:
    """Attitude of FLU body in ENU world -> attitude of FRD body in NED world."""
    R_enu_flu = quat_to_rot(q_enu_flu_wxyz)
    R_ned_frd = R_NED_ENU @ R_enu_flu @ R_FLU_FRD
    return rot_to_quat(R_ned_frd)


def vector_flu_to_frd(v_flu) -> np.ndarray:
    return R_FRD_FLU @ np.asarray(v_flu, dtype=float)


def cov3_rotate(P, R) -> np.ndarray:
    P = np.asarray(P, dtype=float).reshape(3, 3)
    return R @ P @ R.T


def yaw_ned_deg(q_ned_frd_wxyz) -> float:
    w, x, y, z = q_ned_frd_wxyz
    return float(np.degrees(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))))


def is_valid_pose(p, q_wxyz) -> bool:
    p = np.asarray(p, dtype=float)
    q = np.asarray(q_wxyz, dtype=float)
    if not (np.all(np.isfinite(p)) and np.all(np.isfinite(q))):
        return False
    n = np.linalg.norm(q)
    return 0.9 < n < 1.1
