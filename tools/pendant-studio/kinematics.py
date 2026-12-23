"""
MechArm 270 Forward & Inverse Kinematics (6-DOF industrial PUMA-like geometry).

All angles are in degrees, all positions in millimeters.
Coordinate frame:
  +X : forward (away from base)
  +Y : left
  +Z : up
"""

from __future__ import annotations
import math
from typing import List, Tuple
import numpy as np

NUM_JOINTS = 6

# MechArm 270 M5 link dimensions (mm) calibrated from official URDF + real robot measurements
L_BASE_Z  = 138.0  # Base to J2 shoulder pivot (0.100 + 0.038 m)
L_UPPER   = 100.0  # J2 shoulder to J3 elbow (0.100 m)
L_ELBOW_Z = 5.0    # Vertical offset at J4 forearm axis (0.005 m)
L_FORE    = 108.0  # J3 elbow to J5 wrist center (0.108 m)
L_FLANGE  = 65.0   # J5 wrist to J6 flange tip (0.060 + 0.005 m)

# Official MechArm 270 M5 joint limits (deg) — J3 clamped >= -115.0 to protect Atom USB connector
JOINT_MIN = np.array([-160.0, -85.0, -115.0, -160.0, -100.0, -180.0], dtype=float)
JOINT_MAX = np.array([ 160.0,  90.0,   45.0,  160.0,  100.0,  180.0], dtype=float)

HOME_JOINTS = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=float)


def _rot_x(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1]], dtype=float)


def _rot_y(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1]], dtype=float)


def _rot_z(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]], dtype=float)


def _trans(x: float, y: float, z: float) -> np.ndarray:
    m = np.eye(4, dtype=float)
    m[0, 3], m[1, 3], m[2, 3] = x, y, z
    return m


def clamp_joints(angles_deg: np.ndarray | List[float]) -> np.ndarray:
    return np.clip(np.asarray(angles_deg, dtype=float), JOINT_MIN, JOINT_MAX)


def rotation_to_rpy_deg(R: np.ndarray) -> Tuple[float, float, float]:
    """Extract ZYX Euler angles (roll, pitch, yaw) in degrees from a 3x3 rotation matrix."""
    sy = math.hypot(R[0, 0], R[1, 0])
    if sy > 1e-6:
        roll  = math.atan2(R[2, 1], R[2, 2])
        pitch = math.atan2(-R[2, 0], sy)
        yaw   = math.atan2(R[1, 0], R[0, 0])
    else:
        roll  = math.atan2(-R[1, 2], R[1, 1])
        pitch = math.atan2(-R[2, 0], sy)
        yaw   = 0.0
    return (math.degrees(roll), math.degrees(pitch), math.degrees(yaw))


def rpy_deg_to_rotation(roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    r, p, y = math.radians(roll_deg), math.radians(pitch_deg), math.radians(yaw_deg)
    return (_rot_z(y) @ _rot_y(p) @ _rot_x(r))[:3, :3]


def forward_kinematics(angles_deg: np.ndarray | List[float]) -> dict:
    """
    Compute 3D positions of all joints and end-effector pose (x, y, z, roll, pitch, yaw).
    """
    q = np.radians(np.asarray(angles_deg, dtype=float))
    points = [[0.0, 0.0, 0.0]]  # Base origin

    T = np.eye(4, dtype=float)
    # J1: Base yaw around Z, up to shoulder height
    T = T @ _rot_z(q[0]) @ _trans(0.0, 0.0, L_BASE_Z)
    points.append(T[:3, 3].tolist())

    # J2: Shoulder pitch around Y, along upper arm (+Z at home)
    T = T @ _rot_y(q[1]) @ _trans(0.0, 0.0, L_UPPER)
    points.append(T[:3, 3].tolist())

    # J3: Elbow pitch around Y, forward along forearm (+X at home)
    T = T @ _rot_y(q[2]) @ _trans(L_FORE * 0.5, 0.0, L_ELBOW_Z)
    points.append(T[:3, 3].tolist())

    # J4: Forearm roll around X to wrist center
    T = T @ _rot_x(q[3]) @ _trans(L_FORE * 0.5, 0.0, 0.0)
    points.append(T[:3, 3].tolist())

    # J5: Wrist pitch around Y
    T = T @ _rot_y(q[4]) @ _trans(L_FLANGE, 0.0, 0.0)
    points.append(T[:3, 3].tolist())

    # J6: Flange roll around X
    T = T @ _rot_x(q[5])

    pos = T[:3, 3]
    roll, pitch, yaw = rotation_to_rpy_deg(T[:3, :3])

    # Tool frame unit axes (scaled 28 mm for 3D visualization)
    axis_len = 28.0
    axes = {
        "x": (pos + T[:3, 0] * axis_len).tolist(),
        "y": (pos + T[:3, 1] * axis_len).tolist(),
        "z": (pos + T[:3, 2] * axis_len).tolist(),
    }

    return {
        "pose": {
            "x": round(float(pos[0]), 2),
            "y": round(float(pos[1]), 2),
            "z": round(float(pos[2]), 2),
            "roll": round(roll, 2),
            "pitch": round(pitch, 2),
            "yaw": round(yaw, 2),
        },
        "points": points,
        "axes": axes,
        "matrix": T,
    }


def inverse_kinematics(
    target_xyz: List[float],
    target_rpy_deg: List[float] | None,
    seed_deg: np.ndarray | List[float],
    max_iters: int = 45,
) -> Tuple[np.ndarray, bool, float]:
    """
    Damped Least-Squares (Levenberg-Marquardt) numerical IK with soft-limit clamping.

    If target_rpy_deg is None, solves position-only IK (3-DOF) while minimizing joint motion.
    Returns (angles_deg, converged, pos_error_mm).
    """
    q = clamp_joints(seed_deg).copy()
    p_target = np.asarray(target_xyz, dtype=float)
    R_target = rpy_deg_to_rotation(*target_rpy_deg) if target_rpy_deg is not None else None

    eps_deg = 0.05
    damping = 0.08

    for _ in range(max_iters):
        fk = forward_kinematics(q)
        T = fk["matrix"]
        p_err = p_target - T[:3, 3]
        pos_norm = float(np.linalg.norm(p_err))

        if R_target is not None:
            # Orientation error vector from rotation matrix difference
            R_cur = T[:3, :3]
            R_err = R_target @ R_cur.T
            o_err = 0.5 * np.array([
                R_err[2, 1] - R_err[1, 2],
                R_err[0, 2] - R_err[2, 0],
                R_err[1, 0] - R_err[0, 1],
            ])
            err = np.concatenate([p_err, o_err * 60.0])  # Weight orientation vs mm
            if pos_norm < 0.25 and float(np.linalg.norm(o_err)) < 0.01:
                return q, True, pos_norm
            dim = 6
        else:
            err = p_err
            if pos_norm < 0.25:
                return q, True, pos_norm
            dim = 3

        J = np.zeros((dim, NUM_JOINTS), dtype=float)
        for j in range(NUM_JOINTS):
            q_plus = q.copy()
            q_plus[j] += eps_deg
            T_plus = forward_kinematics(q_plus)["matrix"]
            dp = (T_plus[:3, 3] - T[:3, 3]) / eps_deg
            if R_target is not None:
                dR = T_plus[:3, :3] @ T[:3, :3].T
                do = 0.5 * np.array([
                    dR[2, 1] - dR[1, 2],
                    dR[0, 2] - dR[2, 0],
                    dR[1, 0] - dR[0, 1],
                ]) / eps_deg
                J[:3, j] = dp
                J[3:, j] = do * 60.0
            else:
                J[:, j] = dp

        # Damped least squares step: dq = J^T (J J^T + lambda^2 I)^-1 err
        JJT = J @ J.T + (damping ** 2) * np.eye(dim)
        dq = J.T @ np.linalg.solve(JJT, err)
        # Cap per-iteration step for stability
        max_step = float(np.max(np.abs(dq)))
        if max_step > 12.0:
            dq *= 12.0 / max_step

        q = clamp_joints(q + dq)

    final_err = float(np.linalg.norm(p_target - forward_kinematics(q)["matrix"][:3, 3]))
    return q, final_err < 2.0, final_err
