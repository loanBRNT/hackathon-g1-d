"""Rigid transforms as 4x4 homogeneous matrices, and the pose of the camera on the robot.

Notation: T_a_b is the pose of frame b expressed in frame a (maps b coordinates to a coordinates).
"""

from __future__ import annotations

from typing import Any

import numpy as np

# Optical frame (x right, y down, z forward) expressed in a link frame (x forward, y left, z up).
R_LINK_OPTICAL = np.array([[0.0, 0.0, 1.0],
                           [-1.0, 0.0, 0.0],
                           [0.0, -1.0, 0.0]])


def rpy_to_matrix(rpy) -> np.ndarray:
    """Rotation matrix from roll, pitch, yaw (URDF convention: R = Rz(yaw) Ry(pitch) Rx(roll)).

    Args:
        rpy: (roll, pitch, yaw) in rad.

    Returns:
        3x3 rotation.
    """
    (cr, cp, cy), (sr, sp, sy) = np.cos(rpy), np.sin(rpy)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def make_transform(R=None, t=(0.0, 0.0, 0.0)) -> np.ndarray:
    """4x4 transform from a rotation and a translation.

    Args:
        R: 3x3 rotation (identity if None).
        t: Translation (m).

    Returns:
        4x4 transform.
    """
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    T[:3, 3] = t
    return T


def invert(T: np.ndarray) -> np.ndarray:
    """Inverse of a rigid transform.

    Args:
        T: 4x4 rigid transform.

    Returns:
        4x4 inverse.
    """
    R, t = T[:3, :3], T[:3, 3]
    return make_transform(R.T, -R.T @ t)


def validate_transform(matrix: np.ndarray, name: str) -> np.ndarray:
    """Check that a matrix is a finite rigid transform with a proper rotation.

    Args:
        matrix: Candidate 4x4 matrix.
        name: Name used in the error message.

    Returns:
        The matrix.

    Raises:
        ValueError: Not a rigid transform.
    """
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
        raise ValueError(f"{name}: expected a finite 4x4 matrix")
    R = matrix[:3, :3]
    if (not np.allclose(matrix[3], [0, 0, 0, 1]) or not np.allclose(R.T @ R, np.eye(3), atol=1e-4)
            or not np.isclose(np.linalg.det(R), 1.0, atol=1e-4)):
        raise ValueError(f"{name}: expected a rigid transform with a proper rotation")
    return matrix


def camera_in_parent(cam_cfg: dict[str, Any]) -> np.ndarray:
    """Pose of the colour optical frame of the camera in its parent link.

    Args:
        cam_cfg: config/robot.yaml `camera`: `T_parent_optical` (4x4, e.g. from a calibration) if present,
            otherwise `xyz` and `rpy` of the camera body (link convention).

    Returns:
        4x4 T_parent_optical.
    """
    if "T_parent_optical" in cam_cfg:
        return validate_transform(np.asarray(cam_cfg["T_parent_optical"], dtype=float), "camera.T_parent_optical")
    return make_transform(rpy_to_matrix(cam_cfg["rpy"]) @ R_LINK_OPTICAL, cam_cfg["xyz"])
