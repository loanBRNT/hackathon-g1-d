"""Crate mesh, projections, quality check and drawing. numpy + OpenCV only (no GPU).

Conventions: T_a_b maps b coordinates to a coordinates (metres). `cam` is the OpenCV optical frame of the
colour camera (x right, y down, z forward). `mesh` is the frame of caisse.obj (origin at the centre of the
bottom face, z up, x along the length). `crate` is the frame used by the grasp planning: centre of the
outer bounding box, same axes.
"""

from __future__ import annotations

import cv2
import numpy as np

TARGET_HEIGHT_M = 0.103  # height of the real crate


def load_obj_vertices(path: str) -> np.ndarray:
    """Read the vertices of an OBJ file.

    Args:
        path: OBJ file.

    Returns:
        (N, 3) vertices, in the units of the file.
    """
    with open(path) as f:
        verts = [[float(x) for x in line.split()[1:4]] for line in f if line.startswith("v ")]
    if not verts:
        raise ValueError(f"no vertex in {path}")
    return np.asarray(verts, dtype=np.float64)


def height_scale(vertices: np.ndarray, target_height: float = TARGET_HEIGHT_M, up_axis: int = 2,
                 rel_tol: float = 0.005) -> tuple[float, float]:
    """Uniform scale that brings the mesh height to `target_height`.

    Args:
        vertices: (N, 3) mesh vertices.
        target_height: Expected height (m).
        up_axis: Vertical axis of the mesh.
        rel_tol: Relative difference under which no scaling is applied (scale exactly 1).

    Returns:
        (scale, measured height). A mesh in mm gives 0.001.
    """
    h = float(np.ptp(vertices[:, up_axis]))
    if h <= 0:
        raise ValueError(f"zero height along axis {up_axis}")
    s = target_height / h
    return (1.0 if abs(s - 1.0) < rel_tol else s), h


def mesh_to_crate(vertices: np.ndarray) -> np.ndarray:
    """T_mesh_crate: the crate frame is the mesh frame moved to the centre of the bounding box.

    Args:
        vertices: (N, 3) mesh vertices in metres.

    Returns:
        4x4 transform.
    """
    T = np.eye(4)
    T[:3, 3] = (vertices.min(axis=0) + vertices.max(axis=0)) / 2
    return T


def orthonormalize(T: np.ndarray) -> np.ndarray:
    """Closest rigid transform (poses from the GPU are float32).

    Args:
        T: 4x4 transform.

    Returns:
        4x4 transform with a proper rotation.
    """
    u, _, vt = np.linalg.svd(T[:3, :3])
    if np.linalg.det(u @ vt) < 0:
        u[:, -1] *= -1
    out = np.array(T, dtype=np.float64)
    out[:3, :3] = u @ vt
    out[3] = [0, 0, 0, 1]
    return out


def project_points(points: np.ndarray, T_cam_x: np.ndarray, K: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Project points given in frame x.

    Args:
        points: (N, 3) points in frame x.
        T_cam_x: Pose of frame x in the camera.
        K: 3x3 intrinsics.

    Returns:
        (N, 2) pixels and (N,) depths in the camera.
    """
    pc = points @ T_cam_x[:3, :3].T + T_cam_x[:3, 3]
    z = pc[:, 2]
    uvw = pc @ K.T
    return uvw[:, :2] / np.where(z > 1e-6, z, 1e-6)[:, None], z


def _hull_fill(points_xy: np.ndarray, shape: tuple[int, ...]) -> np.ndarray:
    mask = np.zeros(shape[:2], np.uint8)
    if len(points_xy) >= 3:
        pts = np.clip(np.round(points_xy), -1e5, 1e5).astype(np.int32)
        cv2.fillConvexPoly(mask, cv2.convexHull(pts), 1)
    return mask


def silhouette_mask(vertices: np.ndarray, T_cam_mesh: np.ndarray, K: np.ndarray,
                    shape: tuple[int, ...]) -> np.ndarray:
    """Convex hull of the projected mesh.

    Args:
        vertices: (N, 3) mesh vertices.
        T_cam_mesh: Pose of the mesh in the camera.
        K: 3x3 intrinsics.
        shape: Image shape.

    Returns:
        uint8 mask (0 / 1).
    """
    uv, z = project_points(vertices, T_cam_mesh, K)
    return _hull_fill(uv[z > 1e-3], shape)


def convex_hull_mask(mask: np.ndarray) -> np.ndarray:
    """Fill the convex hull of the non-zero pixels of a mask.

    Args:
        mask: (H, W) mask.

    Returns:
        uint8 mask (0 / 1).
    """
    ys, xs = np.nonzero(mask)
    return _hull_fill(np.stack([xs, ys], axis=1), mask.shape)


def mask_iou(a: np.ndarray, b: np.ndarray) -> float:
    """Intersection over union of two masks.

    Args:
        a: First mask.
        b: Second mask.

    Returns:
        IoU in [0, 1].
    """
    a, b = np.asarray(a, bool), np.asarray(b, bool)
    union = np.logical_or(a, b).sum()
    return float(np.logical_and(a, b).sum()) / union if union else 0.0


def _px(p: np.ndarray) -> tuple[int, int]:
    return int(np.clip(round(p[0]), -10000, 10000)), int(np.clip(round(p[1]), -10000, 10000))


def draw_axes(bgr: np.ndarray, T_cam_x: np.ndarray, K: np.ndarray, length: float = 0.08,
              thickness: int = 2) -> None:
    """Draw the axes of frame x (x red, y green, z blue).

    Args:
        bgr: Image, modified in place.
        T_cam_x: Pose of frame x in the camera.
        K: 3x3 intrinsics.
        length: Axis length (m).
        thickness: Line thickness (px).
    """
    pts = np.array([[0, 0, 0], [length, 0, 0], [0, length, 0], [0, 0, length]], float)
    uv, z = project_points(pts, T_cam_x, K)
    if (z > 0).all():
        for k, color in zip((1, 2, 3), ((0, 0, 255), (0, 255, 0), (255, 0, 0)), strict=True):
            cv2.line(bgr, _px(uv[0]), _px(uv[k]), color, thickness, cv2.LINE_AA)


def draw_result(rgb: np.ndarray, mask: np.ndarray, vertices: np.ndarray, T_cam_mesh: np.ndarray,
                T_cam_crate: np.ndarray, K: np.ndarray, lines: list[str]) -> np.ndarray:
    """Visualisation: mask in magenta, model contour in yellow, crate axes, text.

    Args:
        rgb: Colour image.
        mask: Crate mask used for the registration.
        vertices: Mesh vertices.
        T_cam_mesh: Estimated pose of the mesh.
        T_cam_crate: Estimated pose of the crate frame.
        K: 3x3 intrinsics.
        lines: Text lines written at the top left.

    Returns:
        BGR image.
    """
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    tint = bgr.copy()
    tint[mask] = (255, 0, 255)
    bgr = cv2.addWeighted(bgr, 0.8, tint, 0.2, 0)
    contours, _ = cv2.findContours(silhouette_mask(vertices, T_cam_mesh, K, bgr.shape), cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)
    cv2.drawContours(bgr, contours, -1, (0, 255, 255), 1, cv2.LINE_AA)
    draw_axes(bgr, T_cam_crate, K, length=0.1, thickness=3)
    for i, line in enumerate(lines):
        y = 22 + 22 * i
        cv2.putText(bgr, line, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(bgr, line, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
    return bgr
