"""Bimanual grasp of the hollow crate: each Dex1 pinches the wall on its side, from above.

Input:  crate pose in the colour optical frame of the D435i (perception), camera mount (config/robot.yaml).
Output: pre-grasp and grasp poses of each gripper TCP in the camera's parent link (torso_link), the frame
        the arm kinematic chains start from: lift and waist joints do not enter the computation.

Crate frame (returned by the pose service, perception/): origin at the centre of the outer bounding box, x along
the length, y along the width, z up through the opening. The grasps depend only on the walls, which are
symmetric by 180 deg about z: both answers of the perception give the same grasps.
Gripper TCP frame: x = approach direction (towards the fingertips), y = closing direction of the fingers.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np

from .transforms import camera_in_parent, make_transform

MIN_UPRIGHT_COS = np.cos(np.radians(45))  # crate z vs parent z: beyond that the crate is not upright


@dataclass(frozen=True)
class Crate:
    """Outer dimensions of the crate where the fingers close (the walls taper), in metres."""

    length: float   # along crate x
    width: float    # along crate y
    height: float   # along crate z
    wall: float     # wall thickness


@dataclass(frozen=True)
class GraspParams:
    """Where and how each gripper takes its wall (config/task.yaml `grasp`)."""

    depth: float              # fingertip point below the rim (m)
    pregrasp_distance: float  # retreat along the approach direction (m)
    tilt: float               # approach tilted from vertical towards the far side, about the wall normal (rad)
    wall_offset: float = 0.0  # along the wall from its centre, positive away from the robot (m)


@dataclass(frozen=True)
class Grasp:
    """Pre-grasp and grasp poses of one gripper TCP."""

    pregrasp: np.ndarray  # T_parent_tcp, 4x4
    grasp: np.ndarray     # T_parent_tcp, 4x4


def load_task(task_cfg: dict[str, Any]) -> tuple[Crate, GraspParams]:
    """Crate at the grasp height and grasp parameters from config/task.yaml.

    Args:
        task_cfg: Content of config/task.yaml.

    Returns:
        (crate, params). The crate length and width are interpolated between the bottom and the rim at
        `grasp.depth` under the rim.
    """
    c, g = task_cfg["crate"], task_cfg["grasp"]
    params = GraspParams(g["depth"], g["pregrasp_distance"], np.radians(g["tilt_deg"]), g.get("wall_offset", 0.0))
    up = 1.0 - params.depth / c["height"]  # 0 at the bottom, 1 at the rim
    if not 0.0 < up <= 1.0:
        raise ValueError("grasp.depth must be between the rim and the bottom of the crate")
    (lt, wt), (lb, wb) = c["top"], c["bottom"]
    return Crate(lb + up * (lt - lb), wb + up * (wt - wb), c["height"], c["wall"]), params


def plan_grasps(T_cam_crate: np.ndarray, cam_cfg: dict[str, Any], crate: Crate,
                params: GraspParams) -> dict[str, Grasp]:
    """Grasps on the two opposite walls that face the robot's sides.

    Args:
        T_cam_crate: Crate pose in the colour optical frame.
        cam_cfg: config/robot.yaml `camera` (mount of the camera on its parent link).
        crate: Crate at the grasp height.
        params: Grasp parameters.

    Returns:
        {"left": Grasp, "right": Grasp}, poses in the camera's parent link (torso_link).

    Raises:
        ValueError: The crate is not upright, or the offset falls outside the wall.
    """
    T = camera_in_parent(cam_cfg) @ T_cam_crate
    R, centre = T[:3, :3], T[:3, 3]
    up = R[:, 2]
    if up[2] < MIN_UPRIGHT_COS:
        raise ValueError(f"crate not upright (tilt {np.degrees(np.arccos(np.clip(up[2], -1, 1))):.0f} deg)")

    # Walls whose normal is the most lateral (parent y): one per arm. normal points to the robot's left.
    axis = max((0, 1), key=lambda i: abs(R[1, i]))
    spans = (crate.length, crate.width)
    if not abs(params.wall_offset) < spans[1 - axis] / 2:
        raise ValueError("grasp offset must be within the wall")
    normal = R[:, axis] * np.sign(R[1, axis])
    half_span = spans[axis] / 2 - crate.wall / 2  # centre -> middle of the wall
    along = np.cross(up, normal)
    along *= 1.0 if along[0] >= 0 else -1.0  # along the wall, away from the robot
    approach = -np.cos(params.tilt) * up + np.sin(params.tilt) * along

    grasps = {}
    for side, sign in (("left", 1.0), ("right", -1.0)):
        closing = sign * normal  # out of the crate
        R_tcp = np.column_stack([approach, closing, np.cross(approach, closing)])
        point = (centre + sign * half_span * normal + (crate.height / 2 - params.depth) * up
                 + params.wall_offset * along)
        grasps[side] = Grasp(pregrasp=make_transform(R_tcp, point - params.pregrasp_distance * approach),
                             grasp=make_transform(R_tcp, point))
    return grasps
