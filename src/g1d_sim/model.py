"""MuJoCo model of the scenario: scene + G1-D, D435i placed from config/robot.yaml, DDS slot table."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import mujoco
import numpy as np

from g1d_control.config import PROJECT_ROOT, motors
from g1d_control.transforms import R_LINK_OPTICAL, camera_in_parent

CAMERA = "d435_color"
CAMERA_SHELL = "d435_shell"
CAMERA_SHELL_HALF_DEPTH = 0.0125
# MuJoCo camera frame (x right, y up, looking along -z) in the optical frame (x right, y down, z forward).
R_OPTICAL_MJCAM = np.diag([1.0, -1.0, -1.0])


@dataclass(frozen=True)
class Slot:
    slot: int
    actuator: int
    qposadr: int
    dofadr: int
    gear: float      # motor units per joint unit (1, or motor rad per m of finger travel)


def mat_to_quat(R: np.ndarray) -> np.ndarray:
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.ascontiguousarray(R).ravel())
    return q


def load_model(robot_cfg: dict[str, Any], sim_cfg: dict[str, Any]) -> mujoco.MjModel:
    model = mujoco.MjModel.from_xml_path(str(PROJECT_ROOT / sim_cfg["scene"]))
    apply_camera_config(model, robot_cfg["camera"])
    return model


def apply_camera_config(model: mujoco.MjModel, cam: dict[str, Any]) -> None:
    cid = model.camera(CAMERA).id
    parent = model.body(cam["parent"]).id
    if model.cam_bodyid[cid] != parent:
        raise ValueError(f"camera parent {cam['parent']!r} differs from the MJCF: run tools/urdf_to_mjcf.py")
    K = cam["intrinsics"]
    if abs(K["fx"] - K["fy"]) > 1e-6 or abs(K["cx"] - cam["width"] / 2) > 1 or abs(K["cy"] - cam["height"] / 2) > 1:
        raise ValueError("simulated camera: needs fx == fy and a centred principal point")
    T = camera_in_parent(cam)  # the same mount as the control code
    model.cam_pos[cid] = T[:3, 3]
    model.cam_quat[cid] = mat_to_quat(T[:3, :3] @ R_OPTICAL_MJCAM)
    model.cam_fovy[cid] = np.degrees(2 * np.arctan(cam["height"] / (2 * K["fy"])))
    gid = model.geom(CAMERA_SHELL).id
    model.geom_pos[gid] = T[:3, 3] - T[:3, 2] * (CAMERA_SHELL_HALF_DEPTH + 0.001)  # behind the lens
    model.geom_quat[gid] = mat_to_quat(T[:3, :3] @ R_LINK_OPTICAL.T)
    model.vis.global_.offwidth = max(model.vis.global_.offwidth, cam["width"])
    model.vis.global_.offheight = max(model.vis.global_.offheight, cam["height"])


def camera_intrinsics(cam: dict[str, Any]) -> np.ndarray:
    K = cam["intrinsics"]
    return np.array([[K["fx"], 0, K["cx"]], [0, K["fy"], K["cy"]], [0, 0, 1.0]])


def slot_table(model: mujoco.MjModel, robot_cfg: dict[str, Any]) -> dict[int, Slot]:
    table = {}
    for slot, motor in motors(robot_cfg).items():
        a = model.actuator(f"m{slot}").id
        j = model.actuator_trnid[a, 0]
        if model.joint(j).name != motor.joint:
            raise ValueError(f"actuator m{slot} drives {model.joint(j).name}, config says {motor.joint}")
        table[slot] = Slot(slot, a, int(model.jnt_qposadr[j]), int(model.jnt_dofadr[j]),
                           float(model.actuator_gear[a, 0]))
    return table


def reset(model: mujoco.MjModel, data: mujoco.MjData, robot_cfg: dict[str, Any], sim_cfg: dict[str, Any]) -> None:
    """Home keyframe, then the joints held by the robot at the scenario values."""
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    lift_joints = robot_cfg["fixed_joints"]["lift"]
    per_stage = float(np.clip(sim_cfg["lift_height"], 0.0, 0.42)) / len(lift_joints)
    for j in lift_joints:
        data.qpos[model.joint(j).qposadr[0]] = per_stage
    data.ctrl[model.actuator("hold_lift").id] = per_stage
    dx, dy, dyaw = sim_cfg.get("crate_offset", (0.0, 0.0, 0.0))  # from the scene's default pose (m, m, deg)
    crate = model.joint("crate_free").qposadr[0]
    data.qpos[crate:crate + 2] += (dx, dy)
    yaw = np.radians(90.0 + dyaw)  # default: length along the robot's y
    data.qpos[crate + 3:crate + 7] = (np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2))
    pitch = float(sim_cfg["waist_pitch"])
    data.qpos[model.joint(robot_cfg["fixed_joints"]["waist_pitch"]).qposadr[0]] = pitch
    data.ctrl[model.actuator("hold_waist_pitch").id] = pitch
    mujoco.mj_forward(model, data)
