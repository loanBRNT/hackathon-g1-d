"""Camera mount and grasp planning, checked against MuJoCo's ground truth (no perception, no DDS)."""

from __future__ import annotations

import copy
import json
import subprocess
import sys
from dataclasses import replace

import mujoco
import numpy as np
import pytest
import yaml

from g1d_control.config import CONFIG_DIR, PROJECT_ROOT, load_profile, load_robot_config
from g1d_control.grasp import load_task, plan_grasps
from g1d_control.transforms import camera_in_parent, invert, make_transform, rpy_to_matrix
from g1d_sim.model import CAMERA, R_OPTICAL_MJCAM, load_model, reset

MOUNTS = {"config": None, "other": {"xyz": [0.09, -0.03, 0.27], "rpy": [0.05, 0.9, -0.1]}}


def body_pose(data: mujoco.MjData, name: str) -> np.ndarray:
    b = data.body(name)
    return make_transform(b.xmat.reshape(3, 3), b.xpos)


def sim_truth(mount: dict | None):
    """(camera config, T_torso_optical, T_cam_crate, T_torso_crate) from the simulated scene."""
    robot_cfg = load_robot_config()
    if mount:
        robot_cfg = copy.deepcopy(robot_cfg)
        robot_cfg["camera"].update(mount)
    profile = load_profile("sim")
    model = load_model(robot_cfg, profile["sim"])
    data = mujoco.MjData(model)
    reset(model, data, robot_cfg, profile["sim"])
    cam = data.camera(CAMERA)
    T_world_cam = make_transform(cam.xmat.reshape(3, 3) @ R_OPTICAL_MJCAM, cam.xpos)
    T_world_torso = body_pose(data, robot_cfg["camera"]["parent"])
    T_world_crate = body_pose(data, "crate")
    return (robot_cfg["camera"], invert(T_world_torso) @ T_world_cam, invert(T_world_cam) @ T_world_crate,
            invert(T_world_torso) @ T_world_crate)


def rot_z(angle: float) -> np.ndarray:
    return make_transform(rpy_to_matrix([0.0, 0.0, angle]))


@pytest.fixture(scope="module")
def task():
    return load_task(yaml.safe_load((CONFIG_DIR / "task.yaml").read_text()))


@pytest.mark.parametrize("mount", MOUNTS.values(), ids=MOUNTS.keys())
def test_camera_mount_matches_simulation(mount):
    cam_cfg, T_torso_cam, _, _ = sim_truth(mount)
    np.testing.assert_allclose(camera_in_parent(cam_cfg), T_torso_cam, atol=1e-9)


@pytest.mark.parametrize("tilt_deg", [0.0, 30.0])
@pytest.mark.parametrize("mount", MOUNTS.values(), ids=MOUNTS.keys())
def test_grasps_on_the_side_walls(task, mount, tilt_deg):
    crate, params = task
    params = replace(params, tilt=np.radians(tilt_deg), wall_offset=0.0)
    cam_cfg, _, T_cam_crate, T_torso_crate = sim_truth(mount)
    grasps = plan_grasps(T_cam_crate, cam_cfg, crate, params)

    half_span = crate.length / 2 - crate.wall / 2  # the simulated crate has its length along the robot's y
    for g in grasps.values():
        R = g.grasp[:3, :3]
        np.testing.assert_allclose(R.T @ R, np.eye(3), atol=1e-9)
        assert np.linalg.det(R) == pytest.approx(1.0)
        in_crate = invert(T_torso_crate) @ g.grasp  # TCP in the crate frame
        assert abs(in_crate[0, 3]) == pytest.approx(half_span)                       # middle of the wall
        assert in_crate[1, 3] == pytest.approx(0.0, abs=1e-9)                         # middle of its length
        assert in_crate[2, 3] == pytest.approx(crate.height / 2 - params.depth)      # below the rim
        assert abs(in_crate[0, 1]) == pytest.approx(1.0)                              # fingers close across the wall
        assert -in_crate[2, 0] == pytest.approx(np.cos(params.tilt))                  # approach from above
        assert R[0, 0] >= -1e-9                                     # leaning away from the robot, if tilted
        np.testing.assert_allclose(g.pregrasp[:3, 3], g.grasp[:3, 3] - params.pregrasp_distance * R[:, 0])
    assert grasps["left"].grasp[1, 3] > grasps["right"].grasp[1, 3]  # each arm takes the wall on its side


def test_symmetric_crate_pose_gives_the_same_grasps(task):
    cam_cfg, _, T_cam_crate, _ = sim_truth(None)
    a = plan_grasps(T_cam_crate, cam_cfg, *task)
    b = plan_grasps(T_cam_crate @ rot_z(np.pi), cam_cfg, *task)  # the other answer of the perception
    for side in a:
        np.testing.assert_allclose(a[side].grasp, b[side].grasp, atol=1e-9)


def test_crate_turned_by_90_deg_uses_the_other_walls(task):
    crate, params = task
    cam_cfg, _, T_cam_crate, _ = sim_truth(None)
    turned = T_cam_crate @ rot_z(np.pi / 2)
    grasps = plan_grasps(turned, cam_cfg, crate, params)
    T_torso_crate = camera_in_parent(cam_cfg) @ turned
    for g in grasps.values():
        y = (invert(T_torso_crate) @ g.grasp)[1, 3]
        assert abs(y) == pytest.approx(crate.width / 2 - crate.wall / 2)


def test_upside_down_crate_is_refused(task):
    cam_cfg, _, T_cam_crate, _ = sim_truth(None)
    flipped = T_cam_crate @ make_transform(rpy_to_matrix([np.pi, 0.0, 0.0]))
    with pytest.raises(ValueError, match="not upright"):
        plan_grasps(flipped, cam_cfg, *task)


def test_task_config_matches_the_crate_model():
    """config/task.yaml crate = the CAD model of the perception (also rendered by the simulator)."""
    cad = json.loads((PROJECT_ROOT / "perception/crate_model/caisse_info.json").read_text())["params"]
    crate = yaml.safe_load((CONFIG_DIR / "task.yaml").read_text())["crate"]
    np.testing.assert_allclose(crate["top"], [cad["L_top"] / 1000, cad["W_top"] / 1000])
    np.testing.assert_allclose(crate["bottom"], [cad["L_bot"] / 1000, cad["W_bot"] / 1000])
    assert crate["height"] == pytest.approx(cad["H"] / 1000) and crate["wall"] == pytest.approx(cad["t_wall"] / 1000)


def test_simulated_crate_is_generated_from_the_model(tmp_path):
    """sim/mjcf/crate.xml is up to date with tools/crate_to_mjcf.py and the crate model."""
    out = tmp_path / "crate.xml"
    subprocess.run([sys.executable, "tools/crate_to_mjcf.py", "--out", str(out)], cwd=PROJECT_ROOT, check=True,
                   capture_output=True)
    assert out.read_text() == (PROJECT_ROOT / "sim/mjcf/crate.xml").read_text()


def test_crate_frame_is_the_centre_of_the_model(task):
    """The simulated crate body frame is the centre of the outer bounding box (frame of the grasps)."""
    model = load_model(load_robot_config(), load_profile("sim")["sim"])
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    geom = data.geom("crate_visual")
    mesh = model.mesh("crate")
    verts = model.mesh_vert[mesh.vertadr[0]:mesh.vertadr[0] + mesh.vertnum[0]]
    world = verts @ geom.xmat.reshape(3, 3).T + geom.xpos
    body = data.body("crate")
    local = (world - body.xpos) @ body.xmat.reshape(3, 3)
    np.testing.assert_allclose((local.min(axis=0) + local.max(axis=0)) / 2, 0.0, atol=1e-4)
    np.testing.assert_allclose(np.ptp(local, axis=0), [0.238, 0.170, 0.103], atol=1e-4)
