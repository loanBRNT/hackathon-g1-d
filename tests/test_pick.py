"""Arm kinematics, gravity compensation, pick planning against the simulator, and the pick end to end."""

from __future__ import annotations

import re
import subprocess
import sys
import time

import mujoco
import numpy as np
import pytest
import yaml
from conftest import TEST_DOMAIN, running_sim, write_profile
from test_localization import service_running

from g1d_control.config import CONFIG_DIR, PROJECT_ROOT, load_profile, load_robot_config, motors
from g1d_control.grasp import load_task, plan_grasps
from g1d_control.pick import arm_chains, outside_window, plan_pick, plan_release
from g1d_control.transforms import camera_in_parent, invert, make_transform, rpy_to_matrix
from g1d_sim.model import load_model, reset

ARMS = {"left": range(15, 22), "right": range(22, 29)}


@pytest.fixture(scope="module")
def setup():
    robot_cfg = load_robot_config()
    m = motors(robot_cfg)
    profile = load_profile("sim")
    model = load_model(robot_cfg, profile["sim"])
    data = mujoco.MjData(model)
    reset(model, data, robot_cfg, profile["sim"])
    return robot_cfg, m, arm_chains(robot_cfg, m), model, data, profile


def set_arm(model, data, m, slots, q):
    for s, v in zip(slots, q, strict=True):
        data.qpos[model.joint(m[s].joint).qposadr[0]] = v


@pytest.mark.parametrize("side", ARMS)
def test_kinematics_and_gravity_match_the_simulator(setup, side):
    robot_cfg, m, chains, model, data, _ = setup
    q0, rng = data.qpos.copy(), np.random.default_rng(3)
    for _ in range(5):
        q = rng.uniform(chains[side].lower * 0.7, chains[side].upper * 0.7)
        set_arm(model, data, m, ARMS[side], q)
        data.qvel[:] = 0
        mujoco.mj_forward(model, data)
        torso, tcp = data.body("torso_link"), data.site(f"{side}_tcp")
        T = invert(make_transform(torso.xmat.reshape(3, 3), torso.xpos)) @ make_transform(tcp.xmat.reshape(3, 3),
                                                                                          tcp.xpos)
        np.testing.assert_allclose(chains[side].fk(q), T, atol=1e-5)
        bias = [data.qfrc_bias[model.joint(m[s].joint).dofadr[0]] for s in ARMS[side]]
        np.testing.assert_allclose(chains[side].gravity_torques(q), bias, atol=1e-3)
        seed = q + rng.uniform(-0.3, 0.3, 7)  # as used by the plan: each target from a nearby solution
        q_ik, ep, er = chains[side].ik(chains[side].fk(q), seed)
        assert ep < 1e-3 and er < np.radians(0.2)
    data.qpos[:] = q0


def crate_in_torso(model, data):
    torso, crate = data.body("torso_link"), data.body("crate")
    return invert(make_transform(torso.xmat.reshape(3, 3), torso.xpos)) @ make_transform(crate.xmat.reshape(3, 3),
                                                                                         crate.xpos)


def test_plan_touches_nothing_before_closing_and_stays_above_the_table(setup):
    """Kinematic sweep of the planned path: no contact with the crate before the jaws close, arms >= 5 cm above
    the table top (the crate only rises by lift_height)."""
    robot_cfg, m, chains, model, data, _ = setup
    cfg = yaml.safe_load((CONFIG_DIR / "pick.yaml").read_text())
    crate, params = load_task(yaml.safe_load((CONFIG_DIR / "task.yaml").read_text()))
    T_cam = invert(camera_in_parent(robot_cfg["camera"])) @ crate_in_torso(model, data)
    start = {s: 5.2 if m[s].gripper else 0.0 for s in m}
    for side, arm in robot_cfg["kinematics"]["arms"].items():
        start.update(zip(arm["slots"], cfg["expected_start"][side], strict=True))
    grasps = plan_grasps(T_cam, robot_cfg["camera"], crate, params)
    pick = plan_pick(chains, grasps, start, robot_cfg, cfg)
    path = pick + plan_release(chains, grasps, pick[-1], start, robot_cfg, cfg)
    q0, crate_id, table_id = data.qpos.copy(), model.body("crate").id, model.body("table").id
    table_x = [g for g in range(model.ngeom) if model.geom(g).name == "table_top"][0]
    links = [model.body(f"{s}_{n}").id for s in ARMS
             for n in ("elbow_link", "wrist_yaw_link", "dex1_base_link", "dex1_finger_link_1", "dex1_camera_link")]
    for wp in path:
        data.qpos[:] = q0
        for s, v in {**wp.desired, **{s: q for s, q in wp.targets.items() if m[s].gripper}}.items():
            joint = m[s].joint
            data.qpos[model.joint(joint).qposadr[0]] = v * 0.041 / 5.2 if m[s].gripper else v
            if m[s].gripper:
                data.qpos[model.joint(joint.replace("_1", "_2")).qposadr[0]] = v * 0.041 / 5.2
        mujoco.mj_forward(model, data)
        if wp.label in ("side", "above", "approach", "descend"):
            for c in data.contact[:data.ncon]:
                bodies = {model.geom_bodyid[c.geom1], model.geom_bodyid[c.geom2]}
                assert crate_id not in bodies or table_id in bodies, f"{wp.label}: gripper touches the crate"
        top = data.geom_xpos[table_x][2] + model.geom_size[table_x][2]
        x_table, half = data.geom_xpos[table_x][0], model.geom_size[table_x][0]
        lo, hi = x_table - half, x_table + half
        for b in links:
            if lo < data.xpos[b][0] < hi:
                assert data.xpos[b][2] > top + 0.05, f"{wp.label}: {model.body(b).name} too close to the table"
    data.qpos[:] = q0


def test_crate_window():
    window = yaml.safe_load((CONFIG_DIR / "pick.yaml").read_text())["crate_window"]
    def pose(x, y=0.0, yaw_deg=90.0):
        return make_transform(rpy_to_matrix([0, 0, np.radians(yaw_deg)]), (x, y, -0.07))
    assert outside_window(pose(0.415), window) is None
    assert outside_window(pose(0.415, yaw_deg=-85), window) is None  # crate symmetric: +-180 deg
    assert "move it closer" in outside_window(pose(0.47), window)
    assert "move it away" in outside_window(pose(0.36), window)
    assert "lateral" in outside_window(pose(0.415, y=0.06), window)
    assert "turned" in outside_window(pose(0.415, yaw_deg=110), window)


@pytest.mark.skipif(not service_running(), reason="pose service not running (perception/README.md)")
def test_pick_lifts_the_crate_end_to_end(tmp_path):
    """Simulated robot: localisation, plan, motion through DDS; the simulator's ground truth says the crate rose."""
    profile = write_profile(tmp_path, TEST_DOMAIN + 3, 5570)
    log = tmp_path / "sim.log"
    with running_sim(profile, log):
        out = subprocess.run([sys.executable, "scripts/pick_crate.py", "--profile", profile["_path"], "--send"],
                             cwd=PROJECT_ROOT, capture_output=True, text=True, timeout=180)
        time.sleep(1.5)  # one more status line of the simulator
    assert out.returncode == 0, out.stdout + out.stderr
    assert "release done" in out.stdout and "retreat done" in out.stdout
    lifts = [float(v) for v in re.findall(r"crate_lift_mm=(-?\d+)", log.read_text())]
    assert max(lifts) > 40, f"crate lifted by {max(lifts)} mm only"
