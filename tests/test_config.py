"""Static checks: configuration vs Innocate's rules, URDF and MJCF. No DDS, no simulator running."""

from __future__ import annotations

import re

import mujoco
import numpy as np
import pytest

from g1d_control.camera.realsense import DeviceInfo, select_device
from g1d_control.camera.sim_stream import decode_frame, encode_frame
from g1d_control.config import PROJECT_ROOT, default_gains, load_profile, load_robot_config, motors
from g1d_control.dds import init_dds
from g1d_sim.model import load_model, slot_table

ARM = ["shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw"]
# Reference values copied from Innocate's example bridge (exemple_pont_g1d.py, gains(), BORNES, VITESSE_MAX).
INNOCATE_BOUNDS = {19: (-1.9, 1.9), 20: (-1.5, 1.5), 21: (-1.5, 1.5),
                   26: (-1.9, 1.9), 27: (-1.5, 1.5), 28: (-1.5, 1.5),
                   31: (0.0, 5.2), 33: (0.0, 5.2)}
INNOCATE_MAX_SPEED = {19: 1.0, 20: 1.0, 21: 1.0, 26: 1.0, 27: 1.0, 28: 1.0, 31: 2.0, 33: 2.0}


def innocate_gains(i: int) -> tuple[float, float]:
    """(kp, kd) of slot i in Innocate's example bridge."""
    if i in (31, 33):
        return 5.0, 0.05
    if i == 12:
        return 180.0, 2.6
    if i in (19, 20, 21, 26, 27, 28):
        return 40.0, 1.5
    if i in (4, 10, 15, 16, 17, 18, 22, 23, 24, 25):
        return 80.0, 3.0
    return 300.0, 3.0


@pytest.fixture(scope="module")
def cfg():
    return load_robot_config()


def test_slot_numbering_matches_innocate(cfg):
    m = motors(cfg)
    assert [m[s].joint for s in range(15, 22)] == [f"left_{j}_joint" for j in ARM]
    assert [m[s].joint for s in range(22, 29)] == [f"right_{j}_joint" for j in ARM]
    assert m[12].joint == "torso_Joint"  # waist yaw
    assert m[31].joint.startswith("left_dex1") and m[33].joint.startswith("right_dex1")
    assert m[31].gripper and m[33].gripper
    assert set(m) == {12, *range(15, 29), 31, 33}, "only arms, waist yaw and grippers may be driven"


def test_gains_and_bounds_are_innocates(cfg):
    for slot in range(35):
        assert default_gains(cfg, slot) == innocate_gains(slot), f"slot {slot}"
    m = motors(cfg)
    for slot, (lo, hi) in INNOCATE_BOUNDS.items():
        assert (m[slot].lower, m[slot].upper) == (lo, hi)
        assert m[slot].max_speed == INNOCATE_MAX_SPEED[slot]
    assert m[31].upper == m[33].upper == 5.2


def test_limits_inside_urdf(cfg):
    urdf = (PROJECT_ROOT / "assets/g1_d_description/g1_d_with_dex1_1.urdf").read_text()
    for motor in motors(cfg).values():
        if motor.gripper:
            continue
        lim = re.search(rf'<joint name="{motor.joint}".*?<limit ([^/]*)/>', urdf, re.S).group(1)
        lo, hi = (float(re.search(rf'{k}="([^"]+)"', lim).group(1)) for k in ("lower", "upper"))
        assert lo <= motor.lower < motor.upper <= hi, motor.joint


def test_mjcf_matches_config(cfg):
    profile = load_profile("sim")
    model = load_model(cfg, profile["sim"])
    table = slot_table(model, cfg)  # raises if an actuator drives the wrong joint
    assert set(table) == set(motors(cfg))
    ratio = cfg["gripper"]["finger_open"] / cfg["gripper"]["motor_open"]
    assert table[31].gear == pytest.approx(1 / ratio, rel=1e-4)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    assert model.camera("d435_color").bodyid[0] == model.body(cfg["camera"]["parent"]).id


def test_profiles_never_mix_sim_and_robot():
    sim, real = load_profile("sim"), load_profile("real")
    assert sim["dds"]["domain"] != 0 and sim["dds"]["interface"] == "lo"
    assert real["dds"]["domain"] == 0
    with pytest.raises(RuntimeError):
        init_dds(real)  # the robot needs allow_real=True
    bad = {**sim, "dds": {"domain": 0, "interface": "lo"}}
    with pytest.raises(RuntimeError):
        init_dds(bad)
    bad = {**sim, "dds": {"domain": 1, "interface": "eth0"}}
    with pytest.raises(RuntimeError):
        init_dds(bad)


def test_realsense_selection():
    devs = [DeviceInfo("111", "D435I", "/sys/devices/x/usb2/2-1/2-1.3/video0", "3.2", "5.16"),
            DeviceInfo("222", "D435I", "/sys/devices/x/usb2/2-2/2-2:1.0/video4", "2.1", "5.16")]
    assert select_device(devs, serial="222").serial == "222"
    assert select_device(devs, usb_port="2-1.3").serial == "111"
    assert select_device(devs[:1]).serial == "111"
    with pytest.raises(RuntimeError, match="2 matching"):
        select_device(devs)
    with pytest.raises(RuntimeError, match="0 matching"):
        select_device(devs, serial="999")
    with pytest.raises(RuntimeError, match="none"):
        select_device([])


def test_frame_wire_format_roundtrip():
    rng = np.random.default_rng(0)
    color = rng.integers(0, 255, (48, 64, 3), dtype=np.uint8)
    depth = rng.uniform(0.3, 3.0, (48, 64)).astype(np.float32)
    depth[0, 0] = 0.0
    K = np.array([[61.5, 0, 32], [0, 61.5, 24], [0, 0, 1]])
    f = decode_frame(encode_frame(1.5, 7, color, depth, K, 0.001))
    assert f.frame_id == 7 and f.stamp == 1.5
    np.testing.assert_array_equal(f.color, color)
    np.testing.assert_allclose(f.depth, depth, atol=0.0005 + 1e-6)  # z16 quantisation, like the D435i
    assert f.depth[0, 0] == 0.0
    np.testing.assert_allclose(f.K, K)
