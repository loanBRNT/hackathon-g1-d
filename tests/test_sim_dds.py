"""End-to-end with the simulator in another process, over DDS + TCP, exactly like with the robot."""

from __future__ import annotations

import time

import numpy as np
import pytest
from unitree_sdk2py.core.channel import ChannelPublisher
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_
from unitree_sdk2py.utils.crc import CRC

from g1d_control.bridge import LowCmdBridge
from g1d_control.camera import make_camera
from g1d_control.camera.sim_stream import SimStreamCamera
from g1d_control.config import motors

SETTLE_TOL = 0.02  # rad


def test_lowstate_like_the_robot(reader, robot_cfg, measure):
    n0 = reader.count
    time.sleep(1.0)
    rate = reader.count - n0
    assert rate > 400, f"rt/lowstate at {rate} Hz, expected ~500"
    msg, _ = reader.latest()
    assert CRC().Crc(msg) == msg.crc
    assert msg.mode_machine != 0
    q = measure(motors(robot_cfg))
    # Plausible, whatever the previous tests left (motors released): within the limits, not 0 everywhere.
    m = motors(robot_cfg)
    assert all(m[s].lower - 0.2 <= v <= m[s].upper + 0.2 for s, v in q.items()) and any(v != 0 for v in q.values())


def test_bad_crc_is_ignored(reader, robot_cfg, measure):
    """A corrupted rt/lowcmd must not move anything (the robot drops it too)."""
    before = measure(motors(robot_cfg))
    pub = ChannelPublisher(robot_cfg["dds"]["lowcmd_topic"], LowCmd_)
    pub.Init()
    msg = unitree_hg_msg_dds__LowCmd_()
    for i in range(35):
        msg.motor_cmd[i].mode = 1
        msg.motor_cmd[i].kp, msg.motor_cmd[i].kd = 40.0, 1.5
    msg.motor_cmd[28].q = before[28] + 0.4
    msg.crc = CRC().Crc(msg) ^ 0x1
    for _ in range(100):
        pub.Write(msg)
        time.sleep(0.004)
    time.sleep(0.3)
    after = measure(motors(robot_cfg))
    assert all(abs(after[s] - before[s]) < SETTLE_TOL for s in before), "bad CRC command was applied"


def test_bridge_dry_run_publishes_nothing(reader, robot_cfg, measure):
    bridge = LowCmdBridge(robot_cfg, send=False, reader=reader)
    start = bridge.arm()
    bridge.start()
    bridge.set_targets({28: start[28] + 0.3})
    time.sleep(1.0)
    bridge.stop()
    assert bridge.published()[28] > start[28] + 0.2  # it computed the motion ...
    assert abs(measure([28])[28] - start[28]) < SETTLE_TOL  # ... but sent nothing


def test_bridge_holds_the_measured_pose(reader, robot_cfg, measure):
    bridge = LowCmdBridge(robot_cfg, send=True, reader=reader)
    start = bridge.arm()
    bridge.start()
    time.sleep(2.0)
    q = measure(start)
    reached = bridge.move_to(start, timeout=5.0)
    bridge.stop()
    assert reached
    assert bridge.worst_period_s < 0.02, f"publishing thread stalled {bridge.worst_period_s * 1000:.0f} ms"
    drift = {s: abs(q[s] - start[s]) for s in start}
    assert max(drift.values()) < SETTLE_TOL, f"pose not held: {drift}"


def test_lowcmd_is_followed_rate_limited(reader, robot_cfg, measure):
    """Simulation only: a small wrist target is reached at the bridge's speed limit, then back."""
    bridge = LowCmdBridge(robot_cfg, send=True, reader=reader)
    start = bridge.arm()
    bridge.start()
    try:
        bridge.set_targets({28: start[28] + 0.2})  # right wrist yaw, 1 rad/s max -> 0.2 s
        time.sleep(0.1)
        assert abs(bridge.published()[28] - start[28]) < 0.15  # rate limited
        time.sleep(1.4)
        assert measure([28])[28] == pytest.approx(start[28] + 0.2, abs=0.03)
        assert bridge.move_to(start, timeout=5.0)
        time.sleep(1.0)
        assert measure([28])[28] == pytest.approx(start[28], abs=0.03)
    finally:
        bridge.stop()


def read_for(camera, seconds: float) -> list:
    frames = [camera.read(timeout=10.0)]
    t0 = time.monotonic()
    while time.monotonic() - t0 < seconds:
        frames.append(camera.read(timeout=1.0))
    return frames


def test_camera_stream_like_the_robot(sim, profile, robot_cfg):
    """The profile's camera: JPEG colour and zstd depth streams, like the robot's teleimager."""
    cam_cfg = robot_cfg["camera"]
    with make_camera(profile, robot_cfg) as cam:
        frames = read_for(cam, 1.0)
    f = frames[-1]
    assert f.source.startswith("robot_stream:")
    assert f.color.shape == (cam_cfg["height"], cam_cfg["width"], 3) and f.color.dtype == np.uint8
    assert f.depth.shape == f.color.shape[:2] and f.depth.dtype == np.float32  # aligned to colour
    assert f.K[0, 0] == pytest.approx(cam_cfg["intrinsics"]["fx"])
    assert 20 <= len(frames) <= 40, f"{len(frames)} frames in 1 s, expected ~30"


def test_rgbd_stream(sim, profile, robot_cfg):
    """Colour + depth stream of the simulator (development)."""
    cam_cfg = robot_cfg["camera"]
    with SimStreamCamera(profile["sim"]["streams"]["rgbd"]) as cam:
        frames = read_for(cam, 1.0)
    f = frames[-1]
    assert f.depth.shape == (cam_cfg["height"], cam_cfg["width"]) and f.depth.dtype == np.float32
    assert f.K[0, 0] == pytest.approx(cam_cfg["intrinsics"]["fx"])
    assert all(b.frame_id > a.frame_id for a, b in zip(frames, frames[1:], strict=False))
    valid = f.depth[f.depth > 0]
    assert valid.size > 0.5 * f.depth.size
    lo, hi = cam_cfg["depth_range"]
    assert valid.min() >= lo - 0.01 and valid.max() <= hi + 0.01
    h, w = f.depth.shape
    centre = f.depth[h // 2 - 5:h // 2 + 5, w // 2 - 5:w // 2 + 5]
    assert 0.3 < np.median(centre[centre > 0]) < 1.5  # the table / crate in front of the robot
