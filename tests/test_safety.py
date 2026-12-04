"""Every stop behaviour documented in bridge.py and scripts/check_arm.py, exercised against the simulator."""

from __future__ import annotations

import contextlib
import os
import queue
import signal
import subprocess
import sys
import threading
import time

import cv2
import numpy as np
import pytest
import zmq
from conftest import TEST_DOMAIN, running_sim, write_profile
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_

from g1d_control.bridge import LowCmdBridge
from g1d_control.camera.robot_stream import RobotStreamCamera
from g1d_control.config import PROJECT_ROOT

RIGHT_ARM = list(range(22, 29))
BACK_TOL = 0.1  # rad: arm back at its start pose


class Script:
    """scripts/check_arm.py in a subprocess, its output readable line by line."""

    def __init__(self, profile: dict, *args: str):
        self.proc = subprocess.Popen([sys.executable, "scripts/check_arm.py", "--profile", profile["_path"], *args],
                                     cwd=PROJECT_ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                     env={**os.environ, "PYTHONUNBUFFERED": "1"})  # lines as they are printed
        self.lines: queue.Queue[str] = queue.Queue()
        self.output: list[str] = []
        threading.Thread(target=lambda: [self.lines.put(line) for line in self.proc.stdout], daemon=True).start()

    def wait_for(self, text: str, timeout: float = 20.0) -> None:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                line = self.lines.get(timeout=0.1)
            except queue.Empty:
                continue
            self.output.append(line)
            if text in line:
                return
        pytest.fail(f"{text!r} not printed:\n{''.join(self.output)}")

    def finish(self, timeout: float = 40.0) -> tuple[int, str]:
        code = self.proc.wait(timeout=timeout)
        time.sleep(0.2)
        while not self.lines.empty():
            self.output.append(self.lines.get())
        return code, "".join(self.output)


class FakeCamera:
    """A colour stream like the robot's (one JPEG per message) that the test can cut."""

    def __init__(self, endpoint: str):
        self.sock = zmq.Context.instance().socket(zmq.PUB)
        self.sock.bind(endpoint)
        self.on = threading.Event()
        self.on.set()
        self.closed = threading.Event()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self) -> None:
        jpeg = cv2.imencode(".jpg", np.zeros((480, 640, 3), np.uint8))[1].tobytes()
        while not self.closed.is_set():
            if self.on.is_set():
                self.sock.send(jpeg)
            time.sleep(0.2)  # a few images per second, like the robot's stream
        self.sock.close()


@pytest.fixture
def at_rest(reader, measure):
    """Start pose of the right arm, after the arm has settled."""
    time.sleep(1.0)
    return measure(RIGHT_ARM)


def assert_back(measure, start: dict[int, float]) -> None:
    now = measure(RIGHT_ARM)
    assert max(abs(now[s] - start[s]) for s in RIGHT_ARM) < BACK_TOL, f"not back at start: {now} vs {start}"


def test_robot_stream_rejects_a_message_that_is_not_a_jpeg():
    sock = zmq.Context.instance().socket(zmq.PUB)
    sock.bind("tcp://127.0.0.1:5588")
    camera = RobotStreamCamera("tcp://127.0.0.1:5588")
    camera.start()
    try:
        end = time.monotonic() + 5.0
        with pytest.raises(RuntimeError, match="not a JPEG"):
            while time.monotonic() < end:  # the subscription takes a moment to be established
                sock.send(b"not an image")
                with contextlib.suppress(TimeoutError):
                    camera.read(timeout=0.1)
    finally:
        camera.stop()
        sock.close()


# ---------------------------------------------------------------------------------------------- bridge
class FrozenReader:
    def __init__(self, value: float):
        self.msg = unitree_hg_msg_dds__LowState_()
        for m in self.msg.motor_state:
            m.q = value

    def wait(self, timeout: float):
        return self.msg

    def latest(self):
        return self.msg, 0.0


@pytest.mark.parametrize("value", [0.0, float("nan")])
def test_bridge_refuses_implausible_state(reader, robot_cfg, value):
    bridge = LowCmdBridge(robot_cfg, send=False, reader=FrozenReader(value))
    with pytest.raises(RuntimeError, match="implausible"):
        bridge.arm()
    with pytest.raises(RuntimeError, match="arm"):
        bridge.start()  # nothing can be published


def test_blocked_arm_freezes_the_command(robot_cfg, reader, measure, at_rest):
    """Swinging the arm forward from rest hits the table: fault, command frozen, way back still possible."""
    bridge = LowCmdBridge(robot_cfg, send=True, reader=reader)  # one rt/lowstate reader per process, as in use
    start = bridge.arm()
    bridge.start()
    try:
        assert not bridge.move_to({22: -1.5}, timeout=10.0)
        assert bridge.fault and "slot" in bridge.fault
        frozen = bridge.published()[22]
        time.sleep(0.5)
        assert bridge.published()[22] == pytest.approx(frozen) and frozen > -1.5
        assert bridge.move_to(start, timeout=10.0, even_after_fault=True)
        time.sleep(1.0)
        assert_back(measure, at_rest)
    finally:
        bridge.stop()


def test_dry_run_bridge_declares_no_writer(robot_cfg, reader):
    """Review v1, item 2: in dry-run no rt/lowcmd writer is declared on the robot's network."""
    assert LowCmdBridge(robot_cfg, send=False, reader=reader)._pub is None


def test_publishing_thread_does_not_burst_after_a_stall(robot_cfg, reader):
    """Review v1, item 1: after a late cycle the thread resumes its period instead of catching up."""
    bridge = LowCmdBridge(robot_cfg, send=False, reader=reader)
    bridge.arm()
    stamps, step = [], bridge._step

    def slow_once():
        stamps.append(time.monotonic())
        if len(stamps) == 50:
            time.sleep(0.1)  # 25 periods late
        step()

    bridge._step = slow_once
    bridge.start()
    time.sleep(0.6)
    bridge.stop()
    after = np.array(stamps[50:]) - (stamps[49] + 0.1)
    assert np.sum(after < 0.02) <= 7, "catch-up burst after the stall"  # 20 ms at 250 Hz: 5 cycles


# ---------------------------------------------------------------------------------------------- check_arm.py
def test_check_arm_dry_run_does_not_move(profile, measure, at_rest):
    script = Script(profile)
    moved = 0.0
    while script.proc.poll() is None:
        now = measure(RIGHT_ARM)
        moved = max(moved, *(abs(now[s] - at_rest[s]) for s in RIGHT_ARM))
        time.sleep(0.1)
    code, out = script.finish()
    assert code == 0 and "dry-run" in out and "waypoint 2/2 reached" in out
    assert moved < 0.1  # the path moves joints by > 1 rad; a released arm still settles by a few 0.01 rad


def test_check_arm_goes_to_the_camera_and_back(profile, measure, at_rest):
    code, out = Script(profile, "--send").finish(timeout=60)
    assert code == 0, out
    assert "waypoint 2/2 reached" in out and "OK: image changed" in out
    time.sleep(1.0)  # motors released at the rest pose
    assert_back(measure, at_rest)


@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM], ids=["ctrl-c", "sigterm"])
def test_check_arm_interrupted_goes_back(profile, measure, at_rest, sig):
    script = Script(profile, "--send")
    script.wait_for("waypoint 1/2 reached")
    script.proc.send_signal(sig)
    code, out = script.finish()
    assert code == 2 and "ABORT" in out and "way back not completed" not in out, out
    assert_back(measure, at_rest)


def test_check_arm_second_interrupt_stops_at_once(profile, measure, at_rest):
    script = Script(profile, "--send")
    script.wait_for("waypoint 1/2 reached")
    script.proc.send_signal(signal.SIGINT)
    script.wait_for("ABORT")
    script.proc.send_signal(signal.SIGINT)
    code, out = script.finish()
    assert code == 2 and "second interrupt: stopping now" in out and "publishing stopped" in out, out
    time.sleep(3.0)  # motors released: the arm falls back towards its rest pose


def test_check_arm_ctrl_c_during_the_way_back_does_not_stop_it(profile, measure, at_rest):
    script = Script(profile, "--send")
    script.wait_for("image changed")  # the normal way back starts
    script.proc.send_signal(signal.SIGINT)
    code, out = script.finish()
    assert code == 0 and "Ctrl-C again to stop publishing now" in out and "second interrupt" not in out, out
    assert_back(measure, at_rest)


def test_check_arm_refuses_a_start_pose_far_from_rest(robot_cfg, reader, profile, measure, at_rest):
    """Another program holds the right wrist 0.5 rad away from rest: check_arm must not publish."""
    holder = LowCmdBridge(robot_cfg, send=True, reader=reader)  # one rt/lowstate reader per process, as in use
    start = holder.arm()
    holder.start()
    try:
        assert holder.move_to({28: start[28] + 0.5}, timeout=5.0)
        time.sleep(0.5)
        code, out = Script(profile, "--send").finish()
        assert code == 1 and "start pose too far from the rest pose" in out, out
        assert measure([28])[28] == pytest.approx(start[28] + 0.5, abs=0.05)  # untouched by check_arm
        assert holder.move_to(start, timeout=5.0)
    finally:
        holder.stop()


def test_check_arm_without_camera_publishes_nothing(tmp_path, measure, at_rest):
    profile = write_profile(tmp_path, TEST_DOMAIN, 5583)  # nobody publishes there
    code, out = Script(profile, "--send").finish()
    assert code == 1 and "nothing published" in out
    assert_back(measure, at_rest)


def test_check_arm_camera_lost_goes_back(tmp_path, measure, at_rest):
    profile = write_profile(tmp_path, TEST_DOMAIN, 5586, depth=False)  # check_arm needs the colour only
    camera = FakeCamera(profile["camera"]["endpoint"])
    try:
        script = Script(profile, "--send")
        script.wait_for("waypoint 1/2 reached")
        camera.on.clear()
        code, out = script.finish()
    finally:
        camera.closed.set()
    assert code == 2 and "camera lost" in out, out
    assert_back(measure, at_rest)


def test_check_arm_robot_silent_holds_then_stops(tmp_path):
    """The robot stops answering: abort, the bridge holds, the way back cannot complete, publishing stops."""
    profile = write_profile(tmp_path, TEST_DOMAIN + 1, 5589)
    with running_sim(profile, tmp_path / "sim.log") as sim:
        script = Script(profile, "--send")
        script.wait_for("waypoint 1/2 reached", timeout=40.0)
        sim.kill()
        code, out = script.finish(timeout=60)
    assert code == 2, out
    assert "robot not responding" in out and "holding the last command" in out
    assert "way back not completed" in out and "publishing stopped" in out


# ---------------------------------------------------------------------------------------------- read-only programs
READ_ONLY = ["scripts/check_connection.py", "scripts/view_camera.py", "scripts/list_cameras.py",
             "scripts/locate_crate.py", "src/g1d_control/localization.py"]
PUBLISHING = ("ChannelPublisher", "LowCmdBridge", "LowCmd_")


@pytest.mark.parametrize("script", READ_ONLY)
def test_read_only_scripts_cannot_publish(script):
    source = (PROJECT_ROOT / script).read_text()
    assert not [name for name in PUBLISHING if name in source]


@pytest.mark.parametrize("script", ["scripts/locate_crate.py", "src/g1d_control/localization.py",
                                    "src/g1d_control/camera/robot_stream.py"])
def test_localization_opens_no_dds_at_all(script):
    source = (PROJECT_ROOT / script).read_text()
    assert "unitree_sdk2py" not in source and "init_dds" not in source and "bridge" not in source


def test_check_connection_passes_on_the_simulator(profile, measure, at_rest):
    out = subprocess.run([sys.executable, "scripts/check_connection.py", "--profile", profile["_path"]],
                         cwd=PROJECT_ROOT, capture_output=True, text=True, timeout=60)
    assert out.returncode == 0 and "ALL CHECKS PASSED" in out.stdout and "FAIL" not in out.stdout, out.stdout
    assert_back(measure, at_rest)  # nothing moved


def test_check_connection_fails_without_robot(tmp_path):
    profile = write_profile(tmp_path, TEST_DOMAIN + 2, 5592)  # no simulator there
    out = subprocess.run([sys.executable, "scripts/check_connection.py", "--profile", profile["_path"]],
                         cwd=PROJECT_ROOT, capture_output=True, text=True, timeout=60)
    assert out.returncode == 1 and "FAIL" in out.stdout
