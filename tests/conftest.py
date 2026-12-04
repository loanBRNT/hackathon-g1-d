"""Shared fixtures: one simulator per test session, on its own DDS domain and camera port (not those of
config/sim.yaml), so the tests do not interfere with a simulator you may have running."""

from __future__ import annotations

import contextlib
import os
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

from g1d_control.bridge import LowStateReader
from g1d_control.config import PROJECT_ROOT, load_profile, load_robot_config
from g1d_control.dds import init_dds

TEST_DOMAIN = 42
TEST_PORT = 5580  # camera streams of the session simulator: port (JPEG), port + 1 (depth, zstd), port + 2 (RGB-D)


def write_profile(directory: Path, domain: int, port: int, depth: bool = True) -> dict:
    """Sim profile on `domain`; camera streams on port (JPEG), port + 1 (depth, zstd), port + 2 (RGB-D)."""
    prof = load_profile("sim")
    prof["dds"]["domain"] = domain
    prof["camera"]["endpoint"] = prof["sim"]["streams"]["color_jpeg"] = f"tcp://127.0.0.1:{port}"
    prof["camera"]["depth_endpoint"] = prof["sim"]["streams"]["depth_zstd"] = f"tcp://127.0.0.1:{port + 1}"
    prof["sim"]["streams"]["rgbd"] = f"tcp://127.0.0.1:{port + 2}"
    if not depth:
        del prof["camera"]["depth_endpoint"]
    path = directory / f"sim_{domain}_{port}.yaml"
    path.write_text(yaml.safe_dump(prof))
    return {**prof, "_path": str(path)}


@contextlib.contextmanager
def running_sim(profile: dict, log: Path):
    with open(log, "w") as out:
        proc = subprocess.Popen([sys.executable, "-m", "g1d_sim", "--profile", profile["_path"]], cwd=PROJECT_ROOT,
                                env={**os.environ, "MUJOCO_GL": "egl"}, stdout=out, stderr=subprocess.STDOUT)
        try:
            yield proc
        finally:
            proc.terminate()
            try:
                proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                proc.kill()


@pytest.fixture(scope="session")
def robot_cfg():
    return load_robot_config()


@pytest.fixture(scope="session")
def profile(tmp_path_factory):
    return write_profile(tmp_path_factory.mktemp("profiles"), TEST_DOMAIN, TEST_PORT)


@pytest.fixture(scope="session")
def sim(profile, tmp_path_factory):
    log = tmp_path_factory.mktemp("sim") / "sim.log"
    with running_sim(profile, log) as proc:
        proc.log = log
        yield proc


@pytest.fixture(scope="session")
def reader(sim, profile, robot_cfg):
    init_dds(profile)
    r = LowStateReader(robot_cfg)
    try:
        r.wait(timeout=20.0)  # simulator start-up (mesh loading)
    except TimeoutError:
        pytest.fail("no rt/lowstate from the simulator:\n" + sim.log.read_text())
    return r


@pytest.fixture
def measure(reader):
    """measure(slots) -> {slot: measured position} from the latest rt/lowstate."""
    def _measure(slots) -> dict[int, float]:
        msg, age = reader.latest()
        assert age < 0.1, "rt/lowstate is stale"
        return {s: float(msg.motor_state[s].q) for s in slots}
    return _measure
