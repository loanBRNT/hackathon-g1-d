"""Crate localisation: robot depth stream format, client <-> pose service protocol, end to end against the
simulator's ground truth (only when the pose service runs, see perception/README.md)."""

from __future__ import annotations

import json
import subprocess
import sys
import threading
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, HTTPServer

import mujoco
import numpy as np
import pytest
import yaml
import zstandard

from g1d_control.camera.base import RgbdCamera, RgbdFrame
from g1d_control.camera.robot_stream import DEPTH_HEADER, decode_depth
from g1d_control.config import CONFIG_DIR, PROJECT_ROOT, load_robot_config
from g1d_control.grasp import load_task, plan_grasps
from g1d_control.localization import PoseServiceClient, capture_rgbd
from g1d_control.transforms import camera_in_parent, invert, make_transform
from g1d_sim.model import load_model, reset

sys.path.insert(0, str(PROJECT_ROOT / "perception/pose_service"))
from pose_service import decode_request  # noqa: E402  (no GPU needed)

SERVICE = "http://127.0.0.1:8080"


def test_depth_stream_format_of_teleimager():
    """Encoded as teleimager's DepthPacket.encode (header + zstd.compress(z16, 3)), decoded by our camera."""
    z16 = np.arange(48 * 64, dtype=np.uint16).reshape(48, 64)
    message = DEPTH_HEADER.pack(64, 48, 0.001) + zstandard.compress(z16.tobytes(), 3)
    depth = decode_depth(message)
    assert depth.shape == (48, 64) and depth.dtype == np.float32
    np.testing.assert_allclose(depth, z16 * np.float32(0.001))


class FakeCamera(RgbdCamera):
    def __init__(self, depths):
        self.depths = iter(depths)

    def start(self):
        pass

    def stop(self):
        pass

    def read(self, timeout=1.0):
        return RgbdFrame(0.0, np.zeros((2, 2, 3), np.uint8), next(self.depths), np.eye(3))


def test_capture_takes_the_median_depth_and_ignores_holes():
    d = [np.array([[1.0, 0.0], [2.0, 0.0]], np.float32), np.array([[1.2, 0.0], [0.0, 0.0]], np.float32),
         np.array([[1.1, 0.0], [2.2, 0.0]], np.float32)]
    frame = capture_rgbd(FakeCamera(d), n_depth=3)
    np.testing.assert_allclose(frame.depth, [[1.1, 0.0], [2.1, 0.0]], atol=1e-6)


def test_client_and_service_speak_the_same_protocol():
    """The client's body is decoded by the service's own decoder; the service's JSON is parsed back."""
    received = {}
    T = make_transform(t=(0.1, -0.2, 0.5))

    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):  # noqa: N802
            rgb, depth, K, mask = decode_request(self.rfile.read(int(self.headers["Content-Length"])))
            received.update(rgb=rgb, depth=depth, K=K, mask=mask)
            data = json.dumps({"ok": True, "error": None, "T_cam_crate": T.tolist(), "quality": {"mask_iou": 0.9},
                               "warnings": []}).encode()
            self.send_response(200)
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def log_message(self, *args):
            pass

    server = HTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=server.handle_request, daemon=True).start()
    rgb = np.random.default_rng(0).integers(0, 255, (48, 64, 3), dtype=np.uint8)
    depth = np.full((48, 64), 0.734, np.float32)
    K = np.array([[60.0, 0, 32], [0, 60.0, 24], [0, 0, 1]])
    result = PoseServiceClient(f"http://127.0.0.1:{server.server_port}").localize(RgbdFrame(0.0, rgb, depth, K))
    server.server_close()
    assert result.ok and result.quality == {"mask_iou": 0.9}
    np.testing.assert_allclose(result.T_cam_crate, T)
    np.testing.assert_array_equal(received["rgb"], rgb)
    np.testing.assert_allclose(received["depth"], 0.734, atol=1e-6)  # millimetre quantisation
    np.testing.assert_allclose(received["K"], K)
    assert received["mask"] is None


def service_running() -> bool:
    try:
        return PoseServiceClient(SERVICE).health().get("ok", False)
    except (urllib.error.URLError, OSError):
        return False


@pytest.mark.skipif(not service_running(), reason=f"pose service not running at {SERVICE} (perception/README.md)")
def test_locate_crate_end_to_end(sim, profile, reader):
    """Simulated robot streams -> pose service (FoundationPose) -> crate and grasps vs the simulator's truth."""
    out = subprocess.run([sys.executable, "scripts/locate_crate.py", "--profile", profile["_path"]], cwd=PROJECT_ROOT,
                         capture_output=True, text=True, timeout=120)
    assert out.returncode == 0, out.stdout + out.stderr
    report = json.loads((PROJECT_ROOT / "outputs/locate_crate/result.json").read_text())

    robot_cfg = load_robot_config()
    model = load_model(robot_cfg, profile["sim"])
    data = mujoco.MjData(model)
    reset(model, data, robot_cfg, profile["sim"])  # the crate has not moved: static scene
    torso, crate = data.body(robot_cfg["camera"]["parent"]), data.body("crate")
    T_truth = invert(make_transform(torso.xmat.reshape(3, 3), torso.xpos)) @ make_transform(
        crate.xmat.reshape(3, 3), crate.xpos)
    T_est = np.asarray(report["T_torso_crate"])
    assert np.linalg.norm(T_est[:3, 3] - T_truth[:3, 3]) < 0.015
    cos = (np.trace(T_truth[:3, :3].T @ T_est[:3, :3]) - 1) / 2
    cos_flip = (np.trace(np.diag([-1.0, -1.0, 1.0]) @ T_truth[:3, :3].T @ T_est[:3, :3]) - 1) / 2  # 180 deg about z
    assert np.degrees(np.arccos(np.clip(max(cos, cos_flip), -1, 1))) < 3.0

    crate_model, params = load_task(yaml.safe_load((CONFIG_DIR / "task.yaml").read_text()))
    T_cam_truth = invert(camera_in_parent(robot_cfg["camera"])) @ T_truth
    expected = plan_grasps(T_cam_truth, robot_cfg["camera"], crate_model, params)
    for side, grasp in expected.items():
        got = np.asarray(report["grasps"][side]["T_torso_grasp"])
        assert np.linalg.norm(got[:3, 3] - grasp.grasp[:3, 3]) < 0.015, side
