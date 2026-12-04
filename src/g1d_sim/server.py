"""Simulated G1-D that behaves like the real one on the network.

  * publishes rt/lowstate (unitree_hg LowState_, CRC set) at 500 Hz, same slot numbers as the robot
  * receives rt/lowcmd (unitree_hg LowCmd_): CRC checked (bad messages dropped, like the robot), then
    every slot of config/robot.yaml follows  tau = kp (q* - q) + kd (dq* - dq) + tau_ff  with the gains of
    the message (mode 0 = motor off)
  * before the first rt/lowcmd, or when it stops for lowcmd_timeout_s: idle (hold the pose, or motors off)
  * publishes the camera at camera_fps: JPEG per message like the robot's teleimager colour stream, and
    colour + aligned depth (z16) for development, plus the depth stream in teleimager's format
Only runs with a `sim` profile: DDS domain != 0 on `lo`.
"""

from __future__ import annotations

import threading
import time
from typing import Any

import cv2
import mujoco
import numpy as np
import zmq
import zstandard
from unitree_sdk2py.core.channel import ChannelPublisher, ChannelSubscriber
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
from unitree_sdk2py.utils.crc import CRC

from g1d_control.camera.robot_stream import DEPTH_HEADER
from g1d_control.camera.sim_stream import encode_frame
from g1d_control.config import default_gains
from g1d_control.dds import init_dds

from .model import CAMERA, camera_intrinsics, load_model, reset, slot_table

MODE_MACHINE = 5  # value reported in rt/lowstate (copied back by the bridges); arbitrary in simulation


class SimServer:
    def __init__(self, robot_cfg: dict[str, Any], profile: dict[str, Any], *, viewer: bool = False, seed: int = 0):
        if profile["target"] != "sim":
            raise RuntimeError("the simulator only runs with a 'sim' profile")
        self.robot_cfg, self.profile, self.sim_cfg = robot_cfg, profile, profile["sim"]
        self.model = load_model(robot_cfg, self.sim_cfg)
        self.data = mujoco.MjData(self.model)
        reset(self.model, self.data, robot_cfg, self.sim_cfg)
        self.slots = slot_table(self.model, robot_cfg)
        self.n_motors = int(robot_cfg["dds"]["num_motors"])
        self._rng = np.random.default_rng(seed)
        self._lock = threading.Lock()   # guards self.data
        self._cmd_lock = threading.Lock()
        self._running = False
        self._threads: list[threading.Thread] = []
        self._viewer = None
        self._want_viewer = viewer

        # Latest valid rt/lowcmd, as arrays over the 35 slots.
        self._cmd: dict[str, np.ndarray] | None = None
        self._cmd_stamp = -np.inf
        self._cmd_active = False
        self._idle_pose = {s: self.data.qpos[t.qposadr] * t.gear for s, t in self.slots.items()}
        self.stats = {"lowcmd_ok": 0, "lowcmd_bad_crc": 0, "lowstate_sent": 0, "frames_sent": 0, "crate_lift_mm": 0.0}
        self._crate_z0 = float(self.data.body("crate").xpos[2])

        init_dds(profile)
        self._crc = CRC()
        self._state = unitree_hg_msg_dds__LowState_()
        self._state.mode_machine = MODE_MACHINE
        self._state_pub = ChannelPublisher(robot_cfg["dds"]["lowstate_topic"], LowState_)
        self._state_pub.Init()
        self._cmd_sub = ChannelSubscriber(robot_cfg["dds"]["lowcmd_topic"], LowCmd_)
        self._cmd_sub.Init(self._on_lowcmd, 10)

        streams = self.sim_cfg["streams"]
        self._zmq = self._publisher(streams["rgbd"])         # colour + depth (camera source `sim`)
        self._jpeg = self._publisher(streams["color_jpeg"])  # like the robot's teleimager colour stream
        self._depth = self._publisher(streams["depth_zstd"])  # like its depth stream (aligned to colour)
        self._zstd = zstandard.ZstdCompressor(level=3)

    @staticmethod
    def _publisher(endpoint: str) -> zmq.Socket:
        sock = zmq.Context.instance().socket(zmq.PUB)
        sock.setsockopt(zmq.SNDHWM, 2)
        sock.setsockopt(zmq.LINGER, 0)
        sock.bind(endpoint)
        return sock

    # ------------------------------------------------------------------ rt/lowcmd
    def _on_lowcmd(self, msg: LowCmd_) -> None:
        if self._crc.Crc(msg) != msg.crc:
            self.stats["lowcmd_bad_crc"] += 1
            return
        mc = msg.motor_cmd
        cmd = {k: np.array([getattr(mc[i], k) for i in range(self.n_motors)], float)
               for k in ("mode", "q", "dq", "tau", "kp", "kd")}
        with self._cmd_lock:
            self._cmd, self._cmd_stamp = cmd, time.monotonic()
        self.stats["lowcmd_ok"] += 1

    def _apply_motor_commands(self) -> None:
        """Write the PD of every slot into its affine actuator (called with self._lock held)."""
        m, d = self.model, self.data
        with self._cmd_lock:
            cmd, age = self._cmd, time.monotonic() - self._cmd_stamp
        active = cmd is not None and age < float(self.sim_cfg["lowcmd_timeout_s"])
        if active != self._cmd_active:
            self._cmd_active = active
            if not active:  # entering idle: hold where we are
                self._idle_pose = {s: d.qpos[t.qposadr] * t.gear for s, t in self.slots.items()}
            state = "received: motors follow it" if active else f"absent: idle ({self.sim_cfg['idle']})"
            print(f"[sim] rt/lowcmd {state}", flush=True)
        for s, t in self.slots.items():
            if active:
                on = cmd["mode"][s] != 0
                kp, kd = (cmd["kp"][s], cmd["kd"][s]) if on else (0.0, 0.0)
                q, ff = cmd["q"][s], (cmd["kd"][s] * cmd["dq"][s] + cmd["tau"][s]) if on else 0.0
            elif self.sim_cfg["idle"] == "hold":
                (kp, kd), q, ff = default_gains(self.robot_cfg, s), self._idle_pose[s], 0.0
            else:
                kp = kd = q = ff = 0.0
            m.actuator_gainprm[t.actuator, 0] = kp
            m.actuator_biasprm[t.actuator, :3] = (ff, -kp, -kd)
            d.ctrl[t.actuator] = q

    # ------------------------------------------------------------------ rt/lowstate
    def _publish_lowstate(self) -> None:
        d, st = self.data, self._state
        with self._lock:
            for s, t in self.slots.items():
                ms = st.motor_state[s]
                ms.mode = 1
                ms.q = float(d.qpos[t.qposadr] * t.gear)
                ms.dq = float(d.qvel[t.dofadr] * t.gear)
                ms.tau_est = float(d.actuator_force[t.actuator])
            torso = d.body(self.robot_cfg["camera"]["parent"])
            st.imu_state.quaternion = [float(v) for v in torso.xquat]  # w, x, y, z
            st.tick = int(d.time * 1000) & 0xFFFFFFFF
        st.crc = self._crc.Crc(st)
        self._state_pub.Write(st)
        self.stats["lowstate_sent"] += 1

    # ------------------------------------------------------------------ physics
    def _physics_loop(self) -> None:
        m, d = self.model, self.data
        dt = m.opt.timestep
        state_every = max(1, round(1.0 / (float(self.sim_cfg["lowstate_rate_hz"]) * dt)))
        t0, sim0, step = time.perf_counter(), d.time, 0
        while self._running:
            with self._lock:
                self._apply_motor_commands()
                mujoco.mj_step(m, d)
                sim_t = d.time
            step += 1
            if step % 50 == 0:  # ground truth for the tests: highest crate lift so far
                lift = 1000 * (float(d.body("crate").xpos[2]) - self._crate_z0)
                self.stats["crate_lift_mm"] = max(self.stats["crate_lift_mm"], lift)
            if step % state_every == 0:
                self._publish_lowstate()
            if self.sim_cfg["realtime"]:
                ahead = (sim_t - sim0) - (time.perf_counter() - t0)
                if ahead > 0:
                    time.sleep(ahead)
                elif ahead < -0.1:  # too slow: do not try to catch up forever
                    t0, sim0 = time.perf_counter(), sim_t

    # ------------------------------------------------------------------ camera
    def _camera_loop(self) -> None:
        cam = self.robot_cfg["camera"]
        K = camera_intrinsics(cam)
        renderer = mujoco.Renderer(self.model, cam["height"], cam["width"])  # GL context of this thread
        rd = mujoco.MjData(self.model)
        period, frame_id, next_t = 1.0 / float(self.sim_cfg["camera_fps"]), 0, time.monotonic()
        while self._running:
            with self._lock:
                rd.qpos[:], rd.time = self.data.qpos, self.data.time
            mujoco.mj_kinematics(self.model, rd)
            mujoco.mj_camlight(self.model, rd)
            renderer.update_scene(rd, camera=CAMERA)
            color = renderer.render()
            renderer.enable_depth_rendering()
            renderer.update_scene(rd, camera=CAMERA)
            depth = self._depth_model(renderer.render().astype(np.float32), cam)
            renderer.disable_depth_rendering()
            try:
                ok, jpeg = cv2.imencode(".jpg", cv2.cvtColor(color, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 90])
                if ok:
                    self._jpeg.send(jpeg.tobytes(), flags=zmq.NOBLOCK)
                z16 = np.clip(np.round(depth / cam["depth_scale"]), 0, 65535).astype("<u2")
                header = DEPTH_HEADER.pack(z16.shape[1], z16.shape[0], cam["depth_scale"])
                self._depth.send(header + self._zstd.compress(z16.tobytes()), flags=zmq.NOBLOCK)
                self._zmq.send_multipart(encode_frame(rd.time, frame_id, color, depth, K, cam["depth_scale"]),
                                         flags=zmq.NOBLOCK)
                self.stats["frames_sent"] += 1
            except zmq.Again:
                pass
            frame_id += 1
            next_t += period
            time.sleep(max(0.0, next_t - time.monotonic()))
        renderer.close()

    def _depth_model(self, depth: np.ndarray, cam: dict[str, Any]) -> np.ndarray:
        """D435-like: noise growing with z^2, sparse holes, 0 outside the range."""
        if self.sim_cfg["depth_noise"]:
            depth = depth + self._rng.normal(0, 1, depth.shape).astype(np.float32) * (0.001 + 0.002 * depth ** 2)
            depth[self._rng.random(depth.shape) < 0.002] = 0.0
        lo, hi = cam["depth_range"]
        depth[(depth < lo) | (depth > hi)] = 0.0
        return depth

    # ------------------------------------------------------------------ lifecycle
    def start(self) -> None:
        if self._want_viewer:
            import mujoco.viewer

            self._viewer = mujoco.viewer.launch_passive(self.model, self.data)
        self._running = True
        for target, name in ((self._physics_loop, "physics"), (self._camera_loop, "camera")):
            th = threading.Thread(target=target, name=f"sim-{name}", daemon=True)
            th.start()
            self._threads.append(th)

    def is_running(self) -> bool:
        return self._running

    def sync_viewer(self) -> None:
        """Call from the main thread (~60 Hz) when the viewer is open."""
        if self._viewer is None:
            return
        if not self._viewer.is_running():
            self._running = False
            return
        with self._lock:
            self._viewer.sync()

    def close(self) -> None:
        self._running = False
        for th in self._threads:
            th.join(timeout=2)
        if self._viewer is not None:
            self._viewer.close()
            end = time.monotonic() + 3.0  # let the viewer thread finish before glfw is terminated at exit
            while self._viewer.is_running() and time.monotonic() < end:
                time.sleep(0.05)
        self._zmq.close()
        self._jpeg.close()
        self._depth.close()
