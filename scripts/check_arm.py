"""Connection check: the right arm comes into the camera's view, stays there, and goes back.

    python scripts/check_arm.py                  # simulator, dry-run: reads the robot and the camera, publishes nothing
    python scripts/check_arm.py --send           # simulator: moves the simulated arm
    python scripts/check_arm.py --profile real --real --interface <if> --camera-serial <sn>          # robot, dry-run
    python scripts/check_arm.py --profile real --real --interface <if> --camera-serial <sn> --send   # after review

Motion: config/check_arm.yaml (waypoints of the right arm), at the bridge's speed limits.
Exit code and behaviour:
  0  done: the arm went to the camera and back to its start pose, then publishing stopped.
  1  nothing published: no rt/lowstate, implausible state, start pose too far from the rest pose,
     no camera image.
  2  aborted during the motion by Ctrl-C, SIGTERM, camera without image for camera_timeout_s, rt/lowstate
     silent (robot not responding) or a joint not following its command (bridge fault). The arm goes back
     through the waypoints already reached, in reverse order, to its start pose, then publishing stops.
     While rt/lowstate is silent the bridge holds its last command; if the way back does not end within its
     timeout, publishing stops anyway.
  Ctrl-C during the way back does not stop it; the second Ctrl-C of the run stops publishing at once.
Once publishing stops, the robot releases its motors after ~0.3 s: the arm, back at its rest pose, settles.
"""

from __future__ import annotations

import argparse
import signal
import time
from pathlib import Path

import cv2
import numpy as np
import yaml

from g1d_control.bridge import LowCmdBridge, LowStateReader
from g1d_control.camera import RgbdCamera, RgbdFrame, make_camera
from g1d_control.config import CONFIG_DIR, PROJECT_ROOT, load_profile, load_robot_config
from g1d_control.dds import init_dds

OUTPUT_DIR = PROJECT_ROOT / "outputs/check_arm"


class Abort(Exception):
    pass


def raise_keyboard_interrupt(*_) -> None:
    raise KeyboardInterrupt  # SIGTERM handled like Ctrl-C


class Monitor:
    """Watches the robot, the bridge and the camera while the arm moves (`check()` raises Abort), and prints
    the command of the arm twice a second: in dry-run, it is what would be sent."""

    def __init__(self, bridge: LowCmdBridge, camera: RgbdCamera, camera_timeout_s: float, slots: list[int]):
        self.bridge, self.camera, self.camera_timeout_s, self.slots = bridge, camera, camera_timeout_s, slots
        self.frame: RgbdFrame | None = None
        self._last_frame_t = self._last_print_t = time.monotonic()

    def check(self) -> None:
        if time.monotonic() - self._last_print_t >= 0.5:
            self._last_print_t = time.monotonic()
            command, state = self.bridge.published(), self.bridge.reader.latest()[0]
            print("[check] command  " + " ".join(f"{s}:{command[s]:+.3f}" for s in self.slots)
                  + "\n[check] measured " + " ".join(f"{s}:{state.motor_state[s].q:+.3f}" for s in self.slots),
                  flush=True)
        if self.bridge.fault:
            raise Abort(f"bridge fault: {self.bridge.fault}")
        if self.bridge.stale:
            raise Abort("robot not responding (rt/lowstate silent)")
        if not self.bridge.is_running():
            raise Abort("bridge publishing thread stopped")
        try:
            self.frame, self._last_frame_t = self.camera.read(timeout=0.02), time.monotonic()
        except (TimeoutError, RuntimeError):
            if time.monotonic() - self._last_frame_t > self.camera_timeout_s:
                raise Abort("camera lost") from None


def travel_time(bridge: LowCmdBridge, target: dict[int, float]) -> float:
    """Time for the rate-limited command to reach `target`, plus 2 s for the joints to follow."""
    published = bridge.published()
    return 2.0 + max(abs(q - published[s]) / bridge.motors[s].max_speed for s, q in target.items())


def go_to(bridge: LowCmdBridge, target: dict[int, float], monitor: Monitor, tolerance: float) -> None:
    """Command `target` (rate limited), wait for the command, then for the measured joints."""
    end = time.monotonic() + travel_time(bridge, target)
    bridge.set_targets(target)
    while True:
        monitor.check()
        published = bridge.published()
        done = all(abs(published[s] - q) < 1e-3 for s, q in target.items())
        if done and bridge.send:
            state, _ = bridge.reader.latest()
            done = all(abs(state.motor_state[s].q - q) < tolerance for s, q in target.items())
        if done:
            return
        if time.monotonic() > end:
            raise Abort(f"target not reached in time: {target}")
        time.sleep(0.02)


def go_back(bridge: LowCmdBridge, targets: list[dict[int, float]], interrupts: int) -> None:
    """Way back through `targets`. Ctrl-C does not stop it: only the second Ctrl-C of the run does."""
    i = 0
    while i < len(targets):
        try:
            if not bridge.move_to(targets[i], timeout=travel_time(bridge, targets[i]), even_after_fault=True):
                print("[check] way back not completed: stopping anyway", flush=True)
                return
            i += 1
        except KeyboardInterrupt:
            interrupts += 1
            if interrupts >= 2:
                print("[check] second interrupt: stopping now (the robot releases the motors)", flush=True)
                return
            print("[check] going back to the start pose: Ctrl-C again to stop publishing now", flush=True)


def save_rgb(name: str, frame: RgbdFrame) -> Path:
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    path = OUTPUT_DIR / f"{name}.png"
    cv2.imwrite(str(path), cv2.cvtColor(frame.color, cv2.COLOR_RGB2BGR))
    return path


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--profile", default="sim")
    p.add_argument("--real", action="store_true", help="required with the real robot profile")
    p.add_argument("--interface", help="network interface (overrides the profile)")
    p.add_argument("--camera-serial", help="RealSense serial number (overrides the profile)")
    p.add_argument("--camera-usb-port", help="substring of the RealSense USB port (overrides the profile)")
    p.add_argument("--send", action="store_true", help="publish rt/lowcmd (without it: dry-run)")
    args = p.parse_args()
    signal.signal(signal.SIGTERM, raise_keyboard_interrupt)

    robot_cfg, profile = load_robot_config(), load_profile(args.profile)
    check = yaml.safe_load((CONFIG_DIR / "check_arm.yaml").read_text())
    slots = check["arm_slots"]
    waypoints = [dict(zip(slots, w, strict=True)) for w in check["waypoints"]]

    # ---- before publishing anything: robot, camera, start pose
    try:
        domain, iface = init_dds(profile, allow_real=args.real, interface=args.interface)
    except RuntimeError as e:
        print(f"[check] nothing published: {e}")
        return 1
    print(f"[check] DDS domain {domain} on {iface}, {'PUBLISHING' if args.send else 'dry-run: nothing published'}")
    reader = LowStateReader(robot_cfg)
    camera = make_camera(profile, robot_cfg, serial=args.camera_serial, usb_port=args.camera_usb_port)
    bridge = LowCmdBridge(robot_cfg, send=args.send, reader=reader)
    try:
        camera.start()
        before = camera.read(timeout=3.0)
        start = bridge.arm()
    except Exception as e:
        print(f"[check] nothing published: {e}")
        camera.stop()
        return 1
    print(f"[check] camera {before.source} OK, rt/lowstate OK; start pose {[round(start[s], 2) for s in slots]}")
    far = {s: round(start[s] - q, 2) for s, q in zip(slots, check["expected_start"], strict=True)
           if abs(start[s] - q) > check["start_tolerance"]}
    if far:
        print(f"[check] nothing published: start pose too far from the rest pose (slot: difference) {far}")
        camera.stop()
        return 1
    if args.send and profile["target"] == "real":
        input("[check] Enter to start publishing (emergency stop in hand) ")

    # ---- motion
    monitor = Monitor(bridge, camera, check["camera_timeout_s"], slots)
    reached: list[dict[int, float]] = []
    status, interrupts = 0, 0
    bridge.start()
    try:
        for i, waypoint in enumerate(waypoints, 1):
            go_to(bridge, waypoint, monitor, check["arrival_tolerance"])
            reached.append(waypoint)
            print(f"[check] waypoint {i}/{len(waypoints)} reached", flush=True)
        end = time.monotonic() + check["hold_s"]
        while time.monotonic() < end:
            monitor.check()
            time.sleep(0.02)
        if args.send and monitor.frame is not None:
            # Colour, not depth: a hand this close is under the D435i's minimum range (depth 0).
            changed = np.abs(monitor.frame.color.astype(int) - before.color.astype(int)).mean(axis=2) > 30
            seen = changed.mean()
            print(f"[check] {'OK' if seen > 0.05 else 'WARNING'}: image changed on {seen:.0%} (arm in view?); "
                  f"images: {save_rgb('before', before)}, {save_rgb('at_pose', monitor.frame)}")
    except (Abort, KeyboardInterrupt) as e:
        interrupts += isinstance(e, KeyboardInterrupt)
        print(f"[check] ABORT: {str(e) or 'interrupted'}: going back to the start pose", flush=True)
        status = 2
    finally:
        go_back(bridge, [*reversed(reached), start], interrupts)
        bridge.stop()
        camera.stop()
        print(f"[check] publishing stopped ({bridge.published_count} commands, worst period "
              f"{bridge.worst_period_s * 1000:.1f} ms, thread error: {bridge.error})")
    return status


if __name__ == "__main__":
    raise SystemExit(main())
