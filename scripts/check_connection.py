"""READ-ONLY connection check of the robot and the camera. Creates no DDS publisher: cannot move the robot.

    python scripts/check_connection.py                                            # simulator
    python scripts/check_connection.py --profile real --real --interface <if>
    python scripts/check_connection.py ... --no-camera                            # robot only

Checks (exit code 0 if all pass, 1 otherwise):
  rt/lowstate   received, rate, CRC valid, driven joints finite, within their limits (+ margin), not all 0
  camera        images received, frame rate (camera.min_fps of the profile), valid depth pixels if the
                source has depth (the robot's colour stream has none)
Prints the measured position of every driven joint.
"""

from __future__ import annotations

import argparse
import math
import time

import numpy as np
from unitree_sdk2py.utils.crc import CRC

from g1d_control.bridge import LowStateReader
from g1d_control.camera import make_camera
from g1d_control.config import load_profile, load_robot_config, motors
from g1d_control.dds import init_dds

MEASURE_S = 2.0


def report(name: str, ok: bool, detail: str) -> bool:
    """Print one check and return its result."""
    print(f"  [{'PASS' if ok else 'FAIL'}] {name:24s} {detail}", flush=True)
    return ok


def check_robot(robot_cfg: dict) -> bool:
    """Check rt/lowstate (subscriber only)."""
    reader = LowStateReader(robot_cfg)  # subscriber only
    try:
        reader.wait(timeout=3.0)
    except TimeoutError as e:
        return report("rt/lowstate received", False, str(e))
    n0 = reader.count
    time.sleep(MEASURE_S)
    msg, age = reader.latest()
    rate = (reader.count - n0) / MEASURE_S
    margin = float(robot_cfg["dds"]["arm_limit_margin"])
    joints = motors(robot_cfg)
    q = {s: float(msg.motor_state[s].q) for s in joints}
    bad = [s for s, v in q.items()
           if not math.isfinite(v) or not joints[s].lower - margin <= v <= joints[s].upper + margin]
    for s, m in joints.items():
        ms = msg.motor_state[s]
        print(f"      {s:2d} {m.joint:28s} q={q[s]:+.3f}  dq={ms.dq:+.3f}  tau={ms.tau_est:+.2f}")
    return all([
        report("rt/lowstate received", age < 0.5, f"last {age * 1000:.0f} ms ago, mode_machine={msg.mode_machine}"),
        report("rt/lowstate rate", rate > 100, f"{rate:.0f} Hz"),
        report("rt/lowstate CRC", CRC().Crc(msg) == msg.crc, f"crc=0x{msg.crc:08x}"),
        report("driven joints plausible", not bad and any(v != 0.0 for v in q.values()),
               f"out of limits / not finite: {bad}" if bad else "within limits, not all 0"),
    ])


def check_camera(profile: dict, robot_cfg: dict, serial: str | None, usb_port: str | None) -> bool:
    """Check the images of the profile's camera."""
    try:
        with make_camera(profile, robot_cfg, serial=serial, usb_port=usb_port) as camera:
            frames = [camera.read(timeout=3.0)]
            t0 = time.monotonic()
            while time.monotonic() - t0 < MEASURE_S:
                frames.append(camera.read(timeout=1.0))
    except Exception as e:
        return report("camera frames", False, repr(e))
    f = frames[-1]
    fps = (len(frames) - 1) / MEASURE_S
    min_fps = profile["camera"].get("min_fps", 0.8 * robot_cfg["camera"]["fps"])
    checks = [
        report("camera frames", True, f"{f.source} {f.color.shape[1]}x{f.color.shape[0]}"),
        report("camera frame rate", fps >= min_fps, f"{fps:.1f} fps (minimum {min_fps:g})"),
    ]
    if f.depth is not None:
        valid = float(np.mean(f.depth > 0))
        checks.append(report("camera depth", valid > 0.3, f"{valid:.0%} valid pixels"))
    return all(checks)


def main() -> int:
    """Run the checks; returns the exit code."""
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--profile", default="sim")
    p.add_argument("--real", action="store_true", help="required with the real robot profile")
    p.add_argument("--interface", help="network interface (overrides the profile)")
    p.add_argument("--camera-serial", help="RealSense serial number (overrides the profile)")
    p.add_argument("--camera-usb-port", help="substring of the RealSense USB port (overrides the profile)")
    p.add_argument("--no-camera", action="store_true", help="check the robot only")
    args = p.parse_args()

    robot_cfg, profile = load_robot_config(), load_profile(args.profile)
    try:
        domain, iface = init_dds(profile, allow_real=args.real, interface=args.interface)
    except RuntimeError as e:
        print(f"[connection] {e}")
        return 1
    print(f"[connection] READ-ONLY, DDS domain {domain} on {iface}")
    ok = check_robot(robot_cfg)
    if not args.no_camera:
        ok = check_camera(profile, robot_cfg, args.camera_serial, args.camera_usb_port) and ok
    print(f"[connection] {'ALL CHECKS PASSED' if ok else 'SOME CHECKS FAILED'}")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
