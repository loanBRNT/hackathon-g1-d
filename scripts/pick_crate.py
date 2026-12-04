"""Pick the crate with both grippers, lift it, hold it, put it down, open, go back.

    python scripts/pick_crate.py                  # simulator, dry-run: localises, plans, prints, publishes nothing
    python scripts/pick_crate.py --send           # simulator: moves the simulated arms
    python scripts/pick_crate.py --profile real --real --interface <if>          # robot, dry-run
    python scripts/pick_crate.py --profile real --real --interface <if> --send   # robot, after review

Before anything is published: rt/lowstate read and checked, start pose = rest pose (config/pick.yaml), crate
localised by the pose service (perception/), every joint waypoint computed by the IK and checked (reachable, no
branch jump, within the limits). Motion (config/pick.yaml): both arms out to the side (nobody within 1 m of the
robot, left and right), above the crate, straight down onto the walls, close, lift by lift_height, hold hold_s,
open in the air (the crate drops back on the table), back along the approach axis, above, out, start pose.

Exit code: 0 done; 1 nothing published (no robot / camera / pose service, implausible state, start pose not the
rest pose); 2 aborted during the motion (Ctrl-C, SIGTERM, robot silent, joint not following): before the release, back
through the waypoints reached, in reverse order (puts the crate down and opens before leaving); after it, above
the crate, out, start pose; 3 crate not localised or
pose refused, 4 crate outside the checked window (config/pick.yaml: the message says where to move it) or no
reachable grasp (nothing published in both cases).
The camera is used only before the motion. Once publishing stops, the robot releases its motors (~0.3 s).
"""

from __future__ import annotations

import argparse
import signal
import time
import urllib.error

import yaml

from g1d_control.bridge import LowCmdBridge, LowStateReader
from g1d_control.camera import make_camera
from g1d_control.config import CONFIG_DIR, load_profile, load_robot_config, motors
from g1d_control.dds import init_dds
from g1d_control.grasp import load_task, plan_grasps
from g1d_control.localization import PoseServiceClient, capture_rgbd, unavailable
from g1d_control.motion import Abort, Monitor, go_back, go_to, raise_keyboard_interrupt
from g1d_control.pick import PlanError, Waypoint, arm_chains, outside_window, plan_pick, plan_release
from g1d_control.transforms import camera_in_parent


def locate(profile: dict, robot_cfg: dict, service: str):
    """Crate pose and grasps in the torso frame, or an error message."""
    crate, params = load_task(yaml.safe_load((CONFIG_DIR / "task.yaml").read_text()))
    client = PoseServiceClient(service)
    with make_camera(profile, robot_cfg) as camera:
        frame = capture_rgbd(camera)
    result = client.localize(frame)
    if not result.ok:
        return None, None, f"crate not localised: {result.error} {result.warnings}"
    T_torso_crate = camera_in_parent(robot_cfg["camera"]) @ result.T_cam_crate
    return T_torso_crate, plan_grasps(result.T_cam_crate, robot_cfg["camera"], crate, params), None


def run(bridge, waypoints: list[Waypoint], monitor: Monitor, cfg: dict, reached: list) -> None:
    """Go through the waypoints (supervised), appending each reached target to `reached`."""
    for i, wp in enumerate(waypoints, 1):
        go_to(bridge, wp.targets, monitor, cfg["arrival_tolerance"])
        reached.append(wp.targets)
        if wp.label in ("close", "release"):  # let the fingers close / open
            end = time.monotonic() + cfg["gripper_settle_s"]
            while time.monotonic() < end:
                monitor.check()
                time.sleep(0.02)
        if i == len(waypoints) or waypoints[i].label != wp.label:
            print(f"[pick] {wp.label} done", flush=True)


def main() -> int:
    """Run the pick; returns the exit code."""
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--profile", default="sim")
    p.add_argument("--real", action="store_true", help="required with the real robot profile")
    p.add_argument("--interface", help="network interface (overrides the profile)")
    p.add_argument("--service", default="http://127.0.0.1:8080", help="URL of the pose service")
    p.add_argument("--send", action="store_true", help="publish rt/lowcmd (without it: dry-run)")
    args = p.parse_args()
    signal.signal(signal.SIGTERM, raise_keyboard_interrupt)

    robot_cfg, profile = load_robot_config(), load_profile(args.profile)
    cfg = yaml.safe_load((CONFIG_DIR / "pick.yaml").read_text())
    arms = robot_cfg["kinematics"]["arms"]
    try:
        domain, iface = init_dds(profile, allow_real=args.real, interface=args.interface)
    except RuntimeError as e:
        print(f"[pick] nothing published: {e}")
        return 1
    print(f"[pick] DDS domain {domain} on {iface}, {'PUBLISHING' if args.send else 'dry-run: nothing published'}")
    reader = LowStateReader(robot_cfg)
    bridge = LowCmdBridge(robot_cfg, send=args.send, reader=reader)
    try:
        start = bridge.arm()
    except (RuntimeError, TimeoutError) as e:
        print(f"[pick] nothing published: {e}")
        return 1
    for side, arm in arms.items():
        far = {s: round(start[s] - q, 2) for s, q in zip(arm["slots"], cfg["expected_start"][side], strict=True)
               if abs(start[s] - q) > cfg["start_tolerance"]}
        if far:
            print(f"[pick] nothing published: {side} arm too far from the rest pose (slot: difference) {far}")
            return 1

    # ---- localisation and plan, before publishing anything
    try:
        T_torso_crate, grasps, error = locate(profile, robot_cfg, args.service)
    except (urllib.error.URLError, OSError, TimeoutError, RuntimeError) as e:
        print(f"[pick] nothing published: {unavailable(e, args.service)}")
        return 1
    if grasps is None:
        print(f"[pick] nothing published: {error}")
        return 3
    print("[pick] crate centre in torso_link: " + " ".join(f"{v:+.3f}" for v in T_torso_crate[:3, 3]) + " m")
    reason = outside_window(T_torso_crate, cfg["crate_window"])
    if reason:
        print(f"[pick] nothing published: crate outside the checked window: {reason}")
        return 4
    try:
        chains = arm_chains(robot_cfg, motors(robot_cfg))
        waypoints = plan_pick(chains, grasps, start, robot_cfg, cfg)
        release = plan_release(chains, grasps, waypoints[-1], start, robot_cfg, cfg)
    except (PlanError, ValueError) as e:
        print(f"[pick] nothing published: no reachable grasp: {e}")
        return 4
    for side, g in grasps.items():
        print(f"[pick] {side:5s} grasp in torso_link: " + " ".join(f"{v:+.3f}" for v in g.grasp[:3, 3]) + " m")
    plan = waypoints + release
    print(f"[pick] plan: {len(plan)} waypoints: " + ", ".join(dict.fromkeys(w.label for w in plan)))
    if args.send and profile["target"] == "real":
        input("[pick] Nobody within 1 m of the robot (left and right), emergency stop in hand? Enter to start ")

    # ---- motion
    monitor = Monitor(bridge, None, 0.0, [*arms["left"]["slots"], *arms["right"]["slots"]])
    reached: list[dict[int, float]] = []
    status, interrupts, released = 0, 0, False
    bridge.start()
    try:
        run(bridge, waypoints, monitor, cfg, reached)
        state, _ = reader.latest()
        grip = {s: round(float(state.motor_state[a["gripper"]].q), 2) for s, a in arms.items()}
        print(f"[pick] crate lifted, grippers at {grip} rad (0 = closed: > 0 means stopped by the wall); "
              f"holding {cfg['hold_s']:.0f} s", flush=True)
        end = time.monotonic() + cfg["hold_s"]
        while time.monotonic() < end:
            monitor.check()
            time.sleep(0.02)
        released = True  # from here the exit avoids the crate: above, side, start pose
        run(bridge, release, monitor, cfg, [])
    except (Abort, KeyboardInterrupt) as e:
        interrupts += isinstance(e, KeyboardInterrupt)
        what = "above the crate, out, start pose" if released else "down, open, out, start pose"
        print(f"[pick] ABORT: {str(e) or 'interrupted'}: going back ({what})", flush=True)
        status = 2
    finally:
        # Crate released: straight to the safe points (above, side), never back down to the crate.
        # Crate possibly held: the same path in reverse, which puts it down and opens before leaving.
        safe = [waypoints[1].targets, waypoints[0].targets]
        go_back(bridge, [*(safe if released else reversed(reached)), start], interrupts)
        bridge.stop()
        print(f"[pick] publishing stopped ({bridge.published_count} commands, worst period "
              f"{bridge.worst_period_s * 1000:.1f} ms, thread error: {bridge.error})")
    return status


if __name__ == "__main__":
    raise SystemExit(main())
