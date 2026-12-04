"""READ-ONLY crate localisation: camera images -> pose service -> crate and grasp poses in the torso frame.

    python scripts/locate_crate.py                          # simulator
    python scripts/locate_crate.py --profile real           # the robot's colour + depth streams

Needs the pose service running on this PC (perception/README.md). Opens no DDS channel: cannot move the robot.
The camera and both arms are fixed on torso_link, so no joint position is needed.

Writes outputs/locate_crate/: capture/ (color.png, depth.png, K.txt), result.json, vis.png.
Exit code: 0 pose accepted and grasps computed, 1 camera or service unavailable, 2 crate not found,
3 pose refused by the quality check, 4 no grasp (crate not upright, offset outside the wall).
"""

from __future__ import annotations

import argparse
import json
import urllib.error
import urllib.request
from pathlib import Path

import cv2
import numpy as np
import yaml

from g1d_control.camera import make_camera
from g1d_control.config import CONFIG_DIR, PROJECT_ROOT, load_profile, load_robot_config
from g1d_control.grasp import load_task, plan_grasps
from g1d_control.localization import PoseServiceClient, capture_rgbd, unavailable
from g1d_control.transforms import camera_in_parent

OUTPUT_DIR = PROJECT_ROOT / "outputs/locate_crate"


def save_capture(directory: Path, frame) -> None:
    """Write the capture in the pose service's replay layout (pose_service.py replay)."""
    directory.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(directory / "color.png"), cv2.cvtColor(frame.color, cv2.COLOR_RGB2BGR))
    cv2.imwrite(str(directory / "depth.png"), np.clip(frame.depth * 1000.0, 0, 65535).astype(np.uint16))
    np.savetxt(directory / "K.txt", frame.K)


def fmt(T: np.ndarray) -> str:
    """Position (cm) of a pose, for the console."""
    return "x={:+6.1f} y={:+6.1f} z={:+6.1f} cm".format(*(T[:3, 3] * 100))


def main() -> int:
    """Locate the crate once."""
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--profile", default="sim")
    p.add_argument("--service", default="http://127.0.0.1:8080", help="URL of the pose service")
    p.add_argument("--depth-frames", type=int, default=5, help="median of N depth images (static scene)")
    args = p.parse_args()

    robot_cfg, profile = load_robot_config(), load_profile(args.profile)
    crate, params = load_task(yaml.safe_load((CONFIG_DIR / "task.yaml").read_text()))
    client = PoseServiceClient(args.service)
    try:
        health = client.health()
        with make_camera(profile, robot_cfg) as camera:
            frame = capture_rgbd(camera, n_depth=args.depth_frames)
    except (urllib.error.URLError, OSError, TimeoutError, RuntimeError) as e:
        print(f"[locate] {unavailable(e, args.service)}")
        return 1
    print(f"[locate] {frame.source} {frame.color.shape[1]}x{frame.color.shape[0]}, "
          f"depth valid {np.mean(frame.depth > 0):.0%}; service mesh {health.get('crate_size_m')} m", flush=True)
    save_capture(OUTPUT_DIR / "capture", frame)

    result = client.localize(frame)
    report = {"service": result.raw, "camera": robot_cfg["camera"].get("T_parent_optical")
              or {k: robot_cfg["camera"][k] for k in ("parent", "xyz", "rpy")}}
    status = 0
    if result.T_cam_crate is None:
        print(f"[locate] crate not found: {result.error}")
        status = 2
    else:
        T_torso_cam = camera_in_parent(robot_cfg["camera"])
        T_torso_crate = T_torso_cam @ result.T_cam_crate
        report["T_torso_crate"] = T_torso_crate.tolist()
        print(f"[locate] crate in {robot_cfg['camera']['parent']}: {fmt(T_torso_crate)}  quality {result.quality}")
        for w in result.warnings:
            print(f"[locate] warning: {w}")
        if not result.ok:
            print(f"[locate] pose REFUSED by the quality check: {result.error}")
            status = 3
        else:
            try:
                grasps = plan_grasps(result.T_cam_crate, robot_cfg["camera"], crate, params)
            except ValueError as e:
                print(f"[locate] no grasp: {e}")
                status = 4
            else:
                report["grasps"] = {side: {"T_torso_pregrasp": g.pregrasp.tolist(), "T_torso_grasp": g.grasp.tolist()}
                                    for side, g in grasps.items()}
                for side, g in grasps.items():
                    print(f"[locate] {side:5s} pre-grasp {fmt(g.pregrasp)}   grasp {fmt(g.grasp)}")
    (OUTPUT_DIR / "result.json").write_text(json.dumps(report, indent=2))
    (OUTPUT_DIR / "vis.png").unlink(missing_ok=True)
    if result.T_cam_crate is not None:  # otherwise the service's last image is another request's
        try:
            with urllib.request.urlopen(f"{args.service}/vis.png", timeout=5.0) as answer:
                (OUTPUT_DIR / "vis.png").write_bytes(answer.read())
        except urllib.error.URLError:
            pass
    print(f"[locate] outputs in {OUTPUT_DIR}")
    return status


if __name__ == "__main__":
    raise SystemExit(main())
