"""Show (or save) the images of the configured camera (colour, and depth when the source has it). Read only.

python scripts/view_camera.py                                   # simulator (profile sim)
python scripts/view_camera.py --profile real                    # the robot's colour stream
python scripts/view_camera.py --no-gui --save outputs/camera --frames 30   # headless
"""

from __future__ import annotations

import argparse
import time
from pathlib import Path

import cv2
import numpy as np

from g1d_control.camera import make_camera
from g1d_control.config import load_profile, load_robot_config


def depth_colormap(depth: np.ndarray, max_range: float = 2.0) -> np.ndarray:
    """Colour image of a depth map (black = no measurement)."""
    d8 = (255 * (1 - np.clip(depth / max_range, 0, 1))).astype(np.uint8)
    img = cv2.applyColorMap(d8, cv2.COLORMAP_TURBO)
    img[depth == 0] = 0
    return img


def main() -> None:
    """Show or save the images."""
    p = argparse.ArgumentParser()
    p.add_argument("--profile", default="sim")
    p.add_argument("--camera-serial", help="RealSense serial number (overrides the profile)")
    p.add_argument("--camera-usb-port", help="substring of the RealSense USB port (overrides the profile)")
    p.add_argument("--no-gui", action="store_true")
    p.add_argument("--save", type=Path, help="directory where to write color / depth images")
    p.add_argument("--frames", type=int, default=0, help="stop after N frames (0 = until 'q')")
    args = p.parse_args()

    robot_cfg, profile = load_robot_config(), load_profile(args.profile)
    with make_camera(profile, robot_cfg, serial=args.camera_serial, usb_port=args.camera_usb_port) as cam:
        n, t0 = 0, time.monotonic()
        while args.frames <= 0 or n < args.frames:
            f = cam.read(timeout=3.0)
            n += 1
            if n % 15 == 1:
                info = ""
                if f.depth is not None:
                    valid = f.depth[f.depth > 0]
                    median = np.median(valid) if valid.size else 0.0
                    info = f" depth valid {valid.size / f.depth.size:.0%} median {median:.3f} m"
                print(f"[{f.source}] frame {f.frame_id} {f.color.shape[1]}x{f.color.shape[0]} "
                      f"fps~{n / (time.monotonic() - t0):.1f}{info}", flush=True)
            view = cv2.cvtColor(f.color, cv2.COLOR_RGB2BGR)
            if f.depth is not None:
                view = np.hstack([view, depth_colormap(f.depth)])
            if args.save:
                args.save.mkdir(parents=True, exist_ok=True)
                cv2.imwrite(str(args.save / "rgbd.png"), view)
                if f.depth is not None:
                    np.save(args.save / "depth_m.npy", f.depth)
            if not args.no_gui:
                cv2.imshow("color | depth", view)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break


if __name__ == "__main__":
    main()
