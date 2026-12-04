"""Run the simulated G1-D:  python -m g1d_sim [--viewer] [--profile sim] [--lift 0.2]

Publishes rt/lowstate, listens to rt/lowcmd (DDS domain/interface of the profile, never the robot's) and
streams the camera (sim.streams of the profile). Ctrl-C (or closing the viewer) to stop.
"""

from __future__ import annotations

import argparse
import os
import sys
import time


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--profile", default="sim", help="deployment profile (name or yaml path), target must be 'sim'")
    p.add_argument("--viewer", action="store_true", help="open the MuJoCo viewer")
    p.add_argument("--lift", type=float, help="override the lift height of the profile (m)")
    p.add_argument("--crate", type=float, nargs=3, metavar=("DX", "DY", "DYAW"),
                   help="move the crate from its default pose: forward (m), left (m), yaw (deg)")
    p.add_argument("--duration", type=float, default=0.0, help="stop after this many seconds (0 = run forever)")
    args = p.parse_args()
    if not args.viewer:
        os.environ.setdefault("MUJOCO_GL", "egl")  # headless rendering of the camera

    from g1d_control.config import load_profile, load_robot_config

    from .server import SimServer

    robot_cfg, profile = load_robot_config(), load_profile(args.profile)
    if args.crate is not None:
        profile["sim"]["crate_offset"] = args.crate
    if args.lift is not None:
        profile["sim"]["lift_height"] = args.lift
    server = SimServer(robot_cfg, profile, viewer=args.viewer)
    server.start()
    d = profile["dds"]
    st = profile["sim"]["streams"]
    print(f"[sim] DDS domain {d['domain']} on {d['interface']}, camera JPEG {st['color_jpeg']}, RGB-D {st['rgbd']}",
          flush=True)
    t0 = last_print = time.monotonic()
    try:
        while server.is_running() and (args.duration <= 0 or time.monotonic() - t0 < args.duration):
            server.sync_viewer()
            time.sleep(1 / 60 if args.viewer else 0.2)
            if time.monotonic() - last_print >= 1.0:
                last_print = time.monotonic()
                s = server.stats
                print(f"[sim] t={server.data.time:7.1f}s lowstate={s['lowstate_sent']} lowcmd={s['lowcmd_ok']} "
                      f"(bad crc {s['lowcmd_bad_crc']}) frames={s['frames_sent']} "
                      f"crate_lift_mm={s['crate_lift_mm']:.0f}", end="\r", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        print()
        server.close()
        if args.viewer:
            # MuJoCo's passive viewer can deadlock in glfw.terminate() at interpreter exit (Linux):
            # everything is closed at this point, leave without the atexit handlers.
            sys.stdout.flush()
            os._exit(0)


if __name__ == "__main__":
    main()
