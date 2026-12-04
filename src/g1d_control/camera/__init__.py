"""Camera: `make_camera(profile)` gives the source named by the profile's `camera.source`."""

from __future__ import annotations

from typing import Any

import numpy as np

from .base import RgbdCamera, RgbdFrame


def make_camera(profile: dict[str, Any], robot_cfg: dict[str, Any], *, serial: str | None = None,
                usb_port: str | None = None) -> RgbdCamera:
    """Camera named by the profile's `camera.source`: robot_stream, sim or realsense.

    Args:
        profile: Deployment profile (config/sim.yaml, config/real.yaml).
        robot_cfg: config/robot.yaml.
        serial: RealSense serial number, overrides the profile.
        usb_port: RealSense USB port substring, overrides the profile.

    Returns:
        The camera, not started.
    """
    cam = profile["camera"]
    if cam["source"] == "robot_stream":
        from .robot_stream import RobotStreamCamera

        intr, rc = robot_cfg["camera"]["intrinsics"], robot_cfg["camera"]
        K = np.array([[intr["fx"], 0.0, intr["cx"]], [0.0, intr["fy"], intr["cy"]], [0.0, 0.0, 1.0]])
        return RobotStreamCamera(cam["endpoint"], cam.get("depth_endpoint"), K=K, size=(rc["width"], rc["height"]))
    if cam["source"] == "sim":
        from .sim_stream import SimStreamCamera

        return SimStreamCamera(cam["endpoint"])
    if cam["source"] == "realsense":
        from .realsense import RealSenseCamera

        rc = robot_cfg["camera"]
        return RealSenseCamera(serial=serial if serial is not None else cam.get("serial", ""),
                               usb_port=usb_port if usb_port is not None else cam.get("usb_port", ""),
                               width=rc["width"], height=rc["height"], fps=rc["fps"],
                               align_depth_to_color=cam.get("align_depth_to_color", True))
    raise ValueError(f"unknown camera source {cam['source']!r}")


__all__ = ["RgbdCamera", "RgbdFrame", "make_camera"]
