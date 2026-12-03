"""RGB-D camera: `make_camera(profile)` gives the D435i (real profile) or the simulator's stream (sim profile)."""

from __future__ import annotations

from typing import Any

from .base import RgbdCamera, RgbdFrame


def make_camera(profile: dict[str, Any], robot_cfg: dict[str, Any], *, serial: str | None = None,
                usb_port: str | None = None) -> RgbdCamera:
    """`serial` / `usb_port` override the profile (command line at deployment)."""
    cam = profile["camera"]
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
