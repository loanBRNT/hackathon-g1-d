"""RealSense D435i on a USB port of our PC, selected by serial number or by USB port.

python scripts/list_cameras.py      # serial numbers and USB ports of the connected RealSense
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .base import RgbdCamera, RgbdFrame


@dataclass(frozen=True)
class DeviceInfo:
    """A connected RealSense."""

    serial: str
    name: str
    usb_port: str       # physical port path, e.g. ".../usb2/2-1/2-1.3/...": matched by substring
    usb_type: str       # "3.2" expected: a D435i on a USB 2 port gives lower resolutions / frame rates
    firmware: str


def list_devices() -> list[DeviceInfo]:
    """RealSense cameras connected to this machine."""
    import pyrealsense2 as rs

    def info(dev: rs.device, key: rs.camera_info) -> str:
        return dev.get_info(key) if dev.supports(key) else ""

    ci = rs.camera_info
    return [DeviceInfo(serial=info(d, ci.serial_number), name=info(d, ci.name), usb_port=info(d, ci.physical_port),
                       usb_type=info(d, ci.usb_type_descriptor), firmware=info(d, ci.firmware_version))
            for d in rs.context().query_devices()]


def select_device(devices: list[DeviceInfo], serial: str = "", usb_port: str = "") -> DeviceInfo:
    """By serial (exact), else by USB port (substring of the physical port), else the only device."""
    listing = "\n".join(f"  serial={d.serial} usb={d.usb_type} port={d.usb_port}" for d in devices) or "  (none)"
    if serial:
        found = [d for d in devices if d.serial == serial]
    elif usb_port:
        found = [d for d in devices if usb_port in d.usb_port]
    else:
        found = devices
    if len(found) != 1:
        what = f"serial={serial!r}" if serial else f"usb_port={usb_port!r}" if usb_port else "no selection"
        raise RuntimeError(f"RealSense {what}: {len(found)} matching device(s). Connected:\n{listing}")
    return found[0]


class RealSenseCamera(RgbdCamera):
    """D435i on a USB port of this machine: colour + depth aligned to colour, device intrinsics."""

    def __init__(self, serial: str = "", usb_port: str = "", width: int = 640, height: int = 480, fps: int = 30,
                 align_depth_to_color: bool = True):
        """Configure the camera (opened by `start`): selection by serial or USB port, stream format."""
        self.serial, self.usb_port = serial, usb_port
        self.width, self.height, self.fps = width, height, fps
        self.align_depth_to_color = align_depth_to_color
        self.device: DeviceInfo | None = None
        self._pipeline = None
        self._align = None
        self._depth_scale = 0.001
        self._K: np.ndarray | None = None

    def start(self) -> None:
        """Select the device and start colour + depth."""
        import pyrealsense2 as rs

        self.device = select_device(list_devices(), self.serial, self.usb_port)
        if self.device.usb_type and not self.device.usb_type.startswith("3"):
            print(f"[realsense] WARNING: {self.device.serial} on USB {self.device.usb_type}, use a USB 3 port")
        cfg = rs.config()
        cfg.enable_device(self.device.serial)
        cfg.enable_stream(rs.stream.color, self.width, self.height, rs.format.rgb8, self.fps)
        cfg.enable_stream(rs.stream.depth, self.width, self.height, rs.format.z16, self.fps)
        self._pipeline = rs.pipeline()
        profile = self._pipeline.start(cfg)
        self._depth_scale = profile.get_device().first_depth_sensor().get_depth_scale()
        intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        self._K = np.array([[intr.fx, 0, intr.ppx], [0, intr.fy, intr.ppy], [0, 0, 1]])
        self._align = rs.align(rs.stream.color) if self.align_depth_to_color else None

    def read(self, timeout: float = 1.0) -> RgbdFrame:
        """Latest frames, depth aligned to colour."""
        assert self._pipeline is not None, "start() first"
        frames = self._pipeline.wait_for_frames(int(timeout * 1000))  # raises RuntimeError on timeout
        if self._align is not None:
            frames = self._align.process(frames)
        color, depth = frames.get_color_frame(), frames.get_depth_frame()
        return RgbdFrame(stamp=frames.get_timestamp() / 1000.0,
                         color=np.asanyarray(color.get_data()).copy(),
                         depth=np.asanyarray(depth.get_data()).astype(np.float32) * self._depth_scale,
                         K=self._K.copy(), frame_id=frames.get_frame_number(),
                         source=f"realsense:{self.device.serial}")

    def stop(self) -> None:
        """Stop the streams."""
        if self._pipeline is not None:
            self._pipeline.stop()
            self._pipeline = None
