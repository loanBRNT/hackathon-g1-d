"""Camera abstraction: the same frames from the robot's image stream, a D435i on USB, or the simulator."""

from __future__ import annotations

import abc
from dataclasses import dataclass

import numpy as np


@dataclass
class RgbdFrame:
    """One image (colour, optional aligned depth and intrinsics)."""

    stamp: float               # s (device / simulation time)
    color: np.ndarray          # (H, W, 3) uint8, RGB
    depth: np.ndarray | None = None  # (H, W) float32, metres along the optical axis, aligned to color, 0 = no data
    K: np.ndarray | None = None      # (3, 3) intrinsics of the colour image, when known
    frame_id: int = 0
    source: str = ""                 # "robot_stream:<endpoint>", "realsense:<serial>" or "sim"


class RgbdCamera(abc.ABC):
    """A camera: start, read frames, stop (also a context manager)."""

    @abc.abstractmethod
    def start(self) -> None:
        """Open the camera."""

    @abc.abstractmethod
    def read(self, timeout: float = 1.0) -> RgbdFrame:
        """Latest frame (blocks until a new one arrives). TimeoutError if none."""

    @abc.abstractmethod
    def stop(self) -> None:
        """Close the camera."""

    def __enter__(self) -> RgbdCamera:
        """Start the camera."""
        self.start()
        return self

    def __exit__(self, *exc) -> None:
        """Stop the camera."""
        self.stop()
