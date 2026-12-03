"""RGB-D camera abstraction: the same frames from the D435i (USB of our PC) or from the simulator."""

from __future__ import annotations

import abc
from dataclasses import dataclass

import numpy as np


@dataclass
class RgbdFrame:
    stamp: float               # s (device / simulation time)
    color: np.ndarray          # (H, W, 3) uint8, RGB
    depth: np.ndarray          # (H, W) float32, metres along the optical axis, aligned to color, 0 = no data
    K: np.ndarray              # (3, 3) intrinsics of the colour image (= of the aligned depth)
    frame_id: int = 0
    source: str = ""           # "realsense:<serial>" or "sim"


class RgbdCamera(abc.ABC):
    @abc.abstractmethod
    def start(self) -> None: ...

    @abc.abstractmethod
    def read(self, timeout: float = 1.0) -> RgbdFrame:
        """Latest frame (blocks until a new one arrives). TimeoutError if none."""

    @abc.abstractmethod
    def stop(self) -> None: ...

    def __enter__(self) -> RgbdCamera:
        self.start()
        return self

    def __exit__(self, *exc) -> None:
        self.stop()
