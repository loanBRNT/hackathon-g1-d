"""Images broadcast by the robot itself (Unitree `teleimager` server): read only, ZeroMQ SUB sockets.

Wire formats (teleimager, src/teleimager/server.py and client.py):
  colour  `color_zmq_port`: one JPEG per message
  depth   `depth_zmq_port`: struct "<HHf" (width, height, depth_scale) + zstd-compressed uint16 image, aligned
          to the colour image by the RealSense SDK (frames whose alignment failed are not sent)
Intrinsics are not broadcast: they come from config/robot.yaml (`camera.intrinsics`), for the configured
image size only. Nothing is sent to the robot.
"""

from __future__ import annotations

import struct
import time

import cv2
import numpy as np
import zmq
import zstandard

from .base import RgbdCamera, RgbdFrame

DEPTH_HEADER = struct.Struct("<HHf")


def decode_depth(message: bytes) -> np.ndarray:
    """Decode a teleimager depth message.

    Args:
        message: Header + zstd payload.

    Returns:
        (H, W) float32 depth in metres, 0 = no measurement.
    """
    width, height, scale = DEPTH_HEADER.unpack_from(message)
    raw = zstandard.ZstdDecompressor().decompress(message[DEPTH_HEADER.size:], max_output_size=2 * width * height)
    return np.frombuffer(raw, np.uint16).reshape(height, width).astype(np.float32) * np.float32(scale)


def _subscriber(endpoint: str) -> zmq.Socket:
    sock = zmq.Context.instance().socket(zmq.SUB)
    sock.setsockopt(zmq.CONFLATE, 1)  # keep only the latest message
    sock.setsockopt(zmq.LINGER, 0)
    sock.setsockopt(zmq.SUBSCRIBE, b"")
    sock.connect(endpoint)
    return sock


def _receive(sock: zmq.Socket, timeout: float, what: str) -> bytes:
    if not sock.poll(int(timeout * 1000)):
        raise TimeoutError(f"no {what} image within {timeout:.1f} s")
    return sock.recv()


class RobotStreamCamera(RgbdCamera):
    """Colour stream of the robot, and its aligned depth stream when `depth_endpoint` is given."""

    def __init__(self, endpoint: str, depth_endpoint: str | None = None, K: np.ndarray | None = None,
                 size: tuple[int, int] | None = None):
        """Create the camera (no connection before `start`).

        Args:
            endpoint: Colour stream, e.g. tcp://192.168.123.164:55555.
            depth_endpoint: Depth stream, e.g. tcp://192.168.123.164:55565 (None: colour only).
            K: 3x3 intrinsics of the colour image, valid for `size` only.
            size: (width, height) the intrinsics belong to; a frame of another size is refused.
        """
        self.endpoint, self.depth_endpoint = endpoint, depth_endpoint
        self.K, self.size = K, size
        self._color: zmq.Socket | None = None
        self._depth: zmq.Socket | None = None
        self._count = 0

    def start(self) -> None:
        """Connect the subscriber sockets."""
        self._color = _subscriber(self.endpoint)
        self._depth = _subscriber(self.depth_endpoint) if self.depth_endpoint else None

    def read(self, timeout: float = 1.0) -> RgbdFrame:
        """Latest colour image (and latest depth image).

        Args:
            timeout: Seconds to wait for each stream.

        Returns:
            The frame; depth and K are None without a depth stream.

        Raises:
            TimeoutError: A stream sent nothing.
            RuntimeError: Not a JPEG, or sizes that do not match the depth or the intrinsics.
        """
        assert self._color is not None, "start() first"
        bgr = cv2.imdecode(np.frombuffer(_receive(self._color, timeout, "colour"), np.uint8), cv2.IMREAD_COLOR)
        if bgr is None:
            raise RuntimeError(f"{self.endpoint}: message is not a JPEG image")
        h, w = bgr.shape[:2]
        depth = None
        if self._depth is not None:
            depth = decode_depth(_receive(self._depth, timeout, "depth"))
            if depth.shape != (h, w):
                raise RuntimeError(f"depth {depth.shape[1]}x{depth.shape[0]} not aligned to colour {w}x{h}")
            if self.size is not None and (w, h) != tuple(self.size):
                raise RuntimeError(f"image {w}x{h}: config/robot.yaml intrinsics are for {self.size[0]}x{self.size[1]}")
        self._count += 1
        return RgbdFrame(stamp=time.monotonic(), color=cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), depth=depth,
                         K=None if depth is None else self.K, frame_id=self._count,
                         source=f"robot_stream:{self.endpoint}")

    def stop(self) -> None:
        """Close the sockets."""
        for sock in (self._color, self._depth):
            if sock is not None:
                sock.close()
        self._color = self._depth = None
