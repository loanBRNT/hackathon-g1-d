"""Simulated D435i: frames published by the simulator on a TCP port (ZeroMQ PUB/SUB).

Wire format (multipart): [header JSON, color RGB uint8 bytes, depth uint16 bytes (z16, units = depth_scale)]
so that the depth goes through the same quantisation as the real sensor.
"""

from __future__ import annotations

import json

import numpy as np
import zmq

from .base import RgbdCamera, RgbdFrame


def encode_frame(stamp: float, frame_id: int, color: np.ndarray, depth_m: np.ndarray, K: np.ndarray,
                 depth_scale: float) -> list[bytes]:
    """Multipart message of one frame (depth quantised to z16 like the D435i)."""
    depth_u16 = np.clip(np.round(depth_m / depth_scale), 0, 65535).astype("<u2")
    header = {"stamp": stamp, "frame_id": frame_id, "width": color.shape[1], "height": color.shape[0],
              "K": np.asarray(K, float).tolist(), "depth_scale": depth_scale}
    return [json.dumps(header).encode(), np.ascontiguousarray(color, np.uint8).tobytes(), depth_u16.tobytes()]


def decode_frame(parts: list[bytes], source: str = "sim") -> RgbdFrame:
    """Frame from a multipart message of `encode_frame`."""
    header = json.loads(parts[0])
    h, w = header["height"], header["width"]
    color = np.frombuffer(parts[1], np.uint8).reshape(h, w, 3)
    depth = np.frombuffer(parts[2], "<u2").reshape(h, w).astype(np.float32) * header["depth_scale"]
    return RgbdFrame(stamp=header["stamp"], color=color, depth=depth, K=np.array(header["K"]),
                     frame_id=header["frame_id"], source=source)


class SimStreamCamera(RgbdCamera):
    """Colour + depth stream of the simulator (development)."""

    def __init__(self, endpoint: str):
        """Stream address, e.g. tcp://127.0.0.1:5555."""
        self.endpoint = endpoint
        self._ctx: zmq.Context | None = None
        self._sock: zmq.Socket | None = None

    def start(self) -> None:
        """Connect the subscriber."""
        self._ctx = zmq.Context.instance()
        self._sock = self._ctx.socket(zmq.SUB)
        self._sock.setsockopt(zmq.RCVHWM, 4)
        self._sock.setsockopt(zmq.LINGER, 0)
        self._sock.setsockopt(zmq.SUBSCRIBE, b"")
        self._sock.connect(self.endpoint)

    def read(self, timeout: float = 1.0) -> RgbdFrame:
        """Latest frame (drops the backlog)."""
        assert self._sock is not None, "start() first"
        if not self._sock.poll(int(timeout * 1000)):
            raise TimeoutError(f"no frame from the simulator on {self.endpoint} (is it running?)")
        parts = self._sock.recv_multipart()
        while self._sock.poll(0):  # drop the backlog, keep the newest frame
            parts = self._sock.recv_multipart()
        return decode_frame(parts)

    def stop(self) -> None:
        """Close the socket."""
        if self._sock is not None:
            self._sock.close()
            self._sock = None
