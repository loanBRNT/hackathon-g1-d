"""Crate localisation: RGB-D capture from the camera, pose from the pose service, grasps in the torso frame.

The pose service (perception/, FoundationPose on the GPU of our PC) only receives images. Nothing here talks
to the robot's motors: no DDS at all.
"""

from __future__ import annotations

import io
import json
import urllib.error
import urllib.request
import warnings
from dataclasses import dataclass, field

import numpy as np

from .camera.base import RgbdCamera, RgbdFrame
from .transforms import validate_transform


@dataclass
class CrateLocalization:
    """Answer of the pose service."""

    ok: bool                       # pose accepted by the quality check
    error: str | None
    T_cam_crate: np.ndarray | None  # crate frame (centre of the outer box) in the colour optical frame
    quality: dict = field(default_factory=dict)
    warnings: list[str] = field(default_factory=list)
    raw: dict = field(default_factory=dict)


def capture_rgbd(camera: RgbdCamera, n_depth: int = 5, timeout: float = 2.0) -> RgbdFrame:
    """Latest colour image and the per-pixel median of `n_depth` depth images (static scene).

    Args:
        camera: Started camera with depth and intrinsics.
        n_depth: Depth images in the median (reduces noise and holes).
        timeout: Seconds to wait for each image.

    Returns:
        Frame with the median depth, 0 where no image had a measurement.

    Raises:
        RuntimeError: The camera gives no depth or no intrinsics.
    """
    frames = [camera.read(timeout=timeout) for _ in range(max(1, n_depth))]
    last = frames[-1]
    if last.depth is None or last.K is None:
        raise RuntimeError(f"{last.source}: no depth or no intrinsics (camera.depth_endpoint of the profile?)")
    stack = np.stack([np.where(f.depth > 0, f.depth, np.nan) for f in frames])
    with warnings.catch_warnings():  # pixels never measured: "All-NaN slice"
        warnings.simplefilter("ignore", RuntimeWarning)
        depth = np.nan_to_num(np.nanmedian(stack, axis=0), nan=0.0).astype(np.float32)
    return RgbdFrame(stamp=last.stamp, color=last.color, depth=depth, K=last.K, frame_id=last.frame_id,
                     source=last.source)


class PoseServiceClient:
    """HTTP client of perception/pose_service/pose_service.py."""

    def __init__(self, url: str, timeout: float = 60.0):
        """Create the client.

        Args:
            url: Base URL, e.g. http://127.0.0.1:8080.
            timeout: Seconds for one request (the first registration compiles GPU kernels).
        """
        self.url, self.timeout = url.rstrip("/"), timeout

    def health(self) -> dict:
        """GET /health.

        Returns:
            The service's answer (crate size of its mesh).
        """
        with urllib.request.urlopen(f"{self.url}/health", timeout=5.0) as answer:
            return json.load(answer)

    def localize(self, frame: RgbdFrame, mask: np.ndarray | None = None) -> CrateLocalization:
        """POST /localize with the frame.

        Args:
            frame: Colour, depth in metres aligned to colour, intrinsics.
            mask: Optional boolean crate mask (otherwise the service segments by colour).

        Returns:
            The localisation; ok is False if the crate was not found or failed the quality check.

        Raises:
            urllib.error.URLError: Service unreachable.
        """
        arrays = {"color": frame.color, "depth_mm": np.clip(np.round(frame.depth * 1000.0), 0, 65535).astype(np.uint16),
                  "K": np.asarray(frame.K, np.float64)}
        if mask is not None:
            arrays["mask"] = mask.astype(np.uint8)
        body = io.BytesIO()
        np.savez_compressed(body, **arrays)
        request = urllib.request.Request(f"{self.url}/localize", data=body.getvalue(), method="POST",
                                         headers={"Content-Type": "application/octet-stream"})
        try:
            with urllib.request.urlopen(request, timeout=self.timeout) as answer:
                raw = json.load(answer)
        except urllib.error.HTTPError as e:  # 4xx / 5xx: the body still carries the error
            raw = json.loads(e.read() or b"{}")
            raw.setdefault("error", f"HTTP {e.code}")
            raw["ok"] = False
        T = raw.get("T_cam_crate")
        return CrateLocalization(
            ok=bool(raw.get("ok")), error=raw.get("error"),
            T_cam_crate=validate_transform(np.asarray(T, dtype=float), "T_cam_crate") if T is not None else None,
            quality=raw.get("quality", {}), warnings=raw.get("warnings", []), raw=raw)


def unavailable(error: Exception, service_url: str) -> str:
    """Explain which of the camera or the pose service is missing, and what to run.

    Args:
        error: Exception raised while reaching them.
        service_url: URL of the pose service.

    Returns:
        A one-line message.
    """
    if isinstance(error, urllib.error.URLError) or "Connection refused" in str(error):
        return f"pose service not answering at {service_url}: start it with tools/pose_service.sh start ({error})"
    return f"camera unavailable (simulator or robot streams running?): {error}"
