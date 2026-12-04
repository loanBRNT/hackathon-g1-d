"""Crate pose service: RGB-D image in, crate pose out (FoundationPose, GPU). Runs on our PC, in Docker.

It opens no camera and never talks to the robot: the client (g1d_control.localization) sends the images.

    pose_service.py serve [--host 127.0.0.1] [--port 8080]       # HTTP service, model loaded once
    pose_service.py replay CAPTURE_DIR                            # offline: color.png, depth.png, K.txt[, mask.png]

HTTP API:
    GET  /health      {"ok": true, "crate_size_m": [...]}
    POST /localize    body: .npz with color (H, W, 3) uint8 RGB, depth_mm (H, W) uint16 aligned to color,
                      K (3, 3) float64, optional mask (H, W) uint8. Answer: JSON (see `Localizer.localize`).
    GET  /vis.png     visualisation of the last request

Every request is archived in --out-dir/<time>/ (capture/, result.json, vis.png) and can be replayed.
"""

from __future__ import annotations

import argparse
import datetime
import io
import json
import logging
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path

import cv2
import numpy as np
from geometry import convex_hull_mask, draw_result, mask_iou, mesh_to_crate, orthonormalize, silhouette_mask
from segmentation import color_mask, load_hsv

log = logging.getLogger("pose_service")
HERE = Path(__file__).resolve().parent
DEFAULT_MESH = os.environ.get("CRATE_MESH", str(HERE.parent / "crate_model" / "caisse.obj"))
MAX_BODY = 32 * 1024 * 1024


class Localizer:
    """Mask (colour or given), FoundationPose registration, quality check, visualisation."""

    def __init__(self, args: argparse.Namespace):
        """Load the model (GPU) and the colour thresholds from the command line options."""
        from estimator import CratePoseEstimator  # GPU, imported only when used

        self.args = args
        self.hsv = load_hsv(args.hsv)
        self.estimator = CratePoseEstimator(args.fp_dir, args.mesh, est_refine_iter=args.est_refine_iter)
        self.vertices = self.estimator.vertices
        self.T_mesh_crate = mesh_to_crate(self.vertices)
        self.crate_size = np.ptp(self.vertices, axis=0)

    def localize(self, rgb: np.ndarray, depth: np.ndarray, K: np.ndarray,
                 mask: np.ndarray | None = None) -> tuple[dict, np.ndarray | None]:
        """Estimate the crate pose.

        Args:
            rgb: (H, W, 3) uint8 RGB image.
            depth: (H, W) float32 depth in metres aligned to rgb, 0 = invalid.
            K: 3x3 intrinsics of the colour image.
            mask: Optional boolean crate mask; otherwise found by colour.

        Returns:
            (result, BGR visualisation or None). result: ok, error, T_cam_mesh, T_cam_crate (4x4 lists),
            quality {mask_iou, min_iou, fp_score, mask_source}, warnings, timing_s.
        """
        result = {"ok": False, "error": None, "warnings": [], "image_size": [rgb.shape[1], rgb.shape[0]]}
        depth = np.where((depth > 0.1) & (depth < self.args.zfar), depth, 0.0).astype(np.float32)
        source = "request"
        if mask is None:
            mask, source = color_mask(rgb, self.hsv, depth=depth), "colour"
        if mask is None or not mask.any():
            result["error"] = "crate not found by colour (calibrate segmentation.py, or send a mask)"
            return result, None

        t0 = time.monotonic()
        T_cam_mesh = orthonormalize(self.estimator.register(K, rgb, depth, mask))
        T_cam_crate = T_cam_mesh @ self.T_mesh_crate
        iou = mask_iou(silhouette_mask(self.vertices, T_cam_mesh, K, mask.shape), convex_hull_mask(mask))
        if mask[0].any() or mask[-1].any() or mask[:, 0].any() or mask[:, -1].any():
            result["warnings"].append("the crate touches the image border: less reliable pose")
        if iou < self.args.min_iou:
            result["warnings"].append(f"low silhouette / mask overlap ({iou:.2f} < {self.args.min_iou})")
        ok = iou >= self.args.min_iou and 0.1 < T_cam_crate[2, 3] < self.args.zfar
        result.update(
            ok=bool(ok), error=None if ok else "quality check failed",
            T_cam_mesh=T_cam_mesh.tolist(), T_cam_crate=T_cam_crate.tolist(),
            quality={"mask_iou": round(iou, 3), "min_iou": self.args.min_iou,
                     "fp_score": self.estimator.best_score(), "mask_source": source},
            timing_s={"register": round(time.monotonic() - t0, 2)},
        )
        t = T_cam_crate[:3, 3] * 100
        lines = [f"{'OK' if ok else 'CHECK'}  IoU={iou:.2f}", f"cam->crate x={t[0]:.1f} y={t[1]:.1f} z={t[2]:.1f} cm"]
        return result, draw_result(rgb, mask, self.vertices, T_cam_mesh, T_cam_crate, K, lines)

    def archive(self, rgb: np.ndarray, depth: np.ndarray, K: np.ndarray, mask: np.ndarray | None,
                result: dict, vis: np.ndarray | None) -> Path:
        """Save a request so that it can be replayed (`replay` mode).

        Args:
            rgb: Colour image.
            depth: Depth in metres.
            K: Intrinsics.
            mask: Mask sent with the request, if any.
            result: Answer.
            vis: Visualisation.

        Returns:
            The archive directory.
        """
        out = Path(self.args.out_dir) / datetime.datetime.now().strftime("%Y%m%d-%H%M%S-%f")
        save_capture(out / "capture", rgb, depth, K, mask)
        (out / "result.json").write_text(json.dumps(result, indent=2))
        if vis is not None:
            cv2.imwrite(str(out / "vis.png"), vis)
        return out


# ---------------------------------------------------------------------------------------------- captures
def save_capture(directory: Path, rgb: np.ndarray, depth: np.ndarray, K: np.ndarray,
                 mask: np.ndarray | None = None) -> None:
    """Write color.png, depth.png (uint16 mm), K.txt and mask.png (FoundationPose demo layout).

    Args:
        directory: Created if needed.
        rgb: (H, W, 3) uint8 RGB.
        depth: (H, W) depth in metres.
        K: 3x3 intrinsics.
        mask: Optional boolean mask.
    """
    directory.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(directory / "color.png"), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
    cv2.imwrite(str(directory / "depth.png"), np.clip(depth * 1000.0, 0, 65535).astype(np.uint16))
    np.savetxt(directory / "K.txt", K)
    if mask is not None:
        cv2.imwrite(str(directory / "mask.png"), mask.astype(np.uint8) * 255)


def load_capture(directory: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray | None]:
    """Read a capture written by `save_capture`.

    Args:
        directory: Capture directory.

    Returns:
        (rgb, depth in metres, K, mask or None).
    """
    bgr = cv2.imread(str(directory / "color.png"), cv2.IMREAD_COLOR)
    depth = cv2.imread(str(directory / "depth.png"), cv2.IMREAD_UNCHANGED)
    if bgr is None or depth is None or depth.dtype != np.uint16 or depth.shape != bgr.shape[:2]:
        raise SystemExit(f"{directory}: needs color.png and a uint16 depth.png (mm) of the same size")
    mask_path = directory / "mask.png"
    mask = cv2.imread(str(mask_path), cv2.IMREAD_GRAYSCALE) > 127 if mask_path.exists() else None
    K = np.loadtxt(directory / "K.txt").reshape(3, 3)
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), depth.astype(np.float32) / 1000.0, K, mask


def decode_request(body: bytes) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray | None]:
    """Decode the .npz body of POST /localize (no pickle).

    Args:
        body: Request body.

    Returns:
        (rgb, depth in metres, K, mask or None).
    """
    with np.load(io.BytesIO(body), allow_pickle=False) as npz:
        rgb, depth_mm, K = npz["color"], npz["depth_mm"], npz["K"].astype(np.float64)
        mask = npz["mask"].astype(bool) if "mask" in npz.files else None
    if rgb.dtype != np.uint8 or rgb.ndim != 3 or depth_mm.dtype != np.uint16 or depth_mm.shape != rgb.shape[:2]:
        raise ValueError("expected color (H, W, 3) uint8 and depth_mm (H, W) uint16")
    if K.shape != (3, 3) or (mask is not None and mask.shape != depth_mm.shape):
        raise ValueError("expected K (3, 3) and mask (H, W)")
    return rgb, depth_mm.astype(np.float32) / 1000.0, K, mask


# ---------------------------------------------------------------------------------------------- HTTP
def serve(localizer: Localizer, host: str, port: int) -> None:
    """HTTP service, one request at a time (one GPU model).

    Args:
        localizer: Loaded model.
        host: Address to bind (127.0.0.1: this PC only).
        port: TCP port.
    """
    lock = threading.Lock()
    last_vis: dict[str, np.ndarray | None] = {"vis": None}

    class Handler(BaseHTTPRequestHandler):
        def _send(self, code: int, body: dict | bytes, ctype: str = "application/json") -> None:
            data = body if isinstance(body, bytes) else json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self) -> None:  # noqa: N802 (http.server API)
            if self.path == "/health":
                self._send(200, {"ok": True, "crate_size_m": localizer.crate_size.round(4).tolist()})
            elif self.path == "/vis.png" and last_vis["vis"] is not None:
                self._send(200, cv2.imencode(".png", last_vis["vis"])[1].tobytes(), "image/png")
            else:
                self._send(404, {"ok": False, "error": "GET /health, GET /vis.png, POST /localize"})

        def do_POST(self) -> None:  # noqa: N802 (http.server API)
            if self.path != "/localize":
                return self._send(404, {"ok": False, "error": "unknown route"})
            length = int(self.headers.get("Content-Length", 0))
            if not 0 < length <= MAX_BODY:
                return self._send(413, {"ok": False, "error": "missing or too large body"})
            try:
                rgb, depth, K, mask = decode_request(self.rfile.read(length))
            except (ValueError, KeyError, OSError) as e:
                return self._send(400, {"ok": False, "error": f"bad request: {e}"})
            try:
                with lock:
                    result, vis = localizer.localize(rgb, depth, K, mask)
                    result["archive"] = str(localizer.archive(rgb, depth, K, mask, result, vis))
                    last_vis["vis"] = vis
                self._send(200, result)
            except Exception as e:  # the service stays up; the client sees the error
                log.exception("localization failed")
                self._send(500, {"ok": False, "error": f"{type(e).__name__}: {e}"})

        def log_message(self, fmt: str, *args) -> None:
            log.info("%s %s", self.address_string(), fmt % args)

    httpd = HTTPServer((host, port), Handler)
    log.info("ready: POST http://%s:%d/localize", host, port)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        httpd.server_close()


def main() -> int:
    """Command line: `serve` or `replay`."""
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("mode", choices=("serve", "replay"))
    parser.add_argument("capture", nargs="?", type=Path, help="replay: capture directory")
    parser.add_argument("--host", default="127.0.0.1", help="0.0.0.0 to accept other machines (no authentication)")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--fp-dir", default=os.environ.get("FOUNDATIONPOSE_DIR", "/opt/FoundationPose"))
    parser.add_argument("--mesh", default=DEFAULT_MESH)
    parser.add_argument("--hsv", default="hsv_crate.json", help="colour thresholds (segmentation.py)")
    parser.add_argument("--min-iou", type=float, default=0.6, help="quality check threshold")
    parser.add_argument("--zfar", type=float, default=2.0, help="depth kept (m)")
    parser.add_argument("--est-refine-iter", type=int, default=5)
    parser.add_argument("--out-dir", default="out", help="archive of the requests")
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(levelname)s %(message)s",
                        datefmt="%H:%M:%S")
    if (args.mode == "replay") != (args.capture is not None):
        parser.error("replay needs a capture directory, serve does not take one")

    localizer = Localizer(args)
    if args.mode == "serve":
        rgb = np.full((480, 640, 3), 128, np.uint8)
        localizer.estimator.warmup(np.array([[600.0, 0, 320], [0, 600.0, 240], [0, 0, 1]]), rgb.shape[:2])
        serve(localizer, args.host, args.port)
        return 0
    rgb, depth, K, mask = load_capture(args.capture)
    result, vis = localizer.localize(rgb, depth, K, mask)
    result["archive"] = str(localizer.archive(rgb, depth, K, mask, result, vis))
    print(json.dumps(result, indent=2))
    return 0 if result["ok"] else 3


if __name__ == "__main__":
    raise SystemExit(main())
