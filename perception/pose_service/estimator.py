"""FoundationPose wrapper (model-based, one-shot registration) for the crate.

Additions to FoundationPose's run_demo.py usage:
- mesh height check / scaling (the crate is 103 mm high);
- numpy replacement of the C++ extension mycpp (only nvdiffrast is compiled);
- refiner and scorer run in batches sized for the GPU memory, halved automatically on out-of-memory.
"""

from __future__ import annotations

import logging
import os
import sys

import numpy as np
from geometry import TARGET_HEIGHT_M, height_scale

log = logging.getLogger("pose_service.fp")

REFINER_RUN = '2023-10-28-18-33-37'
SCORER_RUN = '2024-01-11-20-02-45'


class NumpyMyCpp:
    """numpy equivalent of mycpp.cluster_poses (FoundationPose/mycpp/src/app/pybind_api.cpp)."""

    @staticmethod
    def cluster_poses(angle_diff, dist_diff, poses_in, symmetry_tfs):
        """Keep the poses that differ from the kept ones by more than angle_diff (deg) or dist_diff (m)."""
        poses_in = np.asarray(poses_in, dtype=np.float64)
        sym_R = np.asarray(symmetry_tfs, dtype=np.float64)[:, :3, :3]
        thr = np.deg2rad(angle_diff)
        out = [poses_in[0]]
        for P in poses_in[1:]:
            kept = np.stack(out)
            near = np.linalg.norm(kept[:, :3, 3] - P[:3, 3], axis=1) < dist_diff
            if near.any():
                Rp = P[:3, :3] @ sym_R                                # (S,3,3) = R(P @ tf)
                tr = np.einsum('mij,sij->ms', kept[near, :3, :3], Rp)   # trace(Rc^T Rp)
                if (np.arccos(np.clip((tr - 1.0) / 2.0, -1.0, 1.0)) < thr).any():
                    continue
            out.append(P)
        return out


def import_foundationpose(fp_dir: str):
    """Import FoundationPose's `estimater` module from `fp_dir`, with the numpy cluster_poses if needed."""
    fp_dir = os.path.abspath(os.path.expanduser(fp_dir))
    if not os.path.isfile(os.path.join(fp_dir, 'estimater.py')):
        raise SystemExit(f"FoundationPose not found in {fp_dir} (--fp-dir or FOUNDATIONPOSE_DIR)")
    for run in (REFINER_RUN, SCORER_RUN):
        p = os.path.join(fp_dir, 'weights', run, 'model_best.pth')
        if not os.path.isfile(p):
            raise SystemExit(f"missing weights: {p} (see perception/README.md)")
    sys.path.insert(0, fp_dir)
    import estimater  # noqa: E402  (FoundationPose)
    mycpp = getattr(estimater, 'mycpp', None)
    if not callable(getattr(mycpp, 'cluster_poses', None)):
        log.info("mycpp not compiled: numpy cluster_poses")
        estimater.mycpp = NumpyMyCpp()
    return estimater


def _is_oom(e):
    return 'out of memory' in str(e).lower()


class CratePoseEstimator:
    """FoundationPose loaded once with the crate mesh; `register` estimates T_cam_mesh."""

    def __init__(self, fp_dir, mesh_path, target_height=TARGET_HEIGHT_M, up_axis=2,
                 est_refine_iter=5, refine_chunk=None, score_chunk=None, debug_dir='/tmp/fp_debug'):
        """Load FoundationPose, its weights and the crate mesh (scaled to target_height if needed).

        Args:
            fp_dir: FoundationPose source directory, with weights/.
            mesh_path: Crate mesh (OBJ).
            target_height: Real height of the crate (m).
            up_axis: Vertical axis of the mesh.
            est_refine_iter: Refinement iterations.
            refine_chunk: Hypotheses per refiner batch (default: from the GPU memory).
            score_chunk: Hypotheses per scorer batch, 0 = all (default: from the GPU memory).
            debug_dir: FoundationPose debug directory.
        """
        os.environ.setdefault('PYTORCH_CUDA_ALLOC_CONF', 'expandable_segments:True')
        estimater = import_foundationpose(fp_dir)
        import nvdiffrast.torch as dr
        import torch
        import trimesh
        self.torch = torch
        if not torch.cuda.is_available():
            raise SystemExit("CUDA unavailable: run the container with --gpus all")
        props = torch.cuda.get_device_properties(0)
        vram_gb = props.total_memory / 1024 ** 3
        log.info("GPU: %s (%.1f GB)", props.name, vram_gb)

        # --- mesh: the crate must be target_height high
        mesh = trimesh.load(mesh_path, force='mesh')
        s, h = height_scale(np.asarray(mesh.vertices), target_height, up_axis)
        if s != 1.0:
            log.warning("mesh height %.4f (expected %.3f m): scaled by %.6g", h, target_height, s)
            mesh.apply_scale(s)
        else:
            log.info("mesh height %.4f m: no scaling", h)
        self.mesh_scale = s
        self.vertices = np.asarray(mesh.vertices, dtype=np.float64)

        # --- batch sizes from the GPU memory (halved on out-of-memory)
        if vram_gb < 6:
            auto = (32, 64)
        elif vram_gb < 12:
            auto = (128, 0)
        else:
            auto = (1024, 0)
        self.refine_chunk = refine_chunk or auto[0]
        self.score_chunk = auto[1] if score_chunk is None else score_chunk  # 0 = all hypotheses at once
        self.est_refine_iter = est_refine_iter

        self.scorer = estimater.ScorePredictor()
        self.refiner = estimater.PoseRefinePredictor()
        self._wrap_refiner()
        self._wrap_scorer()
        self.est = estimater.FoundationPose(
            model_pts=mesh.vertices, model_normals=mesh.vertex_normals, mesh=mesh,
            scorer=self.scorer, refiner=self.refiner, glctx=dr.RasterizeCudaContext(),
            debug=0, debug_dir=debug_dir)
        log.info("%d rotation hypotheses; batches refiner=%d scorer=%s", len(self.est.rot_grid),
                 self.refine_chunk, self.score_chunk or "all")

    # ------------------------------------------------------------------ batches
    def _wrap_refiner(self):
        orig = self.refiner.predict
        torch = self.torch

        def predict(*args, **kw):
            poses = kw.get('ob_in_cams')
            if args or poses is None or len(poses) <= self.refine_chunk:
                return orig(*args, **kw)
            # Each hypothesis is refined independently: batching does not change the result.
            outs = []
            for i in range(0, len(poses), self.refine_chunk):
                out, _ = orig(**dict(kw, ob_in_cams=poses[i:i + self.refine_chunk], get_vis=False))
                outs.append(out)
            return torch.cat(outs, dim=0), None

        self.refiner.predict = predict

    def _wrap_scorer(self):
        orig = self.scorer.predict
        torch = self.torch

        def predict(*args, **kw):
            poses = kw.get('ob_in_cams')
            c = self.score_chunk
            self._score_offset = 0.0
            if args or poses is None or not c or len(poses) <= c:
                return orig(*args, **kw)
            # The scorer compares hypotheses with each other: tournament by batches, the best of each
            # batch go to the next round. Approximates the global ranking.
            poses = np.asarray(poses)
            final = np.full(len(poses), -1e9)
            cand = np.arange(len(poses))
            level = 0
            while True:
                if len(cand) <= c:
                    s, _ = orig(**dict(kw, ob_in_cams=poses[cand], get_vis=False))
                    final[cand] = s.float().cpu().numpy() + 1000.0 * (level + 1)
                    self._score_offset = 1000.0 * (level + 1)
                    break
                keep = []
                for i in range(0, len(cand), c):
                    ids = cand[i:i + c]
                    s, _ = orig(**dict(kw, ob_in_cams=poses[ids], get_vis=False))
                    s = s.float().cpu().numpy()
                    final[ids] = s + 1000.0 * level
                    keep.append(ids[np.argsort(-s)[:max(1, len(ids) // 4)]])
                cand = np.concatenate(keep)
                level += 1
            return torch.as_tensor(final, dtype=torch.float32, device='cuda'), None

        self.scorer.predict = predict

    # ------------------------------------------------------------------ estimation
    def register(self, K, rgb, depth, mask, iteration=None):
        """Estimate the pose of the mesh in the camera.

        Args:
            K: 3x3 intrinsics of the colour image.
            rgb: (H, W, 3) uint8 RGB image.
            depth: (H, W) float32 depth in metres aligned to rgb, 0 = invalid.
            mask: (H, W) boolean mask of the crate.
            iteration: Refinement iterations (default: est_refine_iter).

        Returns:
            4x4 T_cam_mesh.
        """
        torch = self.torch
        it = self.est_refine_iter if iteration is None else iteration
        while True:
            try:
                pose = self.est.register(K=np.asarray(K, dtype=np.float64), rgb=rgb, depth=depth,
                                         ob_mask=mask.astype(bool), iteration=it)
                return np.asarray(pose, dtype=np.float64).reshape(4, 4)
            except RuntimeError as e:  # torch.cuda.OutOfMemoryError is a RuntimeError
                if not _is_oom(e) or self.refine_chunk <= 8:
                    raise
                torch.cuda.empty_cache()
                n = len(self.est.rot_grid)
                self.refine_chunk = max(8, self.refine_chunk // 2)
                self.score_chunk = max(16, (self.score_chunk or n) // 2)
                log.warning("GPU out of memory: retry with batches refiner=%d scorer=%d",
                            self.refine_chunk, self.score_chunk)

    def best_score(self):
        """FoundationPose score of the best hypothesis (relative: to compare runs, not a probability)."""
        scores = getattr(self.est, 'scores', None)
        if scores is None or not len(scores):
            return float('nan')
        return float(scores[0]) - getattr(self, '_score_offset', 0.0)

    def warmup(self, K, shape):
        """Register a synthetic scene once: compiles the kernels (warp, nvdiffrast) before the first request."""
        H, W = shape
        rgb = np.full((H, W, 3), 128, np.uint8)
        depth = np.full((H, W), 0.6, np.float32)
        mask = np.zeros((H, W), bool)
        mask[H // 3:2 * H // 3, W // 3:2 * W // 3] = True
        self.register(K, rgb, depth, mask, iteration=1)
