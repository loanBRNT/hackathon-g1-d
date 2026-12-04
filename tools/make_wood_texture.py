"""Generate the procedural dark-wood texture of the table (sim/mjcf/textures/dark_wood.png)."""

from pathlib import Path

import imageio.v3 as iio
import numpy as np

OUT = Path(__file__).resolve().parents[1] / "sim/mjcf/textures/dark_wood.png"


def main(w: int = 1024, h: int = 512, seed: int = 0) -> None:
    rng = np.random.default_rng(seed)
    y, x = np.mgrid[0:h, 0:w].astype(np.float32)
    # Grain along x: rings warped by low-frequency noise.
    warp = sum(rng.uniform(2, 8) * np.sin(2 * np.pi * (x / w * f + rng.uniform())) for f in (1, 2, 3))
    rings = np.sin(2 * np.pi * (y + warp) / rng.uniform(14, 18)) * 0.5 + 0.5
    fibers = rng.normal(0, 1, (h, 1)).repeat(w, 1) * 0.15 + rng.normal(0, 1, (h, w)) * 0.05
    v = np.clip(0.55 + 0.35 * rings ** 3 + fibers, 0, 1)
    base = np.array([0.075, 0.055, 0.045])  # almost black, warm
    img = np.clip(v[..., None] * base[None, None] * 1.6, 0, 1)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    iio.imwrite(OUT, (img * 255).astype(np.uint8))
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
