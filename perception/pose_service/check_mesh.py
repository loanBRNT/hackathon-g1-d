#!/usr/bin/env python3
"""Check that the crate mesh is 103 mm high and in metres, as FoundationPose expects.

    python check_mesh.py ../crate_model/caisse.obj
    python check_mesh.py ../crate_model/caisse.obj --write      # -> caisse_scaled.obj if scaling is needed

The service applies the same scaling when it loads the mesh anyway. Exit code 0 when no scaling is needed.
"""

from __future__ import annotations

import argparse
import os
import sys

from geometry import TARGET_HEIGHT_M, height_scale, load_obj_vertices


def write_scaled_obj(src: str, dst: str, s: float) -> None:
    """Copy an OBJ file with its vertices multiplied by s (normals, UVs and faces unchanged)."""
    with open(src) as fi, open(dst, 'w') as fo:
        for line in fi:
            if line.startswith('v '):
                x, y, z = (float(t) * s for t in line.split()[1:4])
                fo.write(f"v {x:.6f} {y:.6f} {z:.6f}\n")
            else:
                fo.write(line)


def main() -> int:
    """Print the mesh extent and the scale needed."""
    ap = argparse.ArgumentParser()
    ap.add_argument('mesh')
    ap.add_argument('--target-height', type=float, default=TARGET_HEIGHT_M, help='expected height (m)')
    ap.add_argument('--up-axis', type=int, default=2, choices=(0, 1, 2), help='vertical axis (0=x, 1=y, 2=z)')
    ap.add_argument('--write', action='store_true', help='write <name>_scaled.obj if scaling is needed')
    args = ap.parse_args()

    v = load_obj_vertices(args.mesh)
    ext = v.max(axis=0) - v.min(axis=0)
    s, h = height_scale(v, args.target_height, args.up_axis)
    print(f"{len(v)} vertices; extent x={ext[0]:.4f} y={ext[1]:.4f} z={ext[2]:.4f} (file units)")
    print(f"height (axis {args.up_axis}) = {h:.4f}; expected {args.target_height:.4f} m")
    if s == 1.0:
        print(f"OK: no scaling needed ({h * 1000:.1f} mm high)")
        return 0
    print("scaling needed: factor {:.6g} -> {:.1f} x {:.1f} x {:.1f} mm".format(s, *(ext * s * 1000)))
    if args.write:
        dst = os.path.splitext(args.mesh)[0] + '_scaled.obj'
        write_scaled_obj(args.mesh, dst, s)
        print(f"written: {dst}")
    return 1


if __name__ == '__main__':
    sys.exit(main())
