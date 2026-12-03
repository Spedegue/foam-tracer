#!/usr/bin/env python3
"""Generate 3D-printable reference blocks (IDs 4 and 5) as STL.

Usage: python make_block.py [height_mm] [outdir]

Each block is a 32 x 32 mm column. Its top 0.6 mm is a relief of the ArUco marker: the white
cells (and a 4 mm white surround) stand proud, the black cells are recesses.

Single-nozzle two-colour print (no AMS needed):
  * print in BLACK filament,
  * add a pause / filament change at the layer where Z = height - 0.6 mm,
  * swap to WHITE and resume.
The recesses then show the black layer below. Measure the finished height with calipers
(to the white top surface) and enter it in the app.

Also writes a plain block (no relief) for the paper-marker option.
"""
import sys
from pathlib import Path

import cv2
import manifold3d as m3d
import numpy as np
import trimesh

BASE = 32.0
MARKER = 24.0
RELIEF = 0.6
GAP = 0.1  # black cells that only touch at a corner are separated by this much (avoids non-manifold pinch points)


def bits(mid):
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    return cv2.aruco.generateImageMarker(d, mid, 6) < 128  # True = black


def square(x0, y0, x1, y1):
    return m3d.CrossSection([[(x0, y0), (x1, y0), (x1, y1), (x0, y1)]])


def black_region(mid):
    """2D union of the marker's black cells (exact 4 mm grid), shrunk by GAP/2 so corner-only
    contacts become small gaps instead of pinch points. Marker row 0 sits at +Y, so it reads
    upright from above with +Y away from you."""
    b = bits(mid)
    cell = MARKER / 6
    off = (BASE - MARKER) / 2
    region = None
    for r in range(6):
        for c in range(6):
            if b[r, c]:
                y1 = BASE - off - r * cell
                sq = square(off + c * cell, y1 - cell, off + (c + 1) * cell, y1)
                region = sq if region is None else region + sq
    return region.offset(-GAP / 2, m3d.JoinType.Miter)


def to_trimesh(man):
    mesh = man.to_mesh()
    return trimesh.Trimesh(vertices=np.asarray(mesh.vert_properties)[:, :3], faces=np.asarray(mesh.tri_verts))


def parts(mid, h):
    """(black body, white top) for a two-part / two-colour print."""
    body = m3d.Manifold.extrude(square(0, 0, BASE, BASE), h - RELIEF)
    white2d = square(0, 0, BASE, BASE) - black_region(mid)
    top = m3d.Manifold.extrude(white2d, RELIEF).translate([0, 0, h - RELIEF])
    return to_trimesh(body), to_trimesh(top)


def block(mid, h, relief=True):
    """Single-part block: the black cells are 0.6 mm recesses in the top (colour change at h - 0.6)."""
    solid = m3d.Manifold.extrude(square(0, 0, BASE, BASE), h)
    if relief:
        solid = solid - m3d.Manifold.extrude(black_region(mid), RELIEF + 1).translate([0, 0, h - RELIEF])
    return to_trimesh(solid)


def main():
    h = float(sys.argv[1]) if len(sys.argv) > 1 else 50.0
    out = Path(sys.argv[2] if len(sys.argv) > 2 else ".")
    out.mkdir(parents=True, exist_ok=True)
    for mid in (4, 5):
        t = block(mid, h)
        assert t.is_watertight, "mesh not watertight"
        t.export(out / f"ref_block_{mid}_{h:.0f}mm_twocolour.stl")
    block(4, h, relief=False).export(out / f"ref_block_plain_{h:.0f}mm.stl")
    print(f"wrote blocks, height {h} mm, colour change at Z = {h - RELIEF:.2f} mm")


if __name__ == "__main__":
    main()
