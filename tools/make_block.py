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


SEGMENTS = {4: "bcfg", 5: "acdfg"}
DIGIT_W, DIGIT_H, STROKE, ENGRAVE = 10.0, 18.0, 2.4, 0.8


def digit_cut(mid, h):
    """Seven-segment ID number engraved 0.8 mm into the front and back faces, so the blocks
    can be told apart by eye. (The app works with either block on either footprint.)"""
    W, H, t = DIGIT_W, DIGIT_H, STROKE
    seg = {"a": (0, H - t, W, H), "d": (0, 0, W, t), "g": (0, H / 2 - t / 2, W, H / 2 + t / 2),
           "f": (0, H / 2, t, H), "e": (0, 0, t, H / 2), "b": (W - t, H / 2, W, H), "c": (W - t, 0, W, H / 2)}
    z0 = (h - RELIEF) / 2 - H / 2
    cut = None
    for k in SEGMENTS[mid]:
        u0, v0, u1, v1 = seg[k]
        front = m3d.Manifold.cube([u1 - u0, ENGRAVE + 1, v1 - v0]).translate([BASE / 2 - W / 2 + u0, -1, z0 + v0])
        # back face is read from behind, so mirror u
        back = m3d.Manifold.cube([u1 - u0, ENGRAVE + 1, v1 - v0]).translate([BASE / 2 + W / 2 - u1, BASE - ENGRAVE, z0 + v0])
        for c in (front, back):
            cut = c if cut is None else cut + c
    return cut


def parts(mid, h):
    """(black body, white top) for a two-part / two-colour print."""
    body = m3d.Manifold.extrude(square(0, 0, BASE, BASE), h - RELIEF) - digit_cut(mid, h)
    white2d = square(0, 0, BASE, BASE) - black_region(mid)
    top = m3d.Manifold.extrude(white2d, RELIEF).translate([0, 0, h - RELIEF])
    return to_trimesh(body), to_trimesh(top)


def block(mid, h, relief=True):
    """Single-part block: the black cells are 0.6 mm recesses in the top (colour change at h - 0.6)."""
    solid = m3d.Manifold.extrude(square(0, 0, BASE, BASE), h)
    if mid in SEGMENTS:
        solid = solid - digit_cut(mid, h)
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
    block(0, h, relief=False).export(out / f"ref_block_plain_{h:.0f}mm.stl")
    (out / "two_part").mkdir(exist_ok=True)
    for mid in (4, 5):
        body, top = parts(mid, h)
        assert body.is_watertight and top.is_watertight
        body.export(out / "two_part" / f"ref_block_{mid}_black_body.stl")
        top.export(out / "two_part" / f"ref_block_{mid}_white_top.stl")
    print(f"wrote blocks, height {h} mm, colour change at Z = {h - RELIEF:.2f} mm")


if __name__ == "__main__":
    main()
