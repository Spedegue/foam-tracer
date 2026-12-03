#!/usr/bin/env python3
"""Storage case for the two 32x32x50 mm reference blocks (+ folded A4 sheet).

Base: two upright pockets (marker faces up, never touching anything) and a slot for the
A4 sheet folded 4 times (52.5 x 74 mm). Lid: telescoping cap that slides over the base's
neck and clicks onto two small ridges. The roof sits 3 mm above the marker faces.

Usage: python make_case.py [outdir]
"""
import sys
from pathlib import Path
import manifold3d as m3d
import numpy as np
import trimesh

BLOCK, BLOCK_H = 32.0, 50.0
FIT = 0.4            # per-side clearance block -> pocket
LID_FIT = 0.25       # per-side clearance neck -> lid
WALL = 3.6           # outer wall of base (lower part)
LID_WALL = 1.6
INSET = LID_WALL + LID_FIT   # neck inset per side
DIV = 2.4
SLOT_W, SLOT_L = 3.6, 77.0
FLOOR = 2.0
POCKET_D = 34.0
STEP_Z = 18.0        # shoulder height where the lid sits
ROOF, AIR = 2.0, 3.0
R = 3.0              # outer corner radius
SEG = 64

P = BLOCK + 2 * FIT
W = SLOT_L + 2 * WALL
D = WALL + P + DIV + SLOT_W + WALL
BASE_H = FLOOR + POCKET_D
CEIL = FLOOR + BLOCK_H + AIR
LID_H = CEIL + ROOF - STEP_Z


def box(x0, y0, z0, x1, y1, z1):
    return m3d.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def rrect(w, d, z0, z1, r):
    cs = [m3d.Manifold.cylinder(z1 - z0, r, r, SEG).translate([sx * (w / 2 - r), sy * (d / 2 - r), z0])
          for sx in (-1, 1) for sy in (-1, 1)]
    return m3d.Manifold.batch_hull(cs)


def ridge(y, z, r, length):
    """Horizontal cylinder along X, used as a detent ridge (base) or groove (lid)."""
    return m3d.Manifold.cylinder(length, r, r, SEG).rotate([0, 90, 0]).translate([-length / 2, y, z])


y_pocket = -D / 2 + WALL + P / 2
y_slot = D / 2 - WALL - SLOT_W / 2
x_pocket = 19.5
DET_Z = STEP_Z + 9.0
DET_R, DET_OUT = 0.8, 0.5


def base():
    b = rrect(W, D, 0, STEP_Z, R) + rrect(W - 2 * INSET, D - 2 * INSET, 0, BASE_H, R - INSET)
    # detent ridges on long faces of the neck
    for s in (-1, 1):
        yf = s * (D / 2 - INSET)
        b = b + ridge(yf - s * (DET_R - DET_OUT), DET_Z, DET_R, 24)
    # block pockets with corner reliefs and lead-in chamfer
    for sx in (-1, 1):
        cx = sx * x_pocket
        b = b - box(cx - P / 2, y_pocket - P / 2, FLOOR, cx + P / 2, y_pocket + P / 2, BASE_H + 1)
        for dx in (-1, 1):
            for dy in (-1, 1):
                b = b - m3d.Manifold.cylinder(POCKET_D + 1, 1.0, 1.0, 24).translate(
                    [cx + dx * (P / 2 - 0.3), y_pocket + dy * (P / 2 - 0.3), FLOOR])
        ch = 0.8
        b = b - m3d.Manifold.extrude(m3d.CrossSection.square([P, P], True), ch, 0, 0,
                                     [(P + 2 * ch) / P, (P + 2 * ch) / P]).translate([cx, y_pocket, BASE_H - ch + 0.001])
    # sheet slot
    b = b - box(-SLOT_L / 2, y_slot - SLOT_W / 2, FLOOR, SLOT_L / 2, y_slot + SLOT_W / 2, BASE_H + 1)
    # finger scoops under the lid edge, middle of each long side
    for s in (-1, 1):
        y0 = D / 2 + 0.01 if s > 0 else -D / 2 + 1.49
        b = b - m3d.Manifold.cylinder(1.5, 6, 6, SEG).rotate([90, 0, 0]).translate([0, y0, STEP_Z])
    return b


def lid():
    l = rrect(W, D, 0, LID_H, R) - rrect(W - 2 * INSET + 2 * LID_FIT, D - 2 * INSET + 2 * LID_FIT, -1, LID_H - ROOF, R - INSET + LID_FIT)
    # detent grooves (lid is modelled open side down, z=0 at shoulder)
    for s in (-1, 1):
        yf = s * (D / 2 - INSET)
        l = l - ridge(yf - s * (DET_R - DET_OUT), DET_Z - STEP_Z, DET_R + 0.15, 26)
    # small lead-in chamfer at the open edge
    ch = 0.6
    iw, idp = W - 2 * INSET + 2 * LID_FIT, D - 2 * INSET + 2 * LID_FIT
    l = l - m3d.Manifold.extrude(m3d.CrossSection.square([iw + 2 * ch, idp + 2 * ch], True), ch + 0.01, 0, 0,
                                 [iw / (iw + 2 * ch), idp / (idp + 2 * ch)]).translate([0, 0, -0.01])
    return l


def save(man, path):
    m = man.to_mesh()
    t = trimesh.Trimesh(vertices=np.asarray(m.vert_properties)[:, :3], faces=np.asarray(m.tri_verts))
    assert t.is_watertight, path
    t.export(path)
    return t


if __name__ == "__main__":
    out = Path(sys.argv[1] if len(sys.argv) > 1 else ".")
    out.mkdir(parents=True, exist_ok=True)
    b, l = base(), lid()
    tb = save(b, out / "case_base.stl")
    # lid printed roof-down: flip so the roof is on the bed
    lp = l.mirror([0, 0, 1]).translate([0, 0, LID_H])
    tl = save(lp, out / "case_lid.stl")
    # assembly preview: blocks + lid in place, to check clearances
    blocks = m3d.Manifold()
    for sx in (-1, 1):
        blocks = blocks + box(sx * x_pocket - BLOCK / 2, y_pocket - BLOCK / 2, FLOOR, sx * x_pocket + BLOCK / 2, y_pocket + BLOCK / 2, FLOOR + BLOCK_H)
    sheet = box(-37.1, y_slot - 0.8, FLOOR, 37.1, y_slot + 0.8, FLOOR + 52.5)
    lid_in_place = l.translate([0, 0, STEP_Z])
    for name, a, c in [("blocks/base", blocks, b), ("blocks/lid", blocks, lid_in_place),
                       ("sheet/base", sheet, b), ("sheet/lid", sheet, lid_in_place), ("lid/base", lid_in_place, b)]:
        print(f"overlap {name}: {(a ^ c).volume():.3f} mm^3")
    print(f"base {W:.1f} x {D:.1f} x {BASE_H:.1f} mm, lid {W:.1f} x {D:.1f} x {LID_H:.1f} mm, "
          f"closed height {STEP_Z + LID_H:.1f} mm; roof clearance above markers {CEIL - FLOOR - BLOCK_H:.1f} mm")
    print("bounds base", tb.bounds.tolist(), "lid", tl.bounds.tolist())
