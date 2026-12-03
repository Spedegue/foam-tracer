#!/usr/bin/env python3
"""Generate the foam-tracer reference sheet (PDF), its geometry JSON, and a raster PNG.

Usage:  python make_sheet.py A4|A3 [outdir]

Coordinates in the geometry JSON: mm, origin at the sheet's top-left corner, x right, y down.
Marker corners are listed TL, TR, BR, BL as the marker is drawn upright, which is the order
OpenCV's ArUco detector returns them in.

IDs: 0-3 corner markers (TL, TR, BR, BL), 4-5 reference blocks, 6+ edge markers.
"""
import json
import sys
from pathlib import Path

import cv2
import numpy as np
from reportlab.lib.units import mm
from reportlab.pdfgen import canvas

DICT = cv2.aruco.DICT_4X4_50

PAPERS = {
    # marker size, inset of marker outer edge from paper edge, markers per top/bottom edge,
    # markers per left/right edge (both counts include the corners)
    "A4": dict(W=210, H=297, M=20, inset=8, n_x=3, n_y=4),
    "A3": dict(W=297, H=420, M=24, inset=10, n_x=4, n_y=5),
}

BLOCK = dict(base=32.0, top_marker=24.0, nominal_height=50.0)
QUIET = 4.0  # white space kept clear around every marker (mm)


def marker_bits(mid):
    d = cv2.aruco.getPredefinedDictionary(DICT)
    img = cv2.aruco.generateImageMarker(d, mid, 6)  # 4x4 bits + 1-cell black border
    return (img < 128)  # True = black cell


def layout(paper):
    p = PAPERS[paper]
    W, H, M, e = p["W"], p["H"], p["M"], p["inset"]
    xs = np.linspace(e, W - e - M, p["n_x"])
    ys = np.linspace(e, H - e - M, p["n_y"])
    slots = []  # (x, y) top-left of marker, clockwise from TL
    slots += [(x, e) for x in xs]
    slots += [(W - e - M, y) for y in ys[1:]]
    slots += [(x, H - e - M) for x in xs[::-1][1:]]
    slots += [(e, y) for y in ys[::-1][1:-1]]
    corners = {(e, e): 0, (W - e - M, e): 1, (W - e - M, H - e - M): 2, (e, H - e - M): 3}
    markers = {}
    next_id = 6
    for s in slots:
        key = (float(s[0]), float(s[1]))
        mid = corners.get(key)
        if mid is None:
            mid = next_id
            next_id += 1
        markers[mid] = key

    inner = dict(x0=e + M + QUIET, y0=e + M + QUIET, x1=W - e - M - QUIET, y1=H - e - M - QUIET)
    # Bands just inside the marker ring hold the check bars; the work area is what's left.
    band_top, band_left = 11.0, 7.0
    work = dict(x0=inner["x0"] + band_left, y0=inner["y0"] + band_top, x1=inner["x1"], y1=inner["y1"])
    b = BLOCK["base"]
    blocks = [
        dict(id=4, base_center=[work["x1"] - 2 - b / 2, work["y0"] + 2 + b / 2]),   # top-right
        dict(id=5, base_center=[work["x0"] + 2 + b / 2, work["y1"] - 2 - b / 2]),   # bottom-left
    ]
    for bl in blocks:
        bl.update(base_size=b, top_marker_size=BLOCK["top_marker"], nominal_height=BLOCK["nominal_height"])
    hbar = dict(x0=(W - 150) / 2, x1=(W + 150) / 2, y=inner["y0"] + 3.0, length=150)
    vbar = dict(x=inner["x0"] + 3.0, y0=work["y0"] + 10, y1=work["y0"] + 110, length=100)
    return dict(p=p, markers=markers, inner=inner, work=work, blocks=blocks, hbar=hbar, vbar=vbar)


def geometry_json(paper, L):
    p = L["p"]
    M = p["M"]
    mk = {}
    for mid, (x, y) in sorted(L["markers"].items()):
        mk[str(mid)] = dict(size=M, corners=[[x, y], [x + M, y], [x + M, y + M], [x, y + M]])
    return {
        "version": 2,
        "paper": paper,
        "width_mm": p["W"],
        "height_mm": p["H"],
        "dictionary": "DICT_4X4_50",
        "coords": "mm, origin top-left of sheet, x right, y down; corners TL,TR,BR,BL",
        "markers": mk,
        "blocks": L["blocks"],
        "work_area": L["work"],
        "check_bars": {"horizontal": L["hbar"], "vertical": L["vbar"]},
    }


def draw_marker_pdf(c, H, mid, x, y, size):
    bits = marker_bits(mid)
    cell = size / 6.0
    c.setFillGray(0)
    for r in range(6):
        for col in range(6):
            if bits[r, col]:
                # PDF y is up; sheet y is down
                c.rect((x + col * cell) * mm, (H - (y + (r + 1) * cell)) * mm, cell * mm + 0.01, cell * mm + 0.01,
                       stroke=0, fill=1)


def make_pdf(paper, L, path):
    p = L["p"]
    W, H, M = p["W"], p["H"], p["M"]
    c = canvas.Canvas(str(path), pagesize=(W * mm, H * mm))
    c.setTitle(f"Foam tracer reference sheet {paper}")
    Y = lambda y: (H - y) * mm  # noqa: E731

    for mid, (x, y) in L["markers"].items():
        draw_marker_pdf(c, H, mid, x, y, M)
        c.setFont("Helvetica", 5)
        c.setFillGray(0.5)
        c.drawString((x + M + 1) * mm, Y(y + M), str(mid))

    w = L["work"]
    # work-area outline + 10 mm ticks outside it
    c.setStrokeGray(0.75)
    c.setLineWidth(0.3)
    c.rect(w["x0"] * mm, Y(w["y1"]), (w["x1"] - w["x0"]) * mm, (w["y1"] - w["y0"]) * mm, stroke=1, fill=0)

    # block footprints
    for bl in L["blocks"]:
        cx, cy = bl["base_center"]
        b = bl["base_size"]
        c.setStrokeGray(0.35)
        c.setLineWidth(0.5)
        c.rect((cx - b / 2) * mm, Y(cy + b / 2), b * mm, b * mm, stroke=1, fill=0)
        c.setLineWidth(0.25)
        c.line((cx - 4) * mm, Y(cy), (cx + 4) * mm, Y(cy))
        c.line(cx * mm, Y(cy - 4), cx * mm, Y(cy + 4))
        c.setFont("Helvetica", 6)
        c.setFillGray(0.35)
        c.drawCentredString(cx * mm, Y(cy + 9), "reference block")
        c.drawCentredString(cx * mm, Y(cy + 12), "(either one)")

    # check bars
    hb, vb = L["hbar"], L["vbar"]
    c.setStrokeGray(0)
    c.setLineWidth(0.6)
    c.line(hb["x0"] * mm, Y(hb["y"]), hb["x1"] * mm, Y(hb["y"]))
    for x in (hb["x0"], hb["x1"]):
        c.line(x * mm, Y(hb["y"] - 1.5), x * mm, Y(hb["y"] + 1.5))
    c.setFont("Helvetica", 6.5)
    c.setFillGray(0)
    c.drawCentredString((W / 2) * mm, Y(hb["y"] + 5),
                        "Check: this bar must measure exactly 150 mm. Print at Actual size / 100% (not 'fit to page').")
    c.line(vb["x"] * mm, Y(vb["y0"]), vb["x"] * mm, Y(vb["y1"]))
    for y in (vb["y0"], vb["y1"]):
        c.line((vb["x"] - 1.5) * mm, Y(y), (vb["x"] + 1.5) * mm, Y(y))
    c.saveState()
    c.translate((vb["x"] + 2.5) * mm, Y((vb["y0"] + vb["y1"]) / 2))
    c.rotate(-90)
    c.setFont("Helvetica", 6)
    c.drawCentredString(0, 0, "100 mm")
    c.restoreState()
    c.showPage()

    # Page 2: paper top markers for the blocks (alternative to a two-colour print)
    c.setFont("Helvetica-Bold", 10)
    c.drawString(20 * mm, Y(20), "Block top markers (paper option) - print at 100%, cut on the grey line, glue centred on top")
    for i, bl in enumerate(L["blocks"]):
        s = bl["top_marker_size"]
        b = bl["base_size"]
        x, y = 30 + i * 60, 40
        c.setStrokeGray(0.6)
        c.setLineWidth(0.3)
        c.rect((x - (b - s) / 2) * mm, Y(y + s + (b - s) / 2), b * mm, b * mm, stroke=1, fill=0)
        draw_marker_pdf(c, H, bl["id"], x, y, s)
        c.setFont("Helvetica", 7)
        c.drawString(x * mm, Y(y + s + (b - s) / 2 + 5), f"ID {bl['id']}  ({s:.0f} mm marker, {b:.0f} mm square)")
    c.showPage()
    c.save()


def make_png(L, path, ppm=10):
    """Raster of page 1 (markers, footprints, bars) at ppm px/mm; used by the synthetic tests."""
    p = L["p"]
    W, H, M = p["W"], p["H"], p["M"]
    img = np.full((int(H * ppm), int(W * ppm)), 255, np.uint8)
    for mid, (x, y) in L["markers"].items():
        bits = marker_bits(mid).astype(np.uint8)
        big = cv2.resize((1 - bits) * 255, (int(M * ppm), int(M * ppm)), interpolation=cv2.INTER_NEAREST)
        img[int(y * ppm):int(y * ppm) + big.shape[0], int(x * ppm):int(x * ppm) + big.shape[1]] = big
    for bl in L["blocks"]:
        cx, cy = bl["base_center"]
        b = bl["base_size"]
        cv2.rectangle(img, (int((cx - b / 2) * ppm), int((cy - b / 2) * ppm)),
                      (int((cx + b / 2) * ppm), int((cy + b / 2) * ppm)), 90, max(1, int(0.5 * ppm)))
    hb, vb = L["hbar"], L["vbar"]
    cv2.line(img, (int(hb["x0"] * ppm), int(hb["y"] * ppm)), (int(hb["x1"] * ppm), int(hb["y"] * ppm)), 0, 6)
    cv2.line(img, (int(vb["x"] * ppm), int(vb["y0"] * ppm)), (int(vb["x"] * ppm), int(vb["y1"] * ppm)), 0, 6)
    cv2.imwrite(str(path), img)


def main():
    paper = sys.argv[1] if len(sys.argv) > 1 else "A4"
    out = Path(sys.argv[2] if len(sys.argv) > 2 else ".")
    out.mkdir(parents=True, exist_ok=True)
    L = layout(paper)
    make_pdf(paper, L, out / f"foam_tracer_sheet_{paper}.pdf")
    geo = geometry_json(paper, L)
    (out / f"geometry_{paper}.json").write_text(json.dumps(geo, indent=1))
    make_png(L, out / f"sheet_{paper}_10ppm.png")
    w = L["work"]
    print(f"{paper}: {len(L['markers'])} markers, work area {w['x1'] - w['x0']:.0f} x {w['y1'] - w['y0']:.0f} mm")


if __name__ == "__main__":
    main()
