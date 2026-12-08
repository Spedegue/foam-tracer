#!/usr/bin/env python3
"""Render synthetic test photos: sheet + reference blocks + tools, seen by a pinhole camera.

Usage: python synth.py <geometry.json> <sheet_10ppm.png> <outdir> [scenario ...]

World frame: sheet mm (x right, y down on the paper), Z up from the paper.
Each scenario writes <name>.jpg and <name>.truth.json (camera + the true top-down outline of
each tool, which is what the foam pocket should follow).
"""
import json, math
import sys
from pathlib import Path

import cv2
import numpy as np

IMG_W, IMG_H = 4000, 3000
HFOV = 66.0  # typical phone main camera, landscape


def rot(axis, deg):
    a = np.radians(deg)
    c, s = np.cos(a), np.sin(a)
    if axis == "x":
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    if axis == "y":
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


class Cam:
    def __init__(self, pos, tilt_x=0.0, tilt_y=0.0, yaw=90.0, zoom=1.0):
        f = zoom * (IMG_W / 2) / np.tan(np.radians(HFOV / 2))
        self.K = np.array([[f, 0, IMG_W / 2], [0, f, IMG_H / 2], [0, 0, 1]])
        # World (sheet x right, y down, Z up) is left-handed, so the straight-down camera is
        # camera x = world +X, y = world +Y, z (forward) = world -Z.
        R0 = np.array([[1, 0, 0], [0, 1, 0], [0, 0, -1]], float)
        self.R = rot("x", tilt_x) @ rot("y", tilt_y) @ rot("z", yaw) @ R0
        self.pos = np.asarray(pos, float)
        self.t = -self.R @ self.pos

    def project(self, P):
        P = np.atleast_2d(P)
        Xc = (self.R @ P.T).T + self.t
        uv = (self.K @ Xc.T).T
        return uv[:, :2] / uv[:, 2:3]

    def plane_h(self, z):
        """Homography mapping plane-Z=z (x,y in mm) to image px."""
        M = self.K @ np.column_stack([self.R[:, 0], self.R[:, 1], self.R[:, 2] * z + self.t])
        return M / M[2, 2]


def marker_img(mid, size_px):
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    return cv2.aruco.generateImageMarker(d, mid, size_px)


def render(geo, sheet_png, cam, tools, block_heights, block_offsets=None, seed=0, swap=False, light=None):
    rng = np.random.default_rng(seed)
    img = np.full((IMG_H, IMG_W), 95, np.uint8)  # table
    sheet = cv2.imread(str(sheet_png), cv2.IMREAD_GRAYSCALE)
    ppm = sheet.shape[1] / geo["width_mm"]
    S = np.diag([1 / ppm, 1 / ppm, 1])
    Hs = cam.plane_h(0) @ S
    warped = cv2.warpPerspective(sheet, Hs, (IMG_W, IMG_H), flags=cv2.INTER_AREA, borderValue=0)
    mask = cv2.warpPerspective(np.full_like(sheet, 255), Hs, (IMG_W, IMG_H), flags=cv2.INTER_NEAREST)
    img[mask > 0] = warped[mask > 0]

    def fill(poly3d, val):
        uv = cam.project(poly3d)
        cv2.fillPoly(img, [np.round(uv * 16).astype(np.int32)], int(val), lineType=cv2.LINE_8, shift=4)

    # soft cast shadows on the paper (drawn before the tools)
    for tool in tools:
        if tool.get("shadow"):
            dx, dy, depth = tool["shadow"]
            sh = np.zeros((IMG_H, IMG_W), np.float32)
            for z, poly in tool_slices(tool):
                if z == 0:
                    uv = cam.project(np.column_stack([poly + [dx, dy], np.zeros(len(poly))]))
                    cv2.fillPoly(sh, [np.round(uv).astype(np.int32)], 1.0)
            sh = cv2.GaussianBlur(sh, (0, 0), 8)
            img = np.clip(img.astype(np.float32) * (1 - depth * sh), 0, 255).astype(np.uint8)
    # tools: stack of horizontal slices (union of projections = silhouette)
    for tool in tools:
        sl = list(tool_slices(tool))
        for j, (z, poly) in enumerate(sl):
            P = np.column_stack([poly, np.full(len(poly), z)])
            # optional distinct side-wall shade: every slice but the top one
            col = tool.get("wall_gray", tool.get("gray", 40)) if j < len(sl) - 1 else tool.get("gray", 40)
            fill(P, col)
        if tool.get("texture"):
            # speckle texture fixed to the top face (same in every view), for stereo height tests
            z, poly = sl[-1]
            tpm = 10
            trng = np.random.default_rng(tool.get("texture_seed", 7))
            tex = trng.integers(0, 255, (int(geo["height_mm"] * tpm / 4) + 1, int(geo["width_mm"] * tpm / 4) + 1)).astype(np.uint8)
            tex = cv2.resize(tex, None, fx=4, fy=4, interpolation=cv2.INTER_CUBIC)
            tex = cv2.GaussianBlur(tex, (0, 0), 1.5)
            g0 = tool.get("gray", 40)
            tex = np.clip(g0 + (tex.astype(np.float32) - 128) * tool["texture"], 0, 255).astype(np.uint8)
            Ht = cam.plane_h(z) @ np.diag([1 / tpm, 1 / tpm, 1])
            tw = cv2.warpPerspective(tex, Ht, (IMG_W, IMG_H), flags=cv2.INTER_LINEAR)
            tm = np.zeros((IMG_H, IMG_W), np.uint8)
            uv = cam.project(np.column_stack([poly, np.full(len(poly), z)]))
            cv2.fillPoly(tm, [np.round(uv).astype(np.int32)], 255)
            img[tm > 0] = tw[tm > 0]

    # blocks
    block_offsets = block_offsets or {}
    ids = [b["id"] for b in geo["blocks"]]
    for k, bl in enumerate(geo["blocks"]):
        mid = ids[::-1][k] if swap else bl["id"]  # swap: each block sits on the other's footprint
        h = block_heights[mid]
        cx, cy = np.add(bl["base_center"], block_offsets.get(bl["id"], (0, 0)))
        b = bl["base_size"]
        sq = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * b / 2 + [cx, cy]
        for i in range(4):  # side walls (dark filament)
            a, c = sq[i], sq[(i + 1) % 4]
            fill(np.array([[*a, 0], [*c, 0], [*c, h], [*a, h]]), 35 + 10 * i)
        # top face: white square with marker
        s = bl["top_marker_size"]
        ppx = 20
        top = np.full((int(b * ppx), int(b * ppx)), 245, np.uint8)
        m = marker_img(mid, int(s * ppx))
        o = int((b - s) / 2 * ppx)
        top[o:o + m.shape[0], o:o + m.shape[1]] = m
        Ht = cam.plane_h(h) @ np.array([[1 / ppx, 0, cx - b / 2], [0, 1 / ppx, cy - b / 2], [0, 0, 1]])
        tw = cv2.warpPerspective(top, Ht, (IMG_W, IMG_H), flags=cv2.INTER_AREA)
        tm = cv2.warpPerspective(np.full_like(top, 255), Ht, (IMG_W, IMG_H), flags=cv2.INTER_NEAREST)
        img[tm > 0] = tw[tm > 0]

    if light:
        # uneven lighting: linear falloff across the frame plus a broad soft shadow (phone/person)
        yy, xx = np.mgrid[0:IMG_H, 0:IMG_W].astype(np.float32)
        gain = 1.0 - light["gradient"] * (xx / IMG_W)
        cx, cy, r = light["shadow"]
        d = np.hypot(xx - cx, yy - cy) / r
        gain *= 1.0 - light["shadow_depth"] * np.clip(1.5 - d, 0, 1)
        img = np.clip(img.astype(np.float32) * gain, 0, 255).astype(np.uint8)
    img = cv2.GaussianBlur(img, (0, 0), 1.2)
    img = np.clip(img + rng.normal(0, 3, img.shape), 0, 255).astype(np.uint8)
    return img


def tool_slices(tool, dz=0.25):
    """Yield (z, polygon_mm) slices for the tool.

    kind 'prism': outline extruded to thickness T (flat tools, spanners).
    kind 'rod': a horizontal cylinder of diameter T from p0 to p1 (screwdriver handle).
    """
    T = tool["thickness"]
    if tool["kind"] == "prism":
        poly = np.asarray(tool["outline"], float)
        for z in np.arange(0, T + 1e-6, dz):
            yield z, poly
    elif tool["kind"] == "puck":
        # disc of radius R with a fully rounded (bullnose) rim
        c, R, re = np.asarray(tool["center"], float), tool["radius"], tool.get("rim", T / 2)
        ang = np.linspace(0, 2 * np.pi, 180, endpoint=False)
        for z in np.arange(0, T + 1e-6, dz):
            # rounded over by radius re at the top and bottom edges, straight wall between
            dz = max(re - z, z - (T - re), 0)
            r = R - re + np.sqrt(max(re * re - dz * dz, 0))
            yield z, c + r * np.c_[np.cos(ang), np.sin(ang)]
    elif tool["kind"] == "rod":
        p0, p1 = np.asarray(tool["p0"], float), np.asarray(tool["p1"], float)
        d = (p1 - p0) / np.linalg.norm(p1 - p0)
        n = np.array([-d[1], d[0]])
        R = T / 2
        for z in np.arange(0, T + 1e-6, dz):
            w = np.sqrt(max(R * R - (z - R) ** 2, 0))
            yield z, np.array([p0 + n * w, p1 + n * w, p1 - n * w, p0 - n * w])


def true_outline(tool):
    if tool["kind"] == "prism":
        return np.asarray(tool["outline"], float)
    if tool["kind"] == "puck":
        ang = np.linspace(0, 2 * np.pi, 180, endpoint=False)
        return np.asarray(tool["center"], float) + tool["radius"] * np.c_[np.cos(ang), np.sin(ang)]
    p0, p1 = np.asarray(tool["p0"], float), np.asarray(tool["p1"], float)
    d = (p1 - p0) / np.linalg.norm(p1 - p0)
    n = np.array([-d[1], d[0]]) * tool["thickness"] / 2
    return np.array([p0 + n, p1 + n, p1 - n, p0 - n])


def spanner(cx, cy, L=150, w=18, head=34, ang=0.0):
    """A crude flat spanner outline (mm), long axis along x before rotation."""
    pts = []
    for a in np.linspace(np.pi / 2, 3 * np.pi / 2, 24):  # left round head
        pts.append((-L / 2 + head / 2 * np.cos(a) + head / 2, head / 2 * np.sin(a)))
    pts += [(-L / 2 + head / 2, -w / 2), (L / 2 - head / 2, -w / 2)]
    for a in np.linspace(-np.pi / 2, np.pi / 2, 24):  # right round head
        pts.append((L / 2 - head / 2 + head / 2 * np.cos(a), head / 2 * np.sin(a)))
    pts += [(L / 2 - head / 2, w / 2), (-L / 2 + head / 2, w / 2)]
    pts = np.array(pts)
    c, s = np.cos(np.radians(ang)), np.sin(np.radians(ang))
    return (pts @ np.array([[c, s], [-s, c]])) + [cx, cy]


def scenarios(geo):
    w = geo["work_area"]
    mx, my = (w["x0"] + w["x1"]) / 2, (w["y0"] + w["y1"]) / 2
    H = {4: 50.0, 5: 50.0}
    yield "straight_1m", Cam([mx, my, 1000], yaw=90), [
        dict(kind="prism", thickness=8, outline=spanner(mx - 20, my - 30, ang=80).tolist()),
        dict(kind="rod", thickness=30, p0=[mx + 35, my - 60], p1=[mx + 35, my + 50]),
    ], H, {}
    yield "offset_tilt_0p7m", Cam([mx + 60, my - 40, 700], tilt_x=2.5, tilt_y=-1.5, yaw=92, zoom=1.0), [
        dict(kind="prism", thickness=12, outline=spanner(mx - 10, my + 10, L=170, ang=70).tolist()),
    ], H, {}
    yield "close_0p45m_thick", Cam([mx - 30, my + 20, 450], yaw=88), [
        dict(kind="rod", thickness=40, p0=[mx - 20, my - 80], p1=[mx + 10, my + 70]),
    ], H, {}
    yield "block_misplaced_1mm", Cam([mx + 20, my, 900], yaw=90), [
        dict(kind="prism", thickness=10, outline=spanner(mx, my, L=160, ang=95).tolist()),
    ], H, {4: (1.0, 0.0)}
    yield "blocks_swapped", Cam([mx + 20, my - 10, 800], yaw=90), [
        dict(kind="prism", thickness=10, outline=spanner(mx, my, L=160, ang=95).tolist()),
    ], {4: 50.0, 5: 47.0}, {}, True
    sq = [[mx - 41, my - 41], [mx + 41, my - 41], [mx + 41, my + 41], [mx - 41, my + 41]]
    yield "dark_box_cast_shadow", Cam([mx + 10, my - 20, 530], yaw=90), [
        dict(kind="prism", thickness=25, outline=sq, gray=60, shadow=(3, 18, 0.45)),
    ], H, {}
    box = [[mx - 41.4, my - 41.4], [mx + 41.4, my - 41.4], [mx + 41.4, my + 41.4], [mx - 41.4, my + 41.4]]
    yield "box_walls_offset", Cam([mx + 15, my + 75, 620], yaw=90), [
        dict(kind="prism", thickness=44.8, outline=box, gray=75, wall_gray=35, shadow=(2, -14, 0.5)),
    ], H, {}
    yield "spanner_walls", Cam([mx + 50, my + 10, 650], yaw=90), [
        dict(kind="prism", thickness=9, outline=spanner(mx - 20, my, L=160, ang=85).tolist(), gray=150, wall_gray=95),
    ], H, {}
    side = [[mx - 22.4, my - 41.4], [mx + 22.4, my - 41.4], [mx + 22.4, my + 41.4], [mx - 22.4, my + 41.4]]
    yield "box_side", Cam([mx + 5, my - 10, 640], yaw=90), [
        dict(kind="prism", thickness=82.8, outline=side, gray=75, wall_gray=40, shadow=(2, -14, 0.5)),
    ], H, {}
    yield "box_overhead", Cam([mx, my, 620], yaw=90), [
        dict(kind="prism", thickness=44.8, outline=box, gray=75, wall_gray=35),
    ], H, {}
    disc = [[mx + 34 * math.cos(a), my + 34 * math.sin(a)] for a in [i * 2 * math.pi / 180 for i in range(180)]]
    yield "disc_offset", Cam([mx - 30, my + 5, 600], yaw=90), [
        dict(kind="prism", thickness=15, outline=disc, gray=70, wall_gray=40),
    ], H, {}
    yield "puck_offset", Cam([mx - 30, my + 5, 600], yaw=90), [
        dict(kind="puck", thickness=16, center=[mx, my], radius=34, gray=70, wall_gray=55),
    ], H, {}
    # textured flat-topped cylinder with a rounded rim, 30 mm tall, seen from two spots
    for nm, pos in (("tpuck_a", [mx - 30, my + 40, 560]), ("tpuck_b", [mx + 50, my - 30, 580])):
        yield nm, Cam(pos, yaw=90), [
            dict(kind="puck", thickness=30, center=[mx, my - 20], radius=34.5, rim=5, gray=80, wall_gray=55, texture=0.5),
        ], H, {}
    # second views of the same scenes from another camera spot (two-photo thickness tests)
    yield "spanner_walls_b", Cam([mx - 60, my - 40, 600], yaw=90), [
        dict(kind="prism", thickness=9, outline=spanner(mx - 20, my, L=160, ang=85).tolist(), gray=150, wall_gray=95),
    ], H, {}
    yield "puck_offset_b", Cam([mx + 50, my - 40, 560], yaw=90), [
        dict(kind="puck", thickness=16, center=[mx, my], radius=34, gray=70, wall_gray=55),
    ], H, {}
    yield "disc_offset_b", Cam([mx + 45, my + 50, 580], yaw=90), [
        dict(kind="prism", thickness=15, outline=disc, gray=70, wall_gray=40),
    ], H, {}
    yield "uneven_light", Cam([mx + 30, my, 750], yaw=90), [
        dict(kind="prism", thickness=10, outline=spanner(mx - 15, my, L=170, ang=85).tolist()),
        dict(kind="rod", thickness=25, p0=[mx + 35, my - 55], p1=[mx + 35, my + 70], gray=140),
    ], H, {}, False, dict(gradient=0.35, shadow=(1600, 1300, 450), shadow_depth=0.45)


def main():
    geo_path, sheet_png, out = sys.argv[1], sys.argv[2], Path(sys.argv[3])
    only = set(sys.argv[4:])
    out.mkdir(parents=True, exist_ok=True)
    geo = json.loads(Path(geo_path).read_text())
    for name, cam, tools, heights, offs, *rest in scenarios(geo):
        if only and name not in only:
            continue
        img = render(geo, sheet_png, cam, tools, heights, offs, swap=bool(rest and rest[0]),
                     light=rest[1] if len(rest) > 1 else None)
        cv2.imwrite(str(out / f"{name}.jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 92])
        truth = dict(
            camera_pos=cam.pos.tolist(),
            block_heights=heights,
            tools=[dict(kind=t["kind"], thickness=t["thickness"],
                        preset="flat" if t["kind"] == "prism" else "rounded",
                        outline=true_outline(t).tolist()) for t in tools],
        )
        (out / f"{name}.truth.json").write_text(json.dumps(truth))
        print("wrote", name)


if __name__ == "__main__":
    main()
