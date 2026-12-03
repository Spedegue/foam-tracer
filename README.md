# Foam Tracer

Phone web app: photograph tools on a printed reference sheet with two raised reference blocks, get a
mm-accurate, parallax-corrected outline as SVG/DXF for laser-cutting foam inserts.

## What's here

| Path | What |
|---|---|
| `index.html` | The app (live checks + auto-capture, review, threshold/GrabCut, notches, SVG/DXF export) |
| `tracer-core.js` | All geometry and image processing; runs in the browser and in Node (tested) |
| `sw.js` | Service worker: caches the 13 MB OpenCV.js after first load |
| `geometry_A4.json`, `geometry_A3.json` | Marker corners, block footprints, work area (sheet mm, origin top-left, y down) |
| `foam_tracer_sheet_A4.pdf` (and A3) | Page 1: sheet. Page 2: paper top markers for the blocks |
| `blocks/` | Reference blocks 32×32×50 mm, IDs 4/5: single-part STLs (filament change at 49.4 mm), `two_part/` body + top STLs, and a ready-to-print Bambu A1 3MF (AMS: slot 1 black, slot 4 white) |
| `tools/make_sheet.py` | Regenerates sheet PDF + geometry JSON (`python make_sheet.py A4|A3 outdir`) |
| `tools/make_block.py` | Regenerates block STLs at any height (`python make_block.py 50 outdir`) |
| `tools/synth.py` | Renders synthetic test photos with a known camera (for accuracy tests) |
| `tests/` | `npm run synth && npm test` checks traced outlines against ground truth; `tests/e2e.js` drives the app in headless Chromium |

Hosted on GitHub Pages from the repo root (HTTPS is needed for the camera).

## Libraries

- **OpenCV.js**: `@techstark/opencv-js@5.0.0-release.1` from jsDelivr. Confirmed it includes
  `aruco_ArucoDetector` (DICT_4X4_50), `findHomography`, `warpPerspective`, `findContours`, `grabCut`.
  No custom build or js-aruco2 needed. ~13 MB single file (WASM embedded), cached by the service worker.
- **clipper-lib 6.4.2** for offsets and notch unions.

## Geometry (what the code does)

1. ArUco on the still → homography image→sheet mm from all visible sheet markers (RANSAC).
2. Each block's top marker, mapped through that homography, is an exact scaled copy of its true
   top about C (the point below the lens): `q = C + s(P − C)`, `s = D/(D−h)`. This holds for **any**
   camera tilt, because it is just central projection from the lens onto the paper.
   Either block can sit on either footprint: each detected block is matched to the nearest footprint, and its
   measured height is looked up by its own ID (engraved on its sides). C and D are solved jointly from both blocks' centroids (4 equations) plus their apparent sizes,
   by Gauss–Newton. The fit residual flags a block that is off its footprint or has a wrong height.
3. Tilt = `atan(|H(image centre) − C| / D)` — no lens calibration needed.
4. Warp to top-down at 8 px/mm, mask outside the work area and the blocks' shadows, threshold at
   the midpoint of the Otsu class means (Otsu's own value biased outlines outward by ~0.2 mm).
5. Outer contours → light smoothing → parallax correction per point:
   - *Flat/boxy*: edges facing away from C are the top edge (t = T), edges facing C the bottom (t = 0),
     blended smoothly. `p_true = C + (p − C)(D − t)/D`.
   - *Rounded*: t = T/2 everywhere.
6. Douglas–Peucker 0.3 mm → Clipper round offset (clearance + ½ px) → union with notch circles.
7. SVG in mm (one `<g id>` per tool, layout preserved) and DXF R12 (closed POLYLINEs, one layer per tool).

## Synthetic accuracy test (A4 sheet, 4000×3000 image, 66° HFOV phone camera)

Mean / worst signed distance of the traced outline from the true outline, in mm (+ = too big):

| Scene | Uncorrected | Corrected |
|---|---|---|
| Spanner 8 mm thick, 1.0 m straight down | +0.32 / 1.08 | **+0.18 / 0.60** |
| Spanner 12 mm, 0.7 m, camera offset + 2.6° tilt | +0.90 / 2.58 | **+0.13 / 0.48** |
| Spanner 10 mm, 0.9 m, block 4 placed 1 mm off its footprint | +0.34 / 1.18 | **+0.16 / 0.50** |
| Rod Ø30, 1.0 m | +0.54 / 1.88 | +0.44 / 0.98 |
| Rod Ø40, 0.45 m (very close) | +2.30 / 9.27 | +1.76 / 4.63 * |

\* The synthetic rod has flat end faces 40 mm tall, which the "rounded" preset doesn't model; the long
sides are within ~0.3 mm. Real handles have domed ends. Camera height was recovered within 1–6 %.

Full pipeline in headless Chromium: ~0.9–1.4 s for a 12 MP photo. Live checks: 20–110 ms per 1280 px frame.

## iOS Safari

`ImageCapture` is not in Safari, so the app feature-detects: Chrome/Android uses `takePhoto()` at the
maximum photo resolution; elsewhere auto-capture grabs a frame from the video stream (requested at
4096×3072, iOS typically delivers up to 4K/16:9 or 1920×1080, still to be measured on a real
iPhone). "Use a photo instead" (`<input capture>`) always works and runs the same checks after
the shot. **Not verified on a device yet.**

## Recommendations on the open questions

- **Block height: 50 mm.** Accuracy of D scales with h; 50 mm is still stable on a 32 mm base.
- **Top marker: two-colour print** (exact size, durable). Paper glue-on (page 2 of the PDF) is the fallback.
- **A4 vs A3: A4 default**, because the Brother HL-L2400DWE is A4-only. Work area 139 × 222 mm,
  which fits most spanners/screwdrivers/pliers. A3 (work area 214 × 333 mm, 14 markers) for a print shop.
- **Markers: 10 on A4, 14 on A3.** The app needs ≥4 sheet markers (setting), so tools may cover a few.
- **Backlight: optional**, recommended for chrome. Threshold + GrabCut tap is the default path.
- **Thickness: per tool**, with a default from settings (each traced tool gets its own preset + thickness row).
- **Distance:** at 1 m without zoom an A4 sheet gets only ~3 px/mm. Use 2× zoom (Chrome exposes it)
  or shoot from 0.6–0.7 m; the block correction handles the larger parallax. Default allowed range 0.5–1.2 m.
