/*
 * tracer-core.js: geometry + image pipeline for the photo-to-foam-insert tracer.
 * Works in the browser (window.TracerCore) and in Node (module.exports) so the same code is
 * tested against synthetic photos. Every function that needs OpenCV takes `cv` as an argument.
 *
 * Coordinates: "sheet mm" = origin at the sheet's top-left, x right, y down.
 */
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.TracerCore = factory();
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  // ---------------------------------------------------------------- small maths helpers
  const applyH = (H, x, y) => {
    const w = H[6] * x + H[7] * y + H[8];
    return [(H[0] * x + H[1] * y + H[2]) / w, (H[3] * x + H[4] * y + H[5]) / w];
  };
  const invert3 = (m) => {
    const [a, b, c, d, e, f, g, h, i] = m;
    const A = e * i - f * h, B = -(d * i - f * g), C = d * h - e * g;
    const det = a * A + b * B + c * C;
    return [A / det, -(b * i - c * h) / det, (b * f - c * e) / det,
      B / det, (a * i - c * g) / det, -(a * f - c * d) / det,
      C / det, -(a * h - b * g) / det, (a * e - b * d) / det];
  };
  const polyArea = (p) => {
    let s = 0;
    for (let i = 0, n = p.length; i < n; i++) {
      const [x1, y1] = p[i], [x2, y2] = p[(i + 1) % n];
      s += x1 * y2 - x2 * y1;
    }
    return s / 2;
  };
  const hypot = Math.hypot;

  /** Scale the geometry for a sheet that printed slightly off-size (measured bars in mm). */
  function scaledGeometry(geo, measuredH = 150, measuredV = 100, opts = {}) {
    const sx = measuredH / geo.check_bars.horizontal.length;
    const sy = measuredV / geo.check_bars.vertical.length;
    const g = JSON.parse(JSON.stringify(geo));
    for (const k in g.markers) g.markers[k].corners = g.markers[k].corners.map(([x, y]) => [x * sx, y * sy]);
    for (const b of g.blocks) {
      b.base_center = [b.base_center[0] * sx, b.base_center[1] * sy];
      // 3D-printed top markers are exact; paper ones printed with the sheet share its scale error
      if (opts.paperTops) b.top_marker_size *= (sx + sy) / 2;
      if (opts.blockSize) b.base_size = opts.blockSize;
    }
    const w = g.work_area;
    g.work_area = { x0: w.x0 * sx, y0: w.y0 * sy, x1: w.x1 * sx, y1: w.y1 * sy };
    g.width_mm *= sx; g.height_mm *= sy;
    g._scale = [sx, sy];
    return g;
  }

  // ---------------------------------------------------------------- marker detection
  function createDetector(cv) {
    const dict = cv.getPredefinedDictionary(cv.DICT_4X4_50);
    const params = new cv.aruco_DetectorParameters();
    // larger adaptive-threshold windows find low-contrast block tops (grey recesses in raking light)
    params.adaptiveThreshWinSizeMax = 53;
    params.adaptiveThreshWinSizeStep = 25;
    params.cornerRefinementMethod = cv.CORNER_REFINE_SUBPIX;
    params.cornerRefinementWinSize = 5;
    params.cornerRefinementMaxIterations = 50;
    params.cornerRefinementMinAccuracy = 0.01;
    const refine = new cv.aruco_RefineParameters(10, 3, true);
    const det = new cv.aruco_ArucoDetector(dict, params, refine);
    return {
      /** gray: CV_8UC1 Mat. Returns [{id, c: [[x,y] TL,TR,BR,BL]}] in that image's pixels. */
      detect(gray) {
        const corners = new cv.MatVector(), ids = new cv.Mat(), rej = new cv.MatVector();
        det.detectMarkers(gray, corners, ids, rej);
        const out = [];
        for (let i = 0, n = ids.rows * ids.cols; i < n; i++) {
          const d = corners.get(i).data32F;
          out.push({ id: ids.data32S[i], c: [[d[0], d[1]], [d[2], d[3]], [d[4], d[5]], [d[6], d[7]]] });
        }
        corners.delete(); ids.delete(); rej.delete();
        return out;
      },
      delete() { det.delete(); params.delete(); refine.delete(); dict.delete && dict.delete(); },
    };
  }

  /** Homography image px -> sheet mm from the flat (paper) markers. */
  function solveSheet(cv, dets, geo) {
    const src = [], dst = [], used = [];
    for (const d of dets) {
      const m = geo.markers[String(d.id)];
      if (!m) continue;
      used.push(d.id);
      for (let k = 0; k < 4; k++) { src.push(d.c[k][0], d.c[k][1]); dst.push(m.corners[k][0], m.corners[k][1]); }
    }
    if (used.length < 2) return { ok: false, used, reason: 'need at least 2 sheet markers' };
    const s = cv.matFromArray(src.length / 2, 1, cv.CV_64FC2, src);
    const t = cv.matFromArray(dst.length / 2, 1, cv.CV_64FC2, dst);
    const mask = new cv.Mat();
    const Hm = cv.findHomography(s, t, cv.RANSAC, 1.0, mask);
    s.delete(); t.delete(); mask.delete();
    if (Hm.empty()) { Hm.delete(); return { ok: false, used, reason: 'homography failed' }; }
    const H = Array.from(Hm.data64F); Hm.delete();
    let se = 0, worst = 0;
    for (let i = 0; i < src.length / 2; i++) {
      const [x, y] = applyH(H, src[2 * i], src[2 * i + 1]);
      const e = hypot(x - dst[2 * i], y - dst[2 * i + 1]);
      se += e * e; worst = Math.max(worst, e);
    }
    const rms = Math.sqrt(se / (src.length / 2));
    // local resolution at the sheet centre (px per mm), for quality checks
    const Hinv = invert3(H);
    const cx = geo.width_mm / 2, cy = geo.height_mm / 2;
    const a = applyH(Hinv, cx, cy), b = applyH(Hinv, cx + 10, cy);
    const pxPerMm = hypot(b[0] - a[0], b[1] - a[1]) / 10;
    return { ok: true, H, Hinv, used, rmsMm: rms, worstMm: worst, pxPerMm };
  }

  /**
   * Camera foot point C (sheet mm) and height D (mm) from the raised block markers.
   * A point at height h maps (through the paper homography) to C + s (P - C), s = D / (D - h).
   * heights: {4: mm, 5: mm} measured block heights.
   */
  function solveBlocks(dets, sheet, geo, heights) {
    const obs = [];
    // Either block may sit on either footprint: each detected block marker is matched to the
    // footprint nearest its (slightly magnified) projected centre. Heights stay keyed by the
    // block's own ID, so each physical block keeps its measured height wherever it is placed.
    const blockIds = new Set(geo.blocks.map((b) => b.id));
    const used = new Set();
    for (const d of dets) {
      if (!blockIds.has(d.id) || obs.some((o) => o.id === d.id)) continue;
      const q = d.c.map(([x, y]) => applyH(sheet.H, x, y));
      const qc = [q.reduce((s, p) => s + p[0], 0) / 4, q.reduce((s, p) => s + p[1], 0) / 4];
      let fp = -1, best = Infinity;
      geo.blocks.forEach((b, i) => { const dd = hypot(qc[0] - b.base_center[0], qc[1] - b.base_center[1]); if (dd < best) { best = dd; fp = i; } });
      const b = geo.blocks[fp];
      if (used.has(fp)) return { ok: false, n: obs.length, obs, reason: 'both blocks are on the same footprint' };
      if (best > 45) return { ok: false, n: obs.length, obs, reason: 'a block is not on a footprint' };
      used.add(fp);
      const h = heights[d.id] ?? b.nominal_height;
      const sSize = Math.sqrt(Math.abs(polyArea(q))) / b.top_marker_size;
      const p = b.base_center;
      const Dsz = sSize * h / (sSize - 1);
      const Csz = [(qc[0] - sSize * p[0]) / (1 - sSize), (qc[1] - sSize * p[1]) / (1 - sSize)];
      obs.push({ id: d.id, fp, h, p, qc, q, sSize, Dsz, Csz });
    }
    if (!obs.length) return { ok: false, n: 0, reason: 'no reference block seen' };
    if (obs.some((o) => !(o.sSize > 1.0005))) return { ok: false, n: obs.length, obs, reason: 'block marker not magnified (height wrong?)' };

    // Least squares over (Cx, Cy, D). With two blocks the centroids alone fix all three (their
    // spacing gives the magnification, which is far more robust than the marker's apparent size:
    // a 0.2 mm print tolerance on the 24 mm top marker would move D by ~20%). The size equation is
    // only used when a single block is seen.
    const SIZE_W = obs.length >= 2 ? 0 : 100;
    let x = [obs.reduce((s, o) => s + o.Csz[0], 0) / obs.length,
      obs.reduce((s, o) => s + o.Csz[1], 0) / obs.length,
      obs.reduce((s, o) => s + o.Dsz, 0) / obs.length];
    const resid = (v) => {
      const r = [];
      for (const o of obs) {
        const s = v[2] / (v[2] - o.h);
        r.push(v[0] + s * (o.p[0] - v[0]) - o.qc[0], v[1] + s * (o.p[1] - v[1]) - o.qc[1]);
        r.push((s - o.sSize) * SIZE_W);
      }
      return r;
    };
    for (let it = 0; it < 20; it++) {
      const r0 = resid(x);
      const J = [];
      const steps = [0.01, 0.01, 0.1];
      for (let k = 0; k < 3; k++) {
        const v = x.slice(); v[k] += steps[k];
        const r1 = resid(v);
        J.push(r1.map((ri, i) => (ri - r0[i]) / steps[k]));
      }
      // normal equations (3x3), with a little damping
      const A = [[0, 0, 0], [0, 0, 0], [0, 0, 0]], g = [0, 0, 0];
      for (let i = 0; i < r0.length; i++) {
        for (let a = 0; a < 3; a++) {
          g[a] += J[a][i] * r0[i];
          for (let b = 0; b < 3; b++) A[a][b] += J[a][i] * J[b][i];
        }
      }
      for (let a = 0; a < 3; a++) A[a][a] *= 1.001;
      const Ai = invert3(A.flat());
      const dx = [0, 1, 2].map((a) => -(Ai[3 * a] * g[0] + Ai[3 * a + 1] * g[1] + Ai[3 * a + 2] * g[2]));
      x = x.map((v, k) => v + dx[k]);
      if (Math.abs(dx[2]) < 0.01 && Math.abs(dx[0]) < 0.001 && Math.abs(dx[1]) < 0.001) break;
    }
    const r = resid(x);
    let ce = 0;
    for (let i = 0; i < obs.length; i++) ce += r[3 * i] ** 2 + r[3 * i + 1] ** 2;
    const fitRmsMm = Math.sqrt(ce / obs.length);
    const dSpread = obs.length > 1 ? Math.abs(obs[0].Dsz - obs[1].Dsz) / x[2] : 0;
    return { ok: true, n: obs.length, C: [x[0], x[1]], D: x[2], fitRmsMm, dSpread, obs };
  }

  /** Tilt of the optical axis from vertical (deg): the image centre's ray hits the paper D·tanθ from C. */
  function tiltDeg(sheet, blocks, imgW, imgH) {
    const P0 = applyH(sheet.H, imgW / 2, imgH / 2);
    return Math.atan2(hypot(P0[0] - blocks.C[0], P0[1] - blocks.C[1]), blocks.D) * 180 / Math.PI;
  }

  function sharpness(cv, gray, roi) {
    let g = gray;
    if (roi) g = gray.roi(roi);
    const lap = new cv.Mat(), mean = new cv.Mat(), sd = new cv.Mat();
    cv.Laplacian(g, lap, cv.CV_64F, 1);
    cv.meanStdDev(lap, mean, sd);
    const v = sd.data64F[0] ** 2;
    lap.delete(); mean.delete(); sd.delete();
    if (roi) g.delete();
    return v;
  }

  // ---------------------------------------------------------------- top-down image + segmentation
  function warpTopDown(cv, src, sheet, geo, ppm) {
    const S = [ppm, 0, 0, 0, ppm, 0, 0, 0, 1];
    const H = sheet.H;
    const M = [];
    for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) M.push(S[3 * r] * H[c] + S[3 * r + 1] * H[3 + c] + S[3 * r + 2] * H[6 + c]);
    const Mm = cv.matFromArray(3, 3, cv.CV_64F, M);
    const dst = new cv.Mat();
    const size = new cv.Size(Math.round(geo.width_mm * ppm), Math.round(geo.height_mm * ppm));
    cv.warpPerspective(src, dst, Mm, size, cv.INTER_LINEAR, cv.BORDER_CONSTANT, new cv.Scalar(255, 255, 255, 255));
    Mm.delete();
    return dst;
  }

  /** Region (sheet mm polygon) hidden by each raised block: hull of its base and its projected top. */
  function blockShadowPolys(geo, blocks, marginMm = 3) {
    const out = [];
    for (const [i, b] of geo.blocks.entries()) {
      const h = (blocks.obs.find((o) => o.fp === i) || {}).h ?? b.nominal_height;
      const s = blocks.D / (blocks.D - h);
      const half = b.base_size / 2 + marginMm;
      const [cx, cy] = b.base_center;
      const sq = [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([u, v]) => [cx + u * half, cy + v * half]);
      const top = sq.map(([x, y]) => [blocks.C[0] + s * (x - blocks.C[0]), blocks.C[1] + s * (y - blocks.C[1])]);
      out.push(convexHull(sq.concat(top)));
    }
    return out;
  }

  function pointInPoly([x, y], poly) {
    let inside = false;
    for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
      const [xi, yi] = poly[i], [xj, yj] = poly[j];
      if ((yi > y) !== (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi) + xi) inside = !inside;
    }
    return inside;
  }

  function convexHull(pts) {
    const p = pts.slice().sort((a, b) => a[0] - b[0] || a[1] - b[1]);
    const cross = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    const lo = [], up = [];
    for (const q of p) { while (lo.length >= 2 && cross(lo[lo.length - 2], lo[lo.length - 1], q) <= 0) lo.pop(); lo.push(q); }
    for (const q of p.slice().reverse()) { while (up.length >= 2 && cross(up[up.length - 2], up[up.length - 1], q) <= 0) up.pop(); up.push(q); }
    return lo.slice(0, -1).concat(up.slice(0, -1));
  }

  /**
   * Binary mask (255 = tool) of the top-down image. Pixels outside the work area and under the
   * blocks are forced to background.
   * opts: {threshold: 0-255 | null for Otsu, ppm, closeMm}
   */
  /**
   * Shading-corrected "darkness" image: for every pixel, min over R,G,B of (pixel / paper there),
   * scaled so clean paper reads ~200. The paper's brightness is modelled per channel as a smooth
   * cubic surface fitted robustly to the background, which removes lighting gradients and broad
   * shadows; using the darkest channel also picks up coloured objects that are bright overall.
   */
  function normalisedDarkness(cv, topRGBA, valid, ppm) {
    const f = 1 / ppm; // fit at ~1 px/mm
    const small = new cv.Mat(), vs = new cv.Mat();
    cv.resize(topRGBA, small, new cv.Size(0, 0), f, f, cv.INTER_AREA);
    cv.resize(valid, vs, new cv.Size(small.cols, small.rows), 0, 0, cv.INTER_NEAREST);
    const W = small.cols, H = small.rows, d = small.data, v = vs.data;
    const terms = (x, y) => { const u = 2 * x / W - 1, w = 2 * y / H - 1; return [1, u, w, u * u, u * w, w * w, u * u * u, u * u * w, u * w * w, w * w * w]; };
    const NT = 10;
    // start from the brighter half of the valid pixels (paper), then refine
    const lum = [];
    for (let i = 0; i < W * H; i++) if (v[i]) lum.push(d[4 * i] + d[4 * i + 1] + d[4 * i + 2]);
    lum.sort((a, b) => a - b);
    const lumMed = lum.length ? lum[lum.length >> 1] : 0;
    let use = new Uint8Array(W * H);
    for (let i = 0; i < W * H; i++) use[i] = v[i] && (d[4 * i] + d[4 * i + 1] + d[4 * i + 2]) >= lumMed ? 1 : 0;
    let coef = [null, null, null];
    for (let it = 0; it < 5; it++) {
      for (let c = 0; c < 3; c++) {
        const A = new Float64Array(NT * NT), b = new Float64Array(NT);
        for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
          const i = y * W + x; if (!use[i]) continue;
          const t = terms(x, y), val = d[4 * i + c];
          for (let a = 0; a < NT; a++) { b[a] += t[a] * val; for (let k = a; k < NT; k++) A[a * NT + k] += t[a] * t[k]; }
        }
        for (let a = 0; a < NT; a++) { for (let k = 0; k < a; k++) A[a * NT + k] = A[k * NT + a]; A[a * NT + a] += 1e-6; }
        coef[c] = solveLinear(A, b, NT);
      }
      const evalBg = (x, y, c) => { const t = terms(x, y); let s = 0; for (let a = 0; a < NT; a++) s += coef[c][a] * t[a]; return Math.max(s, 1); };
      // keep pixels that look like paper under the current model
      const next = new Uint8Array(W * H);
      for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
        const i = y * W + x; if (!v[i]) continue;
        let m = Infinity; for (let c = 0; c < 3; c++) m = Math.min(m, d[4 * i + c] / evalBg(x, y, c));
        next[i] = m > 0.9 && m < 1.15 ? 1 : 0;
      }
      use = next;
    }
    // background per channel at full resolution
    const bgSmall = new cv.Mat(H, W, cv.CV_32FC3);
    const bd = bgSmall.data32F;
    for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
      const t = terms(x + 0.5, y + 0.5);
      for (let c = 0; c < 3; c++) { let s = 0; for (let a = 0; a < NT; a++) s += coef[c][a] * t[a]; bd[3 * (y * W + x) + c] = Math.max(s, 1); }
    }
    const bg = new cv.Mat();
    cv.resize(bgSmall, bg, new cv.Size(topRGBA.cols, topRGBA.rows), 0, 0, cv.INTER_LINEAR);
    const out = new cv.Mat(topRGBA.rows, topRGBA.cols, cv.CV_8UC1);
    const td = topRGBA.data, gd = bg.data32F, od = out.data;
    for (let i = 0, n = topRGBA.rows * topRGBA.cols; i < n; i++) {
      const m = Math.min(td[4 * i] / gd[3 * i], td[4 * i + 1] / gd[3 * i + 1], td[4 * i + 2] / gd[3 * i + 2]);
      od[i] = Math.max(0, Math.min(255, Math.round(200 * m)));
    }
    [small, vs, bgSmall, bg].forEach((m) => m.delete());
    return out;
  }

  function solveLinear(A, b, n) {
    const M = Array.from({ length: n }, (_, r) => Array.from({ length: n + 1 }, (_, c) => (c < n ? A[r * n + c] : b[r])));
    for (let c = 0; c < n; c++) {
      let p = c; for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
      [M[c], M[p]] = [M[p], M[c]];
      const piv = M[c][c] || 1e-12;
      for (let r = 0; r < n; r++) if (r !== c) { const k = M[r][c] / piv; for (let k2 = c; k2 <= n; k2++) M[r][k2] -= k * M[c][k2]; }
    }
    return M.map((row, r) => row[n] / (row[r] || 1e-12));
  }

  /**
   * Binary mask (255 = tool) of the top-down image. Pixels outside the work area and under the
   * blocks are forced to background.
   * opts: {threshold: 0-255 on the shading-corrected image (paper ~200) | null for auto, ppm, closeMm, flatten}
   */
  function segment(cv, topRGBA, geo, blocks, opts) {
    const ppm = opts.ppm;
    const valid = cv.Mat.zeros(topRGBA.rows, topRGBA.cols, cv.CV_8UC1);
    const w = geo.work_area;
    cv.rectangle(valid, new cv.Point(Math.round(w.x0 * ppm), Math.round(w.y0 * ppm)),
      new cv.Point(Math.round(w.x1 * ppm), Math.round(w.y1 * ppm)), new cv.Scalar(255), -1);
    if (blocks && blocks.ok) {
      for (const poly of blockShadowPolys(geo, blocks)) fillPoly(cv, valid, poly, ppm, 0);
    }
    let gray;
    if (opts.flatten === false) { gray = new cv.Mat(); cv.cvtColor(topRGBA, gray, cv.COLOR_RGBA2GRAY); }
    else gray = normalisedDarkness(cv, topRGBA, valid, ppm);
    cv.GaussianBlur(gray, gray, new cv.Size(0, 0), Math.max(0.6, 0.15 * ppm));
    // Otsu over the valid region only
    let thr = opts.threshold;
    const mask = new cv.Mat();
    if (thr == null) {
      const t = autoThreshold(gray, valid);
      thr = t.hi;
      cv.threshold(gray, mask, t.hi, 255, cv.THRESH_BINARY_INV);
      cv.bitwise_and(mask, valid, mask);
      if (t.lo < t.hi) {
        // A mid-grey class sits between dark objects and paper. Where it is attached to a dark
        // object it is that object's cast shadow: cut at the lower threshold there. Mid-grey
        // regions with no dark core are objects in their own right and are kept whole.
        const low = new cv.Mat();
        cv.threshold(gray, low, t.lo, 255, cv.THRESH_BINARY_INV);
        cv.bitwise_and(low, mask, low);
        const labels = new cv.Mat();
        const nl = cv.connectedComponents(mask, labels, 8, cv.CV_32S);
        const hasCore = new Uint8Array(nl);
        const L = labels.data32S, lo = low.data, md = mask.data;
        for (let i = 0; i < L.length; i++) if (lo[i]) hasCore[L[i]] = 1;
        for (let i = 0; i < L.length; i++) if (md[i] && hasCore[L[i]] && !lo[i]) md[i] = 0;
        labels.delete(); low.delete();
        thr = t.lo;
      }
    } else {
      cv.threshold(gray, mask, thr, 255, cv.THRESH_BINARY_INV);
      cv.bitwise_and(mask, valid, mask);
    }
    const k = Math.max(1, Math.round((opts.closeMm ?? 1.0) * ppm)) | 1;
    const ker = cv.getStructuringElement(cv.MORPH_ELLIPSE, new cv.Size(k, k));
    cv.morphologyEx(mask, mask, cv.MORPH_CLOSE, ker);
    cv.morphologyEx(mask, mask, cv.MORPH_OPEN, ker);
    ker.delete();
    // Through-holes don't matter for a foam pocket: fill every blob's holes before anything else
    fillHoles(cv, mask);
    let shadowCut = 0;
    if (opts.shadowSnap !== false) {
      // a second pass catches the stubs left where the shadow band turns a corner
      for (let pass = 0; pass < 2; pass++) { const r = cutSoftShadows(cv, gray, mask, ppm); shadowCut += r; if (r < 5) break; }
    }
    // A clear or pale section between two dark parts of one tool (a pen's clear grip between the
    // barrel and the cap) is too light for the threshold, so the tool falls apart in two.
    let bridged = 0;
    if (opts.bridge !== false) bridged = bridgePale(cv, gray, mask, valid, ppm);
    // Bright or shiny parts (a polished blade, a chrome jaw) can be as light as the paper, so the
    // threshold misses them. Their outline still shows as an edge: take regions that edges close
    // off against a dark blob, provided they are textured rather than smooth like paper or shadow.
    // This runs after the shadow cut, which would read such a part as a shadow band.
    let added = 0;
    if (opts.edgeFill !== false) { const extra = addEdgeBounded(cv, topRGBA, mask, valid, ppm); added = cv.countNonZero(extra); extra.delete(); }
    gray.delete(); valid.delete();
    return { mask, threshold: thr, shadowCut, edgeAdded: added, bridged };
  }

  /**
   * Join separate blobs through a pale region between them. Candidate: pixels clearly darker than
   * the paper (by 25+ levels on the flattened image) but missed by the threshold. A piece of it is
   * added when it touches two separate blobs (each >= 20 mm2) and its own edge against the paper
   * is sharp, as an object's is; a cast shadow's edge is a soft ramp, and a shadow rarely joins
   * two parts.
   */
  function bridgePale(cv, gray, mask, valid, ppm) {
    const G = gray.data, V = valid.data, Md = mask.data, N = G.length;
    const hist = new Uint32Array(256); let tot = 0;
    for (let i = 0; i < N; i++) if (V[i] && !Md[i]) { hist[G[i]]++; tot++; }
    let acc = 0, paper = 255;
    for (let v = 0; v < 256; v++) { acc += hist[v]; if (acc >= tot / 2) { paper = v; break; } }
    const pale = new cv.Mat();
    cv.threshold(gray, pale, paper - 25, 255, cv.THRESH_BINARY_INV);
    cv.bitwise_and(pale, valid, pale);
    const notM = new cv.Mat(); cv.bitwise_not(mask, notM); cv.bitwise_and(pale, notM, pale);
    const k = Math.max(3, Math.round(1.5 * ppm)) | 1;
    const ker = cv.getStructuringElement(cv.MORPH_ELLIPSE, new cv.Size(k, k));
    cv.morphologyEx(pale, pale, cv.MORPH_OPEN, ker);
    const bl = new cv.Mat(), st = new cv.Mat(), ce = new cv.Mat(), pl = new cv.Mat();
    const nb = cv.connectedComponentsWithStats(mask, bl, st, ce, 8, cv.CV_32S);
    const big = new Uint8Array(nb);
    for (let j = 1; j < nb; j++) big[j] = st.intAt(j, cv.CC_STAT_AREA) >= 20 * ppm * ppm ? 1 : 0;
    const np = cv.connectedComponents(pale, pl, 8, cv.CV_32S);
    const W = mask.cols, Hh = mask.rows, B = bl.data32S, P = pl.data32S;
    // gradient magnitude per px
    const gx = new cv.Mat(), gy = new cv.Mat();
    cv.Sobel(gray, gx, cv.CV_32F, 1, 0); cv.Sobel(gray, gy, cv.CV_32F, 0, 1);
    const GX = gx.data32F, GY = gy.data32F;
    const touches = Array.from({ length: np }, () => new Set());
    const edgeG = Array.from({ length: np }, () => []);
    const R = 2;
    for (let y = R; y < Hh - R; y++) for (let x = R; x < W - R; x++) {
      const i = y * W + x, p = P[i]; if (!p) continue;
      let border = false, nearBlob = false;
      for (const [dx, dy] of [[R, 0], [-R, 0], [0, R], [0, -R]]) {
        const j = i + dy * W + dx;
        const b = B[j]; if (b) { nearBlob = true; if (big[b]) touches[p].add(b); }
        else if (!P[j]) border = true;
      }
      if (border && !nearBlob) edgeG[p].push(Math.hypot(GX[i], GY[i]) / 8);
    }
    const keep = new Uint8Array(np);
    for (let p = 1; p < np; p++) {
      if (touches[p].size < 2 || edgeG[p].length < 10) continue;
      const e = edgeG[p].sort((u, v) => u - v);
      const g75 = e[Math.floor(e.length * 0.75)];
      if (globalThis.process?.env?.DBGB) console.log('bridge piece', p, 'touches', touches[p].size, 'edge px', e.length, 'grad p50', e[Math.floor(e.length / 2)].toFixed(1), 'p75', g75.toFixed(1));
      keep[p] = g75 >= 4 ? 1 : 0;
    }
    let added = 0;
    for (let i = 0; i < N; i++) if (keep[P[i]]) { Md[i] = 255; added++; }
    if (added) { const kc = cv.getStructuringElement(cv.MORPH_ELLIPSE, new cv.Size(k, k)); cv.morphologyEx(mask, mask, cv.MORPH_CLOSE, kc); kc.delete(); fillHoles(cv, mask); }
    for (const m of [pale, notM, ker, bl, st, ce, pl, gx, gy]) m.delete();
    return added / (ppm * ppm);
  }

  function addEdgeBounded(cv, topRGBA, mask, valid, ppm) {
    const g = new cv.Mat();
    cv.cvtColor(topRGBA, g, cv.COLOR_RGBA2GRAY);
    cv.GaussianBlur(g, g, new cv.Size(0, 0), Math.max(0.6, 0.15 * ppm));
    const e = new cv.Mat();
    cv.Canny(g, e, 20, 50);
    cv.bitwise_and(e, valid, e);
    const k3 = cv.Mat.ones(3, 3, cv.CV_8U);
    // Thicken the edges a little so small breaks close, fill what they enclose, then shrink back
    // by the same amount so the outline sits on the real edge again. (Thickening by more than
    // this lets a box's dark side wall and shadow creep in.)
    const r = Math.max(1, Math.round(0.25 * ppm));
    const kr = cv.getStructuringElement(cv.MORPH_ELLIPSE, new cv.Size(2 * r + 1, 2 * r + 1));
    cv.dilate(e, e, kr);
    // u = blobs plus edges, with everything they enclose filled in, minus the blobs themselves
    const u = new cv.Mat();
    cv.bitwise_or(mask, e, u);
    fillHoles(cv, u);
    cv.erode(u, u, kr);
    const notMask = new cv.Mat();
    cv.bitwise_not(mask, notMask);
    cv.bitwise_and(u, notMask, u);
    // local contrast (std over ~1 mm) tells texture from smooth paper or shadow
    const gf = new cv.Mat(); g.convertTo(gf, cv.CV_32F);
    const g2 = new cv.Mat(); cv.multiply(gf, gf, g2);
    const kw = Math.max(3, Math.round(ppm)) | 1;
    const mu = new cv.Mat(), mu2 = new cv.Mat();
    cv.blur(gf, mu, new cv.Size(kw, kw)); cv.blur(g2, mu2, new cv.Size(kw, kw));
    // local paper brightness: average of the bare paper around, over ~15 mm
    // (the candidate area itself is left out: a grey blade must not drag the paper level down)
    const pm = new cv.Mat(); cv.bitwise_or(mask, e, pm); cv.bitwise_or(pm, u, pm); cv.bitwise_not(pm, pm); cv.bitwise_and(pm, valid, pm);
    const pf = new cv.Mat(); pm.convertTo(pf, cv.CV_32F, 1 / 255);
    const gp = new cv.Mat(); cv.multiply(gf, pf, gp);
    const kp = new cv.Size(Math.round(15 * ppm) | 1, Math.round(15 * ppm) | 1);
    cv.blur(gp, gp, kp); cv.blur(pf, pf, kp);
    const u0 = u.clone();
    const M = mu.data32F, M2 = mu2.data32F, G = gf.data32F, GP = gp.data32F, PF = pf.data32F, U = u.data;
    const sdAt = (i) => Math.sqrt(Math.max(0, M2[i] - M[i] * M[i]));
    // a pale cast shadow (flash, or light through clear plastic) is smooth and a little darker
    // than the paper beside it: never part of the tool. Dull metal is far darker than that.
    for (let i = 0; i < U.length; i++) {
      if (!U[i] || PF[i] < 0.05) continue;
      const dp = GP[i] / PF[i] - G[i];
      if (sdAt(i) < 4 && dp > 8 && dp < 45) U[i] = 0;
    }
    // drop the thin edge strings and rims: a real part is several mm across
    const kk = Math.max(3, Math.round(2 * ppm)) | 1;
    const ker = cv.getStructuringElement(cv.MORPH_ELLIPSE, new cv.Size(kk, kk));
    cv.morphologyEx(u, u, cv.MORPH_OPEN, ker);
    const dm = cv.Mat.zeros(mask.rows, mask.cols, cv.CV_8U);
    cv.dilate(mask, dm, k3, new cv.Point(-1, -1), 2);
    const labels = new cv.Mat();
    const nl = cv.connectedComponents(u, labels, 8, cv.CV_32S);
    const L = labels.data32S, D = dm.data;
    const sum = new Float64Array(nl), off = new Float64Array(nl), cnt = new Uint32Array(nl), touch = new Uint8Array(nl);
    for (let i = 0; i < L.length; i++) {
      const l = L[i]; if (!l) continue;
      sum[l] += sdAt(i); cnt[l]++;
      if (PF[i] >= 0.05) off[l] += Math.abs(GP[i] / PF[i] - G[i]);
      if (D[i]) touch[l] = 1;
    }
    // a smooth part has only its colour to go on, like a dark wall or shadow strip along a tool's
    // side: it must also be broad (over ~5 mm across) to count
    const wide = new Uint8Array(nl);
    const k5 = cv.getStructuringElement(cv.MORPH_ELLIPSE, new cv.Size(Math.round(5 * ppm) | 1, Math.round(5 * ppm) | 1));
    const ue = new cv.Mat(); cv.erode(u, ue, k5);
    const UE = ue.data;
    for (let i = 0; i < L.length; i++) if (UE[i]) wide[L[i]] = 1;
    ue.delete(); k5.delete();
    const keep = new Uint8Array(nl);
    const minArea = 10 * ppm * ppm;
    // keep a part that is textured, or plainly not paper-coloured (smooth polished metal)
    for (let l = 1; l < nl; l++) keep[l] = touch[l] && cnt[l] >= minArea && (sum[l] / cnt[l] >= 4 || (wide[l] && off[l] / cnt[l] >= 12)) ? 1 : 0;
    const extra = cv.Mat.zeros(mask.rows, mask.cols, cv.CV_8U);
    const xd = extra.data;
    for (let i = 0; i < L.length; i++) if (keep[L[i]]) xd[i] = 255;
    // dull patches inside a kept part look like pale shadow too: close those bays again, over
    // ground the edges had enclosed only, so a shadow along the outside stays out
    const kc = Math.round(6 * ppm) | 1;
    const kerC = cv.getStructuringElement(cv.MORPH_ELLIPSE, new cv.Size(kc, kc));
    cv.morphologyEx(extra, extra, cv.MORPH_CLOSE, kerC);
    cv.bitwise_and(extra, u0, extra);
    cv.bitwise_or(mask, extra, mask);
    fillHoles(cv, mask);
    for (const m of [g, e, k3, kr, u, u0, kerC, notMask, ker, gf, g2, mu, mu2, pm, pf, gp, dm, labels]) m.delete();
    return extra;
  }

  function fillHoles(cv, mask) {
    const cs = new cv.MatVector(), h = new cv.Mat();
    cv.findContours(mask, cs, h, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE);
    cv.drawContours(mask, cs, -1, new cv.Scalar(255), -1);
    cs.delete(); h.delete();
  }

  /**
   * Cut soft cast shadows off blobs. An object's own edge is sharp; a shadow's outer edge is a
   * slow ramp. Where a blob's outline is soft, look inward along the normal (up to 20 mm) for
   * the sharp object edge, choosing one consistent edge along the outline by dynamic
   * programming, and remove the band between. Works even when the contact shadow is nearly as
   * dark as the object, where no threshold can separate them. Returns mm² removed.
   */
  function cutSoftShadows(cv, grayIn, mask, ppm) {
    const g = new cv.Mat();
    cv.GaussianBlur(grayIn, g, new cv.Size(0, 0), 0.2 * ppm);
    const W = g.cols, H = g.rows, G = g.data, M = mask.data;
    const at = (x, y) => {
      if (x < 0 || y < 0 || x >= W - 1 || y >= H - 1) return 255;
      const x0 = x | 0, y0 = y | 0, fx = x - x0, fy = y - y0, i = y0 * W + x0;
      return (G[i] * (1 - fx) + G[i + 1] * fx) * (1 - fy) + (G[i + W] * (1 - fx) + G[i + W + 1] * fx) * fy;
    };
    const inMask = (x, y) => { const xi = Math.round(x), yi = Math.round(y); return xi >= 0 && yi >= 0 && xi < W && yi < H && M[yi * W + xi] > 0; };
    const contours = new cv.MatVector(), hier = new cv.Mat();
    cv.findContours(mask, contours, hier, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_NONE);
    const rem = cv.Mat.zeros(H, W, cv.CV_8UC1);
    let any = false;
    const K = Math.round(20 * ppm), step = 0.5 * ppm, LAM = 0.5;
    for (let c = 0; c < contours.size(); c++) {
      const ct = contours.get(c);
      if (cv.contourArea(ct) < 150 * ppm * ppm) { ct.delete(); continue; }
      const P = []; for (let i = 0; i < ct.data32S.length; i += 2) P.push([ct.data32S[i], ct.data32S[i + 1]]);
      ct.delete();
      // resample every 0.5 mm
      const Q = []; let acc = 0;
      for (let i = 0; i < P.length; i++) {
        const a = P[i], b = P[(i + 1) % P.length], L = hypot(b[0] - a[0], b[1] - a[1]);
        while (acc <= L) { const t = L ? acc / L : 0; Q.push([a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]); acc += step; }
        acc -= L;
      }
      const n = Q.length; if (n < 40) continue;
      const w = 4, N = [];
      for (let i = 0; i < n; i++) {
        const a = Q[(i - w + n) % n], b = Q[(i + w) % n];
        const tx = b[0] - a[0], ty = b[1] - a[1], l = hypot(tx, ty) || 1;
        N.push([ty / l, -tx / l]);
      }
      let vote = 0;
      for (let i = 0; i < n; i++) vote += inMask(Q[i][0] + 3 * N[i][0], Q[i][1] + 3 * N[i][1]) ? 1 : -1;
      if (vote < 0) for (const v of N) { v[0] = -v[0]; v[1] = -v[1]; }
      // inward edge strength d[i][s] (grey levels per mm, darker inward = positive)
      const D = [], sharp = new Float64Array(n);
      for (let i = 0; i < n; i++) {
        const [qx, qy] = Q[i], [nx, ny] = N[i];
        const prof = new Float64Array(K + 3);
        for (let s = -1; s <= K + 1; s++) prof[s + 1] = at(qx + s * nx, qy + s * ny);
        const d = new Float64Array(K + 1);
        // A shadow band is brighter than the object it borders: only allow a cut at s if the
        // band [0, s) is clearly lighter than the 3 mm just inside the cut. This stops cuts into
        // an object's own darker parts (side faces, shading across its top).
        const cum = new Float64Array(K + 4); for (let j = 0; j < K + 3; j++) cum[j + 1] = cum[j] + prof[j];
        const IN = Math.round(3 * ppm);
        let inside = true;
        for (let s = 0; s <= K; s++) {
          if (s > 2 && !inMask(qx + s * nx, qy + s * ny)) inside = false;
          let ok = inside;
          if (ok && s > 1) {
            const band = (cum[s + 1] - cum[1]) / s;
            const e = Math.min(K + 2, s + 1 + IN), inner = (cum[e + 1] - cum[s + 2]) / Math.max(1, e - s - 1);
            ok = band - inner >= 10;
          }
          d[s] = ok ? (prof[s] - prof[s + 2]) / 2 * ppm : -1e9;
        }
        let m = -1e9; for (let s = 0; s <= ppm; s++) m = Math.max(m, d[s]);
        sharp[i] = m; D.push(d);
      }
      const sorted = Array.from(sharp).sort((a, b) => a - b);
      const ref = sorted[Math.floor(0.75 * (n - 1))];
      const soft = Array.from(sharp, (v) => v < 0.25 * ref);
      const i0 = soft.indexOf(false);
      if (i0 < 0 || soft.filter(Boolean).length < 6) continue;
      // DP over the outline (cut at a sharp point), L1 smoothness penalty LAM per px of offset change
      const order = []; for (let j = 0; j < n; j++) order.push((i0 + j) % n);
      const E = (i, s) => (soft[i] ? D[i][s] : (s === 0 ? 0 : -1e9));
      let cost = new Float64Array(K + 1); for (let s = 0; s <= K; s++) cost[s] = -E(order[0], s);
      const back = [];
      for (let j = 1; j < n; j++) {
        // min_p cost[p] + LAM|s-p| via forward/backward sweeps
        const best = Float64Array.from(cost), arg = new Int32Array(K + 1);
        for (let s = 0; s <= K; s++) arg[s] = s;
        for (let s = 1; s <= K; s++) if (best[s - 1] + LAM < best[s]) { best[s] = best[s - 1] + LAM; arg[s] = arg[s - 1]; }
        for (let s = K - 1; s >= 0; s--) if (best[s + 1] + LAM < best[s]) { best[s] = best[s + 1] + LAM; arg[s] = arg[s + 1]; }
        const i = order[j];
        for (let s = 0; s <= K; s++) best[s] -= E(i, s);
        back.push(arg); cost = best;
      }
      const S = new Int32Array(n);
      let kk = 0; for (let s = 1; s <= K; s++) if (cost[s] < cost[kk]) kk = s;
      for (let j = n - 1; j >= 1; j--) { S[order[j]] = kk; kk = back[j - 1][kk]; }
      S[order[0]] = kk;
      const th = Math.max(1, Math.round(0.7 * ppm));
      for (let i = 0; i < n; i++) {
        if (!soft[i] || S[i] <= 1) continue;
        const [qx, qy] = Q[i], [nx, ny] = N[i];
        cv.line(rem, new cv.Point(Math.round(qx - 2 * nx), Math.round(qy - 2 * ny)),
          new cv.Point(Math.round(qx + (S[i] - 1) * nx), Math.round(qy + (S[i] - 1) * ny)), new cv.Scalar(255), th);
        any = true;
      }
    }
    contours.delete(); hier.delete(); g.delete();
    let removed = 0;
    if (any) {
      const before = cv.countNonZero(mask);
      const notRem = new cv.Mat(); cv.bitwise_not(rem, notRem);
      cv.bitwise_and(mask, notRem, mask);
      // tidy the horns left where the shadow band turns a corner: open with 3 mm, but only near the cut
      const k3 = Math.round(3 * ppm) | 1;
      const ker = cv.getStructuringElement(cv.MORPH_ELLIPSE, new cv.Size(k3, k3));
      const opened = new cv.Mat(); cv.morphologyEx(mask, opened, cv.MORPH_OPEN, ker);
      const near = new cv.Mat(); cv.dilate(rem, near, ker);
      const keep = new cv.Mat(); cv.bitwise_not(near, keep);
      cv.bitwise_or(keep, opened, keep);
      cv.bitwise_and(mask, keep, mask);
      removed = (before - cv.countNonZero(mask)) / (ppm * ppm);
      [notRem, ker, opened, near, keep].forEach((m) => m.delete());
    }
    rem.delete();
    return removed;
  }

  /**
   * Automatic threshold. Two-class Otsu (paper vs tool), unless a three-class split finds a
   * distinct mid-grey class between a clearly dark class and the paper: that is a cast shadow
   * (or reflected-colour shadow), so the edge is put halfway between the dark class and it.
   */
  function autoThreshold(gray, valid) {
    const hist = new Float64Array(256);
    const g = gray.data, v = valid.data;
    let n = 0;
    for (let i = 0; i < g.length; i++) if (v[i]) { hist[g[i]]++; n++; }
    if (!n) return 128;
    const P = new Float64Array(257), S = new Float64Array(257);
    for (let i = 0; i < 256; i++) { P[i + 1] = P[i] + hist[i]; S[i + 1] = S[i] + i * hist[i]; }
    const cls = (a, b) => { const w = P[b] - P[a]; return w > 0 ? [w, (S[b] - S[a]) / w] : [0, 0]; };
    let best = -1, t1 = 0, t2 = 0;
    for (let a = 1; a < 255; a++) {
      const [w0, m0] = cls(0, a); if (!w0) continue;
      for (let b = a + 1; b < 256; b++) {
        const [w1, m1] = cls(a, b), [w2, m2] = cls(b, 256);
        if (!w1 || !w2) continue;
        const sb = w0 * m0 * m0 + w1 * m1 * m1 + w2 * m2 * m2;
        if (sb > best) { best = sb; t1 = a; t2 = b; }
      }
    }
    const [w0, m0] = cls(0, t1), [w1, m1] = cls(t1, t2), [, m2] = cls(t2, 256);
    const paper = m2;
    const shadowLike = w1 > 0.01 * n && m0 < 0.45 * paper && m1 > 0.45 * paper && m1 < 0.93 * paper && (m1 - m0) > 0.2 * paper && w0 > 0.002 * n;
    const hi = otsu(gray, valid);
    return { hi, lo: shadowLike ? Math.min(hi, Math.round((m0 + m1) / 2)) : hi };
  }

  function otsu(gray, valid) {
    const hist = new Float64Array(256);
    const g = gray.data, v = valid.data;
    let n = 0;
    for (let i = 0; i < g.length; i++) if (v[i]) { hist[g[i]]++; n++; }
    if (!n) return 128;
    let sum = 0; for (let i = 0; i < 256; i++) sum += i * hist[i];
    let sumB = 0, wB = 0, best = 0, mid = 128;
    for (let t = 0; t < 256; t++) {
      wB += hist[t]; if (!wB) continue;
      const wF = n - wB; if (!wF) break;
      sumB += t * hist[t];
      const mB = sumB / wB, mF = (sum - sumB) / wF;
      const between = wB * wF * (mB - mF) ** 2;
      // Otsu picks the split; the edge itself sits halfway between the two class means
      // (an Otsu value skewed by a big white area would bias every outline outward).
      if (between > best) { best = between; mid = Math.round((mB + mF) / 2); }
    }
    return mid;
  }

  function fillPoly(cv, mat, polyMm, ppm, value) {
    const flat = [];
    for (const [x, y] of polyMm) flat.push(Math.round(x * ppm), Math.round(y * ppm));
    const pts = cv.matFromArray(polyMm.length, 1, cv.CV_32SC2, flat);
    const mv = new cv.MatVector(); mv.push_back(pts);
    cv.fillPoly(mat, mv, new cv.Scalar(value, value, value, 255));
    mv.delete(); pts.delete();
  }

  /**
   * GrabCut refinement for shiny tools. seeds: [[x_mm, y_mm]] taps on the tool.
   * Runs at a reduced resolution and returns a new full-size mask.
   */
  function grabcutRefine(cv, topRGBA, initMask, seeds, ppm, gcPpm = 3) {
    const f = gcPpm / ppm;
    const small = new cv.Mat(), rgb = new cv.Mat(), m0 = new cv.Mat();
    cv.resize(topRGBA, small, new cv.Size(0, 0), f, f, cv.INTER_AREA);
    cv.cvtColor(small, rgb, cv.COLOR_RGBA2RGB);
    cv.resize(initMask, m0, new cv.Size(rgb.cols, rgb.rows), 0, 0, cv.INTER_NEAREST);
    const gc = new cv.Mat(rgb.rows, rgb.cols, cv.CV_8UC1);
    // probable FG where thresholded, probable BG elsewhere; dilated band stays probable
    const dil = new cv.Mat();
    const ker = cv.getStructuringElement(cv.MORPH_ELLIPSE, new cv.Size(15, 15));
    cv.dilate(m0, dil, ker);
    for (let i = 0; i < gc.data.length; i++) gc.data[i] = m0.data[i] ? cv.GC_PR_FGD : (dil.data[i] ? cv.GC_PR_BGD : cv.GC_BGD);
    for (const [x, y] of seeds) cv.circle(gc, new cv.Point(Math.round(x * gcPpm), Math.round(y * gcPpm)), 4, new cv.Scalar(cv.GC_FGD), -1);
    const bgd = new cv.Mat(), fgd = new cv.Mat();
    cv.grabCut(rgb, gc, new cv.Rect(), bgd, fgd, 4, cv.GC_INIT_WITH_MASK);
    const outSmall = new cv.Mat(gc.rows, gc.cols, cv.CV_8UC1);
    for (let i = 0; i < gc.data.length; i++) outSmall.data[i] = (gc.data[i] === cv.GC_FGD || gc.data[i] === cv.GC_PR_FGD) ? 255 : 0;
    const out = new cv.Mat();
    cv.resize(outSmall, out, new cv.Size(initMask.cols, initMask.rows), 0, 0, cv.INTER_LINEAR);
    cv.threshold(out, out, 127, 255, cv.THRESH_BINARY);
    [small, rgb, m0, gc, dil, ker, bgd, fgd, outSmall].forEach((m) => m.delete());
    return out;
  }

  /** Outer contours of the mask in sheet mm, largest first, specks below minAreaMm2 dropped. */
  function traceContours(cv, mask, ppm, minAreaMm2 = 150) {
    const cs = new cv.MatVector(), hier = new cv.Mat();
    cv.findContours(mask, cs, hier, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_NONE);
    const out = [];
    for (let i = 0; i < cs.size(); i++) {
      const c = cs.get(i);
      const d = c.data32S;
      const pts = [];
      for (let k = 0; k < d.length; k += 2) pts.push([d[k] / ppm, d[k + 1] / ppm]);
      c.delete();
      const a = Math.abs(polyArea(pts));
      if (a >= minAreaMm2) out.push(pts);
    }
    cs.delete(); hier.delete();
    out.sort((a, b) => Math.abs(polyArea(b)) - Math.abs(polyArea(a)));
    // make every contour counter-clockwise in a y-down frame (positive polyArea = clockwise on screen)
    return out.map((p) => (polyArea(p) < 0 ? p.reverse() : p));
  }

  // ---------------------------------------------------------------- outline geometry
  /** Circular moving-average smoothing (radius in points). */
  function smoothClosed(p, r) {
    if (r < 1) return p;
    const n = p.length, out = new Array(n);
    for (let i = 0; i < n; i++) {
      let sx = 0, sy = 0;
      for (let k = -r; k <= r; k++) { const q = p[(i + k + n) % n]; sx += q[0]; sy += q[1]; }
      out[i] = [sx / (2 * r + 1), sy / (2 * r + 1)];
    }
    return out;
  }

  /** Outward unit normals for a closed polygon with polyArea > 0 (y-down, i.e. clockwise on screen). */
  function normals(p, k = 3) {
    const n = p.length;
    return p.map((_, i) => {
      const a = p[(i - k + n) % n], b = p[(i + k) % n];
      const tx = b[0] - a[0], ty = b[1] - a[1];
      const L = hypot(tx, ty) || 1;
      // with polyArea > 0 in y-down coords the interior is to the right of travel; outward = left
      return [ty / L, -tx / L];
    });
  }

  /**
   * Parallax correction. preset: 'flat' (vertical sides: the far side shows the top edge at
   * height T, the near side the bottom edge), 'rounded' (widest point at T/2), 'none'.
   */
  function correctParallax(p, C, D, preset, T) {
    if (preset === 'none' || !T) return p.map((q) => q.slice());
    const nrm = normals(p, 4);
    const n = p.length;
    let ts = p.map((q, i) => {
      if (preset === 'rounded') return T / 2;
      const ux = q[0] - C[0], uy = q[1] - C[1];
      const L = hypot(ux, uy) || 1;
      const facing = (nrm[i][0] * ux + nrm[i][1] * uy) / L; // >0: edge faces away from C
      return T * Math.min(1, Math.max(0, 0.5 + 4 * facing));
    });
    if (preset !== 'rounded' && n > 8) {
      // Short stretches facing C (small notches, chamfers) are hidden under the magnified top
      // edge next to them, so they take the neighbours' height: average t over ±2.5 mm of outline.
      let per = 0; for (let i = 0; i < n; i++) per += hypot(p[(i + 1) % n][0] - p[i][0], p[(i + 1) % n][1] - p[i][1]);
      const w = Math.min(Math.floor(n / 2) - 1, Math.max(1, Math.round(2.5 / (per / n))));
      const cum = new Float64Array(3 * n + 1);
      for (let j = 0; j < 3 * n; j++) cum[j + 1] = cum[j] + ts[j % n];
      ts = ts.map((_, i) => (cum[n + i + w + 1] - cum[n + i - w]) / (2 * w + 1));
    }
    return p.map((q, i) => {
      const ux = q[0] - C[0], uy = q[1] - C[1];
      const f = (D - ts[i]) / D;
      return [C[0] + ux * f, C[1] + uy * f];
    });
  }

  /** Ramer-Douglas-Peucker on a closed polygon. */
  function simplifyClosed(p, eps) {
    if (p.length < 4) return p;
    // split at the two farthest-apart points
    let i0 = 0, i1 = 0, best = -1;
    for (let i = 0; i < p.length; i++) {
      const d = hypot(p[i][0] - p[0][0], p[i][1] - p[0][1]);
      if (d > best) { best = d; i1 = i; }
    }
    const a = p.slice(i0, i1 + 1), b = p.slice(i1).concat([p[0]]);
    const ra = rdp(a, eps), rb = rdp(b, eps);
    return ra.slice(0, -1).concat(rb.slice(0, -1));
  }
  function rdp(pts, eps) {
    if (pts.length < 3) return pts;
    const keep = new Uint8Array(pts.length); keep[0] = keep[pts.length - 1] = 1;
    const stack = [[0, pts.length - 1]];
    while (stack.length) {
      const [s, e] = stack.pop();
      const [x1, y1] = pts[s], [x2, y2] = pts[e];
      const dx = x2 - x1, dy = y2 - y1, L = hypot(dx, dy) || 1e-9;
      let idx = -1, dmax = 0;
      for (let i = s + 1; i < e; i++) {
        const d = Math.abs(dy * pts[i][0] - dx * pts[i][1] + x2 * y1 - y2 * x1) / L;
        if (d > dmax) { dmax = d; idx = i; }
      }
      if (dmax > eps) { keep[idx] = 1; stack.push([s, idx], [idx, e]); }
    }
    return pts.filter((_, i) => keep[i]);
  }

  /** Offset outward with Clipper (round joins); returns the largest resulting outer polygon(s). */
  function offsetPolys(ClipperLib, polys, deltaMm, extraCircles = []) {
    const SC = 1000;
    const toPath = (p) => p.map(([x, y]) => ({ X: Math.round(x * SC), Y: Math.round(y * SC) }));
    // mitred joins: the cut line keeps the tool's corners, notches and steps crisp instead of rounding them
    const co = new ClipperLib.ClipperOffset(2.5, 0.02 * SC);
    for (const p of polys) co.AddPath(toPath(p), ClipperLib.JoinType.jtMiter, ClipperLib.EndType.etClosedPolygon);
    let sol = new ClipperLib.Paths();
    co.Execute(sol, deltaMm * SC);
    if (extraCircles.length) {
      const c = new ClipperLib.Clipper();
      c.AddPaths(sol, ClipperLib.PolyType.ptSubject, true);
      for (const [cx, cy, r] of extraCircles) {
        const circ = [];
        const n = Math.max(24, Math.ceil(2 * Math.PI * r / 0.5));
        for (let i = 0; i < n; i++) circ.push([cx + r * Math.cos(2 * Math.PI * i / n), cy + r * Math.sin(2 * Math.PI * i / n)]);
        c.AddPath(toPath(circ), ClipperLib.PolyType.ptClip, true);
      }
      const u = new ClipperLib.Paths();
      c.Execute(ClipperLib.ClipType.ctUnion, u, ClipperLib.PolyFillType.pftNonZero, ClipperLib.PolyFillType.pftNonZero);
      sol = u;
    }
    // keep outer rings only (positive orientation in Clipper = outer)
    return sol.filter((p) => ClipperLib.Clipper.Orientation(p)).map((p) => p.map((q) => [q.X / SC, q.Y / SC]));
  }

  // ---------------------------------------------------------------- exports
  function bbox(polys) {
    let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
    for (const p of polys) for (const [x, y] of p) { x0 = Math.min(x0, x); y0 = Math.min(y0, y); x1 = Math.max(x1, x); y1 = Math.max(y1, y); }
    return { x0, y0, x1, y1 };
  }

  /** items: [{name, polys: [[[x,y]...]]}], sheet mm. Output is cropped with a margin, origin at top-left. */
  function toSVG(items, marginMm = 5) {
    const b = bbox(items.flatMap((it) => it.polys));
    const ox = b.x0 - marginMm, oy = b.y0 - marginMm;
    const W = (b.x1 - b.x0 + 2 * marginMm), H = (b.y1 - b.y0 + 2 * marginMm);
    const f = (v) => v.toFixed(3);
    let s = `<?xml version="1.0" encoding="UTF-8"?>\n<svg xmlns="http://www.w3.org/2000/svg" width="${f(W)}mm" height="${f(H)}mm" viewBox="0 0 ${f(W)} ${f(H)}">\n`;
    for (const it of items) {
      const id = it.name.replace(/[^A-Za-z0-9_-]+/g, '_');
      s += `  <g id="${id}">\n`;
      for (const p of it.polys) {
        s += `    <path fill="none" stroke="#000" stroke-width="0.1" d="M${p.map(([x, y]) => `${f(x - ox)},${f(y - oy)}`).join(' L')} Z"/>\n`;
      }
      s += '  </g>\n';
    }
    return s + '</svg>\n';
  }

  /** DXF R12 (AC1009), closed POLYLINEs, one layer per item, mm, Y up. */
  function toDXF(items, marginMm = 5) {
    const b = bbox(items.flatMap((it) => it.polys));
    const ox = b.x0 - marginMm, oyTop = b.y1 + marginMm;
    const L = [];
    const g = (code, val) => L.push(String(code), String(val));
    g(0, 'SECTION'); g(2, 'HEADER'); g(9, '$ACADVER'); g(1, 'AC1009'); g(9, '$INSUNITS'); g(70, 4); g(0, 'ENDSEC');
    g(0, 'SECTION'); g(2, 'TABLES'); g(0, 'TABLE'); g(2, 'LAYER'); g(70, items.length);
    items.forEach((it, i) => { g(0, 'LAYER'); g(2, layerName(it.name)); g(70, 0); g(62, (i % 6) + 1); g(6, 'CONTINUOUS'); });
    g(0, 'ENDTAB'); g(0, 'ENDSEC');
    g(0, 'SECTION'); g(2, 'ENTITIES');
    for (const it of items) {
      for (const p of it.polys) {
        g(0, 'POLYLINE'); g(8, layerName(it.name)); g(66, 1); g(70, 1); g(10, 0); g(20, 0); g(30, 0);
        for (const [x, y] of p) { g(0, 'VERTEX'); g(8, layerName(it.name)); g(10, (x - ox).toFixed(4)); g(20, (oyTop - y).toFixed(4)); g(30, 0); }
        g(0, 'SEQEND'); g(8, layerName(it.name));
      }
    }
    g(0, 'ENDSEC'); g(0, 'EOF');
    return L.join('\r\n') + '\r\n';
  }
  const layerName = (n) => n.replace(/[^A-Za-z0-9_-]+/g, '_').toUpperCase().slice(0, 31) || 'TOOL';

  // ---------------------------------------------------------------- whole pipeline on a still
  /**
   * settings: {heights:{4,5}, ppm, threshold|null, minAreaMm2, simplifyMm, clearanceMm,
   *            tools:[{preset, thickness}] (per contour index; falls back to defaultTool)}
   */
  function processStill(cv, ClipperLib, rgba, geo, settings, detector) {
    const t0 = Date.now();
    const gray = new cv.Mat();
    cv.cvtColor(rgba, gray, cv.COLOR_RGBA2GRAY);
    const det = detector || createDetector(cv);
    const dets = det.detect(gray);
    if (!detector) det.delete();
    const sheet = solveSheet(cv, dets, geo);
    if (!sheet.ok) { gray.delete(); return { ok: false, stage: 'markers', reason: sheet.reason, dets }; }
    const blocks = solveBlocks(dets, sheet, geo, settings.heights);
    const tilt = blocks.ok ? tiltDeg(sheet, blocks, rgba.cols, rgba.rows) : null;
    gray.delete();
    const ppm = settings.ppm || 8;
    const top = warpTopDown(cv, rgba, sheet, geo, ppm);
    let seg = segment(cv, top, geo, blocks, { ppm, threshold: settings.threshold ?? null, flatten: settings.flatten, shadowSnap: settings.shadowSnap, edgeFill: settings.edgeFill });
    if (settings.grabcutSeeds && settings.grabcutSeeds.length) {
      const m = grabcutRefine(cv, top, seg.mask, settings.grabcutSeeds, ppm);
      seg.mask.delete(); seg = { mask: m, threshold: seg.threshold, shadowCut: seg.shadowCut, edgeAdded: seg.edgeAdded };
    }
    let raw = traceContours(cv, seg.mask, ppm, settings.minAreaMm2 ?? 150);
    // Drop blobs that touch a block's exclusion zone: that's the block's cast shadow or side,
    // never a tool (tools must not touch the blocks).
    let droppedNearBlocks = 0;
    if (blocks.ok) {
      const zones = blockShadowPolys(geo, blocks, 4);
      raw = raw.filter((c) => {
        const hit = c.some((p) => zones.some((z) => pointInPoly(p, z)));
        if (hit) droppedNearBlocks++;
        return !hit;
      });
    }
    const res = { ok: true, dets, sheet, blocks, tilt, ppm, top, mask: seg.mask, threshold: seg.threshold, shadowCut: seg.shadowCut, edgeAdded: seg.edgeAdded, raw, droppedNearBlocks,
      thick: raw.map((c) => { const e = estimateThickness(cv, top, c, blocks, ppm); delete e.scores; return e; }),
      blurMm: raw.map((c) => edgeBlurMm(cv, top, c, ppm)) };
    res.tools = buildOutlines(ClipperLib, raw, blocks, settings);
    res.ms = Date.now() - t0;
    return res;
  }

  /** From raw traced contours to corrected, simplified, offset outlines. Cheap: rerun on any setting change. */
  /**
   * Thickness from one photo. On the sides of a flat-topped object that face the camera foot
   * point C, the side wall is visible: the outline there is the BASE edge, and the TOP edge lies
   * inside it at an inward offset (s - 1)·r, where r = (base point - C)·inward normal and
   * s = D / (D - T). Search T so that, all along those sides, that predicted offset lands on an
   * edge in the image (the wall/top boundary). Returns {T, conf, wallMm} or {T: null, reason}.
   */
  function estimateThickness(cv, topRGBA, contourMm, blocks, ppm, opts = {}) {
    if (!blocks || !blocks.ok) return { T: null, reason: 'no reference blocks' };
    const [Cx, Cy] = blocks.C, D = blocks.D;
    const g = new cv.Mat();
    cv.cvtColor(topRGBA, g, cv.COLOR_RGBA2GRAY);
    cv.GaussianBlur(g, g, new cv.Size(0, 0), 0.25 * ppm);
    const W = g.cols, H = g.rows, G = g.data;
    // inside-distance map of this outline (mm): samples within 1 mm of any boundary are skipped,
    // so the far side's own edge can't pose as a wall edge
    const om = cv.Mat.zeros(H, W, cv.CV_8UC1);
    fillPoly(cv, om, contourMm, ppm, 255);
    const dist = new cv.Mat();
    cv.distanceTransform(om, dist, cv.DIST_L2, 3);
    const DT = dist.data32F;
    const depth = (xm, ym) => { const x = Math.round(xm * ppm), y = Math.round(ym * ppm); return x < 0 || y < 0 || x >= W || y >= H ? 0 : DT[y * W + x] / ppm; };
    const at = (xm, ym) => {
      const x = xm * ppm, y = ym * ppm;
      if (x < 0 || y < 0 || x >= W - 1 || y >= H - 1) return NaN;
      const x0 = x | 0, y0 = y | 0, fx = x - x0, fy = y - y0, i = y0 * W + x0;
      return (G[i] * (1 - fx) + G[i + 1] * fx) * (1 - fy) + (G[i + W] * (1 - fx) + G[i + W + 1] * fx) * fy;
    };
    // resample the outline every 0.5 mm, with inward normals
    const Q = []; let acc = 0; const stepMm = 0.5;
    for (let i = 0; i < contourMm.length; i++) {
      const a = contourMm[i], b = contourMm[(i + 1) % contourMm.length], L = hypot(b[0] - a[0], b[1] - a[1]);
      while (acc <= L) { const t = L ? acc / L : 0; Q.push([a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]); acc += stepMm; }
      acc -= L;
    }
    const n = Q.length;
    const sgn = polyArea(contourMm) > 0 ? 1 : -1;
    const maxOff = opts.maxOffMm ?? 25, dS = 1 / ppm, NS = Math.round(maxOff / dS);
    const pts = [];
    for (let i = 0; i < n; i++) {
      const a = Q[(i - 4 + n) % n], b = Q[(i + 4) % n];
      const tx = b[0] - a[0], ty = b[1] - a[1], l = hypot(tx, ty) || 1;
      let nx = -ty / l * sgn, ny = tx / l * sgn;
      if (depth(Q[i][0] + 1.5 * nx, Q[i][1] + 1.5 * ny) < depth(Q[i][0] - 1.5 * nx, Q[i][1] - 1.5 * ny)) { nx = -nx; ny = -ny; }
      const r = (Q[i][0] - Cx) * nx + (Q[i][1] - Cy) * ny;
      if (r < 5) continue; // this side faces away from the camera (or is end-on): no wall visible
      // |d/ds| of brightness along the inward normal, until the ray leaves the object
      const prof = new Float64Array(NS + 2).fill(NaN);
      for (let k = 0; k <= NS + 1; k++) {
        const x = Q[i][0] + nx * k * dS, y = Q[i][1] + ny * k * dS;
        const dd = depth(x, y);
        if (k * dS > 2 && dd < 0.5) break; // left the object
        prof[k] = at(x, y);
        if (k * dS > 1.5 && dd < 1.0) prof[k] = NaN; // near the opposite edge
      }
      const grad = new Float64Array(NS + 1).fill(NaN);
      for (let k = 1; k < NS; k++) if (!isNaN(prof[k + 1]) && !isNaN(prof[k - 1])) grad[k] = Math.abs(prof[k + 1] - prof[k - 1]) / (2 * dS);
      pts.push({ r, grad });
    }
    g.delete(); om.delete(); dist.delete();
    const minOff = 0.9; // closer than this the outline's own edge dominates
    const Tmax = Math.min(opts.maxT ?? 150, 0.4 * D);
    const scores = [];
    for (let T = 1; T <= Tmax; T += 0.5) {
      const s = D / (D - T);
      let sum = 0, cnt = 0;
      for (const p of pts) {
        const o = (s - 1) * p.r;
        if (o < minOff || o >= maxOff - dS) continue;
        const k = o / dS, k0 = Math.floor(k), f = k - k0;
        const v = p.grad[k0] * (1 - f) + p.grad[k0 + 1] * f;
        if (isNaN(v)) continue;
        sum += v; cnt++;
      }
      scores.push({ T, score: cnt >= 30 ? sum / cnt : NaN, cnt });
    }
    const valid = scores.filter((x) => !isNaN(x.score));
    if (valid.length < 10) return { T: null, reason: 'no side wall visible: hold the phone so the lens is not right above the tool', wallMm: pts.length * stepMm };
    let best = valid[0];
    for (const x of valid) if (x.score > best.score) best = x;
    const sorted = valid.map((x) => x.score).sort((a, b) => a - b);
    const med = sorted[Math.floor(sorted.length / 2)];
    const conf = best.score / (med || 1);
    // refine to the sub-step peak
    const i = scores.indexOf(best);
    let T = best.T;
    const l = scores[i - 1], rr = scores[i + 1];
    if (l && rr && !isNaN(l.score) && !isNaN(rr.score)) {
      const den = l.score - 2 * best.score + rr.score;
      if (den < 0) T += 0.5 * 0.5 * (l.score - rr.score) / den;
    }
    // a tool lying flat rests on its broad face, so it is never thicker than it is wide
    const tooThick = T > 1.05 * rectDims(contourMm).w;
    const ok = conf >= (opts.minConf ?? 2.5) && best.cnt >= 30 && !tooThick;
    return { T: ok ? Math.round(T * 10) / 10 : null, Tpeak: T, conf, wallMm: best.cnt * stepMm,
      reason: ok ? '' : tooThick ? 'side wall reading is not plausible' : 'side wall edge not clear', scores };
  }

  /** Minimum-area bounding rectangle (rotating calipers on the hull): {w (short), l (long), angle}. */
  /**
   * How smeared the tool's outline is in the photo: median width (mm) over which the brightness
   * crosses the edge (contrast / steepest slope, about the 10-90% width), along the outline normals. A sharp
   * phone photo gives well under 1 mm; a blurred one (out of focus or shaken) several mm, and the
   * edge position, so the size, is then uncertain by about half that.
   */
  function edgeBlurMm(cv, topRGBA, contourMm, ppm) {
    const g = new cv.Mat();
    cv.cvtColor(topRGBA, g, cv.COLOR_RGBA2GRAY);
    const W = g.cols, H = g.rows, G = g.data;
    const at = (x, y) => {
      const xi = Math.floor(x), yi = Math.floor(y);
      if (xi < 0 || yi < 0 || xi >= W - 1 || yi >= H - 1) return NaN;
      const fx = x - xi, fy = y - yi, i = yi * W + xi;
      return (G[i] * (1 - fx) + G[i + 1] * fx) * (1 - fy) + (G[i + W] * (1 - fx) + G[i + W + 1] * fx) * fy;
    };
    const n = contourMm.length, widths = [];
    const step = Math.max(1, Math.floor(n / 120)), R = 6, ds = 0.1; // profile ±6 mm in 0.1 mm steps
    for (let k = 0; k < n; k += step) {
      const p = contourMm[k], a = contourMm[(k - 2 + n) % n], b = contourMm[(k + 2) % n];
      let tx = b[0] - a[0], ty = b[1] - a[1]; const tl = Math.hypot(tx, ty); if (!tl) continue;
      const nx = -ty / tl, ny = tx / tl;
      const prof = [];
      for (let s = -R; s <= R + 1e-9; s += ds) prof.push(at((p[0] + nx * s) * ppm, (p[1] + ny * s) * ppm));
      if (prof.some(isNaN)) continue;
      // steepest step along the profile, and the brightness either side of it (0.5-2 mm away)
      let best = 0, bi = 0;
      for (let i = 2; i < prof.length - 2; i++) { const d = Math.abs(prof[i + 2] - prof[i - 2]) / (4 * ds); if (d > best) { best = d; bi = i; } }
      const i5 = Math.round(0.5 / ds), i20 = Math.round(2 / ds);
      if (bi - i20 < 0 || bi + i20 >= prof.length) continue;
      const mean = (u, v) => { let t = 0; for (let i = u; i <= v; i++) t += prof[i]; return t / (v - u + 1); };
      const c = Math.abs(mean(bi + i5, bi + i20) - mean(bi - i20, bi - i5));
      if (c < 40) continue; // too little contrast here to judge
      // for a blurred step the 10-90% width is about contrast / steepest slope
      widths.push(c / best);
    }
    g.delete();
    if (widths.length < 20) return null;
    widths.sort((u, v) => u - v);
    return Math.round(widths[Math.floor(widths.length / 2)] * 100) / 100;
  }

  /**
   * Fallback thickness when nothing better is known: the width of the tool's slender part. Many
   * tools (wire handles, rods, screwdriver shafts, keys) are about as thick as their narrow parts
   * are wide. Taken as the median of twice the distance-to-edge along the outline's
   * medial ridge, ignoring tiny maxima from edge jaggies. Returns mm, or null when the tool has no slender part.
   */
  function strokeThickness(cv, contourMm, ppm = 8) {
    const bb = contourMm.reduce((b, [x, y]) => [Math.min(b[0], x), Math.min(b[1], y), Math.max(b[2], x), Math.max(b[3], y)], [1e9, 1e9, -1e9, -1e9]);
    const W = Math.ceil((bb[2] - bb[0]) * ppm) + 4, H = Math.ceil((bb[3] - bb[1]) * ppm) + 4;
    const m = cv.Mat.zeros(H, W, cv.CV_8U);
    fillPoly(cv, m, contourMm.map(([x, y]) => [x - bb[0] + 2 / ppm, y - bb[1] + 2 / ppm]), ppm, 255);
    const d = new cv.Mat();
    cv.distanceTransform(m, d, cv.DIST_L2, 5);
    const D = d.data32F, vals = [];
    for (let y = 1; y < H - 1; y++) for (let x = 1; x < W - 1; x++) {
      const i = y * W + x, v = D[i]; if (v < 0.75 * ppm) continue; // ignore edge-jag maxima (r < 0.75 mm)
      // ridge: not exceeded across either axis pair
      if ((v >= D[i - 1] && v >= D[i + 1] && v > Math.min(D[i - 1], D[i + 1]) + 0.3) || (v >= D[i - W] && v >= D[i + W] && v > Math.min(D[i - W], D[i + W]) + 0.3)) vals.push(v);
    }
    m.delete(); d.delete();
    if (vals.length < 10) return null;
    vals.sort((a, b) => a - b);
    const r = vals[Math.floor(vals.length * 0.5)];
    // only for tools that have a slender part: the ridge must run at about that width for a good
    // length (4x the width). A disc or a block has no such part, and its width says nothing of
    // its thickness.
    const len = vals.filter((v) => v > 0.75 * r && v < 1.25 * r).length / ppm;
    if (globalThis.process?.env?.DBGS) console.log('stroke', (2 * r / ppm).toFixed(1), 'ridge len', len.toFixed(0));
    if (len < 4 * (2 * r / ppm)) return null;
    return Math.round(20 * r / ppm) / 10;
  }

  function rectDims(poly) {
    const h = convexHull(poly);
    let best = null;
    for (let i = 0; i < h.length; i++) {
      const a = h[i], b = h[(i + 1) % h.length];
      const L = hypot(b[0] - a[0], b[1] - a[1]); if (L < 1e-9) continue;
      const ux = (b[0] - a[0]) / L, uy = (b[1] - a[1]) / L;
      let u0 = Infinity, u1 = -Infinity, v0 = Infinity, v1 = -Infinity;
      for (const q of h) { const u = q[0] * ux + q[1] * uy, v = -q[0] * uy + q[1] * ux; u0 = Math.min(u0, u); u1 = Math.max(u1, u); v0 = Math.min(v0, v); v1 = Math.max(v1, v); }
      const A = (u1 - u0) * (v1 - v0);
      if (!best || A < best.A) best = { A, d1: u1 - u0, d2: v1 - v0, angle: Math.atan2(uy, ux) };
    }
    return best ? { w: Math.min(best.d1, best.d2), l: Math.max(best.d1, best.d2), angle: best.angle } : { w: 0, l: 0, angle: 0 };
  }

  /** Round tools: thickness = diameter = the corrected outline's short width (a few fixed-point steps). */
  function roundedThickness(raw, blocks) {
    const sm = smoothClosed(raw, 3);
    let T = rectDims(sm).w;
    if (blocks && blocks.ok) for (let k = 0; k < 4; k++) T = rectDims(correctParallax(sm, blocks.C, blocks.D, 'rounded', T)).w;
    return T;
  }

  /**
   * Side scan: the user lays/stands each tool on its side and scans again. In that photo the tool's
   * height is one of its first-scan footprint dimensions, and its new footprint is the other one
   * by the thickness. For every first-scan tool (dims1[i] = {w, l}) try each second-scan outline
   * and both ways it can be standing, correct for that height, and keep the reading whose
   * matching dimension agrees best. Returns [{T, resid, j, height}] per first-scan tool.
   */
  function sideScanThickness(raw2, blocks2, dims1) {
    // Work on the outline's extremes along its own rectangle axes: on each side, if the point
    // below the lens lies beyond that side, the side wall faces the camera and the outline there
    // is the base edge (keep it); otherwise it is the top edge (pull it toward C by (D-H)/D).
    // Extremes only, so concave shapes (C-profiles, recesses) can't skew it.
    const ext = (c, H) => {
      const r = rectDims(c), ux = Math.cos(r.angle), uy = Math.sin(r.angle);
      const axes = [[ux, uy], [-uy, ux]];
      const ok = blocks2 && blocks2.ok, f = ok ? (blocks2.D - H) / blocks2.D : 1;
      return axes.map(([ax, ay]) => {
        let lo = Infinity, hi = -Infinity;
        for (const q of c) { const v = q[0] * ax + q[1] * ay; lo = Math.min(lo, v); hi = Math.max(hi, v); }
        if (!ok) return hi - lo;
        const cc = blocks2.C[0] * ax + blocks2.C[1] * ay;
        const lo2 = cc < lo ? lo : cc + (lo - cc) * f, hi2 = cc > hi ? hi : cc + (hi - cc) * f;
        return hi2 - lo2;
      });
    };
    const cand = raw2.map((c) => smoothClosed(c, 3));
    return dims1.map(({ w, l }) => {
      let best = null;
      cand.forEach((sm, j) => {
        for (const [H, known] of [[w, l], [l, w]]) {
          const [a, b] = ext(sm, H);
          for (const [match, other] of [[a, b], [b, a]]) {
            const resid = Math.abs(match - known) / known;
            if (other > known * 1.05 && other > H * 1.05) continue; // thickness is not the largest dimension
            if (!best || resid < best.resid) best = { T: Math.round(other * 10) / 10, resid, j, height: H };
          }
        }
      });
      return best && best.resid < 0.08 ? best : { T: null, resid: best ? best.resid : null };
    });
  }

  /**
   * Thickness from two top-down photos taken from different spots (the tool not moved). Each
   * photo's blocks give its own camera point C and height D. A tool's top edge lands in a
   * different place on the sheet in each view, by an amount set by its height alone, so the
   * right thickness is the one at which both height-corrected outlines agree. raw1/raw2 are the
   * traced outlines (sheet mm) of each photo; tools are paired by nearest centre.
   * Returns per raw1 tool {T, Tsd, rmsMm, sharpness, baselineMm, reason}.
   */
  function twoViewThickness(raw1, blocks1, raw2, blocks2, opts = {}) {
    if (!blocks1 || !blocks1.ok || !blocks2 || !blocks2.ok) return raw1.map(() => ({ T: null, reason: 'reference blocks not found in both photos' }));
    const baseline = hypot(blocks1.C[0] - blocks2.C[0], blocks1.C[1] - blocks2.C[1]);
    const cen = (c) => c.reduce((a, q) => [a[0] + q[0] / c.length, a[1] + q[1] / c.length], [0, 0]);
    const thin = (c, n) => { const k = Math.max(1, Math.floor(c.length / n)); return c.filter((_, i) => i % k === 0); };
    const distTo = (q, poly) => {
      let best = Infinity;
      for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
        const ax = poly[j][0], ay = poly[j][1], bx = poly[i][0] - ax, by = poly[i][1] - ay;
        const L = bx * bx + by * by;
        let t = L ? ((q[0] - ax) * bx + (q[1] - ay) * by) / L : 0; t = t < 0 ? 0 : t > 1 ? 1 : t;
        const dx = q[0] - ax - t * bx, dy = q[1] - ay - t * by, d = dx * dx + dy * dy;
        if (d < best) best = d;
      }
      return best;
    };
    const c2 = raw2.map(cen);
    const preset = opts.preset || 'flat';
    return raw1.map((r1) => {
      const m = cen(r1);
      let j = -1, bd = Infinity;
      c2.forEach((c, k) => { const d = hypot(c[0] - m[0], c[1] - m[1]); if (d < bd) { bd = d; j = k; } });
      if (j < 0 || bd > 30) return { T: null, baselineMm: baseline, reason: 'tool not found in the second photo (keep it still)' };
      const s1 = thin(smoothClosed(r1, 3), 400), s2 = thin(smoothClosed(raw2[j], 3), 400);
      const sizeOf = (c) => { const r = rectDims(c); return r.w; };
      const Tmax = Math.min(150, 0.4 * Math.min(blocks1.D, blocks2.D), 1.05 * Math.max(sizeOf(s1), sizeOf(s2)) * 4);
      const score = (T) => {
        const a = thin(correctParallax(s1, blocks1.C, blocks1.D, preset, T), 160);
        const b = thin(correctParallax(s2, blocks2.C, blocks2.D, preset, T), 160);
        const pa = thin(a, 400), pb = thin(b, 400);
        let t = 0;
        for (const q of a) t += distTo(q, pb);
        for (const q of b) t += distTo(q, pa);
        return t / (a.length + b.length); // mean squared distance, mm2
      };
      const sc = [];
      for (let T = 0; T <= Tmax + 1e-9; T += 1) sc.push([T, score(T)]);
      let bi = 0; sc.forEach((x, i) => { if (x[1] < sc[bi][1]) bi = i; });
      // refine around the best step in 0.2 mm
      let best = sc[bi];
      for (let T = Math.max(0, sc[bi][0] - 1); T <= sc[bi][0] + 1 + 1e-9; T += 0.2) { const v = score(T); if (v < best[1]) best = [T, v]; }
      // how clearly the minimum stands out: score 5 mm away vs at the minimum
      const away = Math.min(score(Math.max(0, best[0] - 5)) , score(best[0] + 5));
      const rms = Math.sqrt(best[1]);
      const sharp = Math.sqrt(away) - rms; // mm the outlines move apart for 5 mm of thickness error
      const Tsd = 5 * Math.max(rms, 0.1) / Math.max(sharp, 1e-3); // rough 1-sigma of the thickness
      let reason = '';
      if (sharp < 0.08 || Tsd > 3 + 0.15 * best[0]) reason = 'photos taken too close together: move the phone further sideways for the second photo';
      else if (rms > 1.5) reason = 'the two outlines do not match (did the tool move?)';
      return { T: reason ? null : Math.round(best[0] * 10) / 10, Tbest: best[0], Tsd, rmsMm: rms, sharpness: sharp, baselineMm: baseline, reason };
    });
  }

  /**
   * Height of a tool's top face from two top-down photos (tools not moved), by matching the
   * face's own texture between the views. A point at height h on the face shows on the sheet
   * at C + (P - C) * D / (D - h) in each view, so each matched texture patch gives its height.
   * top1/top2: the photos warped onto the sheet (ppm px per mm); contourMm: the tool's outline
   * in photo 1. Returns {H (mm, median over patches), spread (mm, IQR/2), n, reason}.
   */
  function topHeightTwoView(cv, top1, blocks1, top2, blocks2, contourMm, ppm, opts = {}) {
    if (!blocks1 || !blocks1.ok || !blocks2 || !blocks2.ok) return { H: null, n: 0, reason: 'reference blocks not found in both photos' };
    const [C1x, C1y] = blocks1.C, D1 = blocks1.D, [C2x, C2y] = blocks2.C, D2 = blocks2.D;
    const gray = (src) => { const g = new cv.Mat(), f = new cv.Mat(); cv.cvtColor(src, g, cv.COLOR_RGBA2GRAY); g.convertTo(f, cv.CV_32F); g.delete(); return f; };
    const blur = (src, sMm) => { const o = new cv.Mat(); cv.GaussianBlur(src, o, new cv.Size(0, 0), sMm * ppm); return o; };
    // Shading and sheen change with viewpoint, small marks do not: match high-passed images.
    const prep = (g) => {
      const lo = blur(g, opts.highPassMm ?? 3), hp = new cv.Mat();
      cv.subtract(g, lo, hp); lo.delete();
      const o = blur(hp, opts.blurMm ?? 0.4); hp.delete(); return o;
    };
    const f1 = gray(top1), f2 = gray(top2);
    const h1 = prep(f1), h2 = prep(f2);
    const W = f1.cols, Hh = f1.rows;
    // distinct small marks (blob response) well inside the outline, off the rim and the walls
    const b1 = blur(f1, 0.4), b2 = blur(f1, 1.0), L = new cv.Mat();
    cv.absdiff(b1, b2, L); b1.delete(); b2.delete();
    const nms = Math.round(2 * ppm) | 1, Ld = new cv.Mat();
    cv.dilate(L, Ld, cv.Mat.ones(nms, nms, cv.CV_8U));
    const m = cv.Mat.zeros(Hh, W, cv.CV_8U);
    fillPoly(cv, m, contourMm, ppm, 255);
    const dt = new cv.Mat();
    cv.distanceTransform(m, dt, cv.DIST_L2, 3);
    const inset = Math.min((opts.insetMm ?? 6) * ppm, 0.4 * cv.minMaxLoc(dt).maxVal), DT = dt.data32F; // narrow tools: stay in the middle
    const r = Math.round((opts.patchMm ?? 3) * ppm); // patch half-size
    const M = m.data, LA = L.data32F, LD = Ld.data32F, pts = [];
    for (let y = r; y < Hh - r; y++) for (let x = r; x < W - r; x++) {
      const i = y * W + x;
      if (M[i] && DT[i] >= inset && LA[i] > 0 && LA[i] === LD[i]) pts.push([x, y, LA[i]]);
    }
    pts.sort((u, v) => v[2] - u[2]);
    pts.length = Math.min(pts.length, opts.maxPts ?? 200);
    const Hmax = Math.min(150, 0.4 * Math.min(D1, D2));
    // where a point seen at q1 (mm) in view 1 would show in view 2 if it were at height h
    const pred = (qx, qy, h) => {
      const k1 = D1 / (D1 - h), k2 = D2 / (D2 - h);
      const Px = C1x + (qx - C1x) / k1, Py = C1y + (qy - C1y) / k1;
      return [C2x + (Px - C2x) * k2, C2y + (Py - C2y) * k2];
    };
    const hs = [];
    for (const [x, y] of pts) {
      const qx = x / ppm, qy = y / ppm;
      const a = pred(qx, qy, 0), b = pred(qx, qy, Hmax);
      const pad = r + Math.round(ppm);
      const sx0 = Math.max(0, Math.floor(Math.min(a[0], b[0]) * ppm) - pad), sy0 = Math.max(0, Math.floor(Math.min(a[1], b[1]) * ppm) - pad);
      const sx1 = Math.min(W, Math.ceil(Math.max(a[0], b[0]) * ppm) + pad + 1), sy1 = Math.min(Hh, Math.ceil(Math.max(a[1], b[1]) * ppm) + pad + 1);
      if (sx1 - sx0 <= 2 * r + 1 || sy1 - sy0 <= 2 * r + 1) continue;
      const tpl = h1.roi(new cv.Rect(x - r, y - r, 2 * r + 1, 2 * r + 1));
      const win = h2.roi(new cv.Rect(sx0, sy0, sx1 - sx0, sy1 - sy0));
      const res = new cv.Mat();
      cv.matchTemplate(win, tpl, res, cv.TM_CCOEFF_NORMED);
      // only positions on the path of possible heights count
      const R = res.data32F, rw = res.cols, rh = res.rows;
      let bh = -1, bs = -2;
      for (let h = 0; h <= Hmax; h += 0.1) {
        const q = pred(qx, qy, h), px = Math.round(q[0] * ppm - sx0 - r), py = Math.round(q[1] * ppm - sy0 - r);
        if (px < 0 || py < 0 || px >= rw || py >= rh) continue;
        const s = R[py * rw + px];
        if (s > bs) { bs = s; bh = h; }
      }
      tpl.delete(); win.delete(); res.delete();
      if (bh >= 0 && bs >= (opts.minScore ?? 0.5)) hs.push(bh);
    }
    for (const mt of [f1, f2, h1, h2, L, Ld, m, dt]) mt.delete();
    if (hs.length < (opts.minMatches ?? 8)) return { H: null, n: hs.length, reason: 'not enough marks on the top to match between the photos' };
    // Wrong matches scatter along the whole path; true ones pile up: take the densest 2 mm.
    hs.sort((u, v) => u - v);
    let bi = 0, bj = 0;
    for (let i = 0, j = 0; i < hs.length; i++) { while (hs[j] - hs[i] <= 2 && j < hs.length) j++; if (j - i > bj - bi) { bi = i; bj = j; } }
    const cl = hs.slice(bi, bj);
    if (cl.length < (opts.minMatches ?? 8) || cl.length < 0.3 * hs.length) return { H: null, n: cl.length, reason: 'the marks on the top did not agree on one height' };
    const med = cl[Math.floor((cl.length - 1) / 2)];
    return { H: Math.round(med * 10) / 10, spread: (cl[cl.length - 1] - cl[0]) / 2, n: cl.length, of: hs.length, reason: '' };
  }

  function buildOutlines(ClipperLib, raw, blocks, settings) {
    const ppm = settings.ppm || 8;
    return raw.map((c, i) => {
      const tool = (settings.tools && settings.tools[i]) || settings.defaultTool || { preset: 'flat', thickness: 10 };
      const sm = smoothClosed(c, Math.max(1, Math.round(0.4 * ppm)));
      const corr = blocks && blocks.ok ? correctParallax(sm, blocks.C, blocks.D, tool.preset, tool.thickness) : sm;
      const simp = simplifyClosed(corr, settings.simplifyMm ?? 0.3);
      // + half a pixel: findContours returns the centres of the boundary pixels
      const notches = (tool.notches || []).map(([x, y, d]) => [x, y, d / 2]);
      const off = offsetPolys(ClipperLib, [simp], (settings.clearanceMm ?? 2) + 0.5 / ppm, notches);
      return { name: tool.name || `tool_${i + 1}`, preset: tool.preset, thickness: tool.thickness, traced: corr, outline: simp, cut: off };
    });
  }

  /**
   * Fast checks on a live (reduced-size) frame. Returns {checks: {name: {ok, text}}, allOk, ...}.
   * s: {heights, minSheetMarkers, maxTiltDeg, minDist, maxDist, minSharp}
   */
  function checks_markers_text(n, total, min) {
    return n >= min ? `${n}/${total} markers` : `${n}/${total} markers: show the whole sheet`;
  }

  function liveCheck(cv, rgba, geo, s, detector) {
    const gray = new cv.Mat();
    cv.cvtColor(rgba, gray, cv.COLOR_RGBA2GRAY);
    const dets = detector.detect(gray);
    const nSheet = dets.filter((d) => geo.markers[String(d.id)]).length;
    const nTotal = Object.keys(geo.markers).length;
    const checks = {};
    const sheet = solveSheet(cv, dets, geo);
    checks.markers = { ok: sheet.ok && nSheet >= (s.minSheetMarkers ?? 4), text: checks_markers_text(nSheet, nTotal, s.minSheetMarkers ?? 4) };
    let blocks = { ok: false };
    if (sheet.ok) blocks = solveBlocks(dets, sheet, geo, s.heights);
    const nb = blocks.n || 0;
    checks.blocks = { ok: blocks.ok && nb >= Math.min(s.minBlocks ?? 2, geo.blocks.length) && (blocks.fitRmsMm ?? 9) < 1.5, text: `${nb}/${geo.blocks.length} blocks` + (blocks.ok && nb > 1 ? ` (fit ${blocks.fitRmsMm.toFixed(1)} mm)` : '') };
    let tilt = null;
    if (blocks.ok) {
      tilt = tiltDeg(sheet, blocks, rgba.cols, rgba.rows);
      // Where the point straight below the lens appears in the frame: raise the phone edge on
      // that side to level it (like centring the bubble of a spirit level).
      const cImg = applyH(sheet.Hinv, blocks.C[0], blocks.C[1]);
      const ux = (cImg[0] - rgba.cols / 2), uy = (cImg[1] - rgba.rows / 2);
      const L = Math.hypot(ux, uy) || 1;
      const dirs = [];
      if (Math.abs(uy) / L > 0.38) dirs.push(uy < 0 ? 'top' : 'bottom');
      if (Math.abs(ux) / L > 0.38) dirs.push(ux < 0 ? 'left' : 'right');
      const arrow = { top: '↑', bottom: '↓', left: '←', right: '→' };
      const tiltOk = tilt <= (s.maxTiltDeg ?? 5);
      checks.tilt = { ok: tiltOk, cImg, dirs, deg: tilt,
        text: tiltOk ? `level (${tilt.toFixed(1)}°)` : `${dirs.map((d) => arrow[d]).join('')} raise the ${dirs.join('-')} edge (${tilt.toFixed(1)}°)` };
      const lo = s.minDist ?? 500, hi = s.maxDist ?? 1200;
      checks.distance = { ok: blocks.D >= lo && blocks.D <= hi, dir: blocks.D < lo ? 'up' : blocks.D > hi ? 'down' : null,
        text: blocks.D < lo ? `⬆ move phone up (${(blocks.D / 1000).toFixed(2)} m)` : blocks.D > hi ? `⬇ move phone down (${(blocks.D / 1000).toFixed(2)} m)` : `height ${(blocks.D / 1000).toFixed(2)} m` };
    } else {
      checks.tilt = { ok: false, text: 'tilt ?' };
      checks.distance = { ok: false, text: 'height ?' };
    }
    // sharpness over the bounding box of the detected markers
    let sharp = 0;
    if (dets.length) {
      let x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9;
      for (const d of dets) for (const [x, y] of d.c) { x0 = Math.min(x0, x); y0 = Math.min(y0, y); x1 = Math.max(x1, x); y1 = Math.max(y1, y); }
      x0 = Math.max(0, Math.floor(x0)); y0 = Math.max(0, Math.floor(y0));
      x1 = Math.min(gray.cols, Math.ceil(x1)); y1 = Math.min(gray.rows, Math.ceil(y1));
      if (x1 - x0 > 16 && y1 - y0 > 16) sharp = sharpness(cv, gray, new cv.Rect(x0, y0, x1 - x0, y1 - y0));
    }
    checks.sharp = { ok: sharp >= (s.minSharp ?? 150), text: sharp >= (s.minSharp ?? 150) ? 'sharp' : 'blurry: hold still' };
    // tool fully inside the work area
    let tools = 0, touching = 0, overTool = 0;
    if (sheet.ok) {
      const ppm = 2;
      const top = warpTopDown(cv, rgba, sheet, geo, ppm);
      const seg = segment(cv, top, geo, blocks.ok ? blocks : null, { ppm, threshold: null, closeMm: 2, shadowSnap: false });
      let cs = traceContours(cv, seg.mask, ppm, s.minAreaMm2 ?? 150);
      if (blocks.ok) { const zones = blockShadowPolys(geo, blocks, 4); cs = cs.filter((c) => !c.some((p) => zones.some((z) => pointInPoly(p, z)))); }
      const w = geo.work_area, m = 1.5;
      for (const c of cs) {
        tools++;
        // one-photo thickness needs the side walls in view: the point below the lens must be off the tool
        if (blocks.ok && (pointInPoly(blocks.C, c) || c.some(([x, y]) => hypot(x - blocks.C[0], y - blocks.C[1]) < 8))) overTool++;
        if (c.some(([x, y]) => x < w.x0 + m || y < w.y0 + m || x > w.x1 - m || y > w.y1 - m)) touching++;
      }
      top.delete(); seg.mask.delete();
    }
    checks.view = { ok: s.needSideView === false || !overTool, text: overTool ? 'tool is under the lens: its thickness can\'t be measured' : 'side walls in view' };
    checks.inside = { ok: tools > 0 && touching === 0, text: tools === 0 ? 'no tool seen' : touching ? 'move tool inside the frame' : `${tools} tool${tools > 1 ? 's' : ''} inside` };
    gray.delete();
    // 'view' is advisory: without side walls in view the photo is still usable, only the
    // automatic thickness can't be read (the user can type it, or rescan)
    checks.view.advisory = true;
    const allOk = Object.entries(checks).every(([k, c]) => c.ok || c.advisory);
    return { checks, allOk, dets, sheet, blocks, tilt, sharp };
  }

  return {
    liveCheck,
    applyH, invert3, polyArea, scaledGeometry, createDetector, solveSheet, solveBlocks, tiltDeg, sharpness,
    warpTopDown, segment, grabcutRefine, estimateThickness, edgeBlurMm, strokeThickness, twoViewThickness, topHeightTwoView, rectDims, roundedThickness, sideScanThickness, traceContours, smoothClosed, correctParallax, simplifyClosed,
    offsetPolys, toSVG, toDXF, processStill, buildOutlines, blockShadowPolys, convexHull,
  };
});
