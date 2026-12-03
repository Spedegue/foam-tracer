// Run the core pipeline on synthetic photos and compare with ground truth.
const fs = require('fs'), path = require('path');
const cvp = require('@techstark/opencv-js');
const ClipperLib = require('clipper-lib');
const Core = require('../tracer-core.js');
const { createCanvas, loadImage } = (() => { try { return require('canvas'); } catch { return {}; } })();
const dir = process.argv[2], geoPath = process.argv[3];
const names = process.argv.slice(4);
(async () => {
  let cv = cvp; if (cv instanceof Promise) cv = await cv; else await new Promise(r => { if (cv.Mat) r(); else cv.onRuntimeInitialized = r; });
  const geo = JSON.parse(fs.readFileSync(geoPath));
  const det = Core.createDetector(cv);
  for (const name of names) {
    const truth = JSON.parse(fs.readFileSync(path.join(dir, name + '.truth.json')));
    const raw = fs.readFileSync(path.join(dir, name + '.rgba'));
    const [w, h] = JSON.parse(fs.readFileSync(path.join(dir, name + '.size.json')));
    const rgba = new cv.Mat(h, w, cv.CV_8UC4); rgba.data.set(raw);
    // match each traced contour to a truth tool by centroid distance, using its preset/thickness
    const settings = { flatten: process.env.FLATTEN !== '0', heights: truth.block_heights, ppm: 8, clearanceMm: 0, simplifyMm: 0.3, tools: [] };
    let res = Core.processStill(cv, ClipperLib, rgba, geo, settings, det);
    if (!res.ok) { console.log(name, 'FAILED', res.reason); continue; }
    const cen = p => [p.reduce((s, q) => s + q[0], 0) / p.length, p.reduce((s, q) => s + q[1], 0) / p.length];
    const match = res.raw.map(c => { const a = cen(c); let bi = 0, bd = 1e9; truth.tools.forEach((t, i) => { const b = cen(t.outline); const d = Math.hypot(a[0]-b[0], a[1]-b[1]); if (d < bd) { bd = d; bi = i; } }); return bi; });
    settings.tools = match.map(i => ({ preset: truth.tools[i].preset, thickness: truth.tools[i].thickness }));
    const tools = Core.buildOutlines(ClipperLib, res.raw, res.blocks, settings);
    const cam = truth.camera_pos;
    console.log(`\n${name}: ${res.dets.length} markers, sheet rms ${res.sheet.rmsMm.toFixed(3)} mm, ${res.sheet.pxPerMm.toFixed(2)} px/mm, ${res.ms} ms`);
    console.log(`  camera true C=(${cam[0].toFixed(1)},${cam[1].toFixed(1)}) D=${cam[2].toFixed(1)} | est C=(${res.blocks.C[0].toFixed(1)},${res.blocks.C[1].toFixed(1)}) D=${res.blocks.D.toFixed(1)} fitRms=${res.blocks.fitRmsMm.toFixed(2)}mm dSpread=${(100*res.blocks.dSpread).toFixed(1)}% tilt=${res.tilt.toFixed(2)}°`);
    tools.forEach((t, k) => {
      const tr = truth.tools[match[k]];
      const errs = (poly) => {
        // signed distance of each outline point to the truth polygon (positive = outside)
        const d = poly.map(p => signedDist(p, tr.outline));
        const mean = d.reduce((s, v) => s + v, 0) / d.length;
        const maxAbs = Math.max(...d.map(Math.abs));
        return `mean ${mean >= 0 ? '+' : ''}${mean.toFixed(2)} max|${maxAbs.toFixed(2)}|`;
      };
      const rawSm = Core.smoothClosed(res.raw[k], 3);
      const th = res.thick[k];
      const autoT = th.T ?? 10;
      const ta = Core.buildOutlines(ClipperLib, [res.raw[k]], res.blocks, { ...settings, tools: [{ preset: tr.kind === 'prism' ? 'flat' : 'rounded', thickness: autoT }] })[0];
      console.log(`    with auto/fallback T=${autoT}: corrected ${errs(ta.outline)}`);
      console.log(`  ${tr.kind} T=${tr.thickness}: uncorrected ${errs(rawSm)} -> corrected ${errs(t.outline)}  (mm) | auto T=${th.T ?? '—'} (peak ${th.Tpeak ? th.Tpeak.toFixed(1) : '—'}, conf ${th.conf ? th.conf.toFixed(2) : '—'}, wall ${th.wallMm ?? 0} mm${th.reason ? ', ' + th.reason : ''})`);
    });
    rgba.delete(); res.top.delete(); res.mask.delete();
  }
  function signedDist(p, poly) {
    let best = 1e9;
    for (let i = 0; i < poly.length; i++) {
      const a = poly[i], b = poly[(i + 1) % poly.length];
      const dx = b[0] - a[0], dy = b[1] - a[1];
      let t = ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy); t = Math.max(0, Math.min(1, t));
      best = Math.min(best, Math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy));
    }
    // inside test
    let inside = false;
    for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
      const [xi, yi] = poly[i], [xj, yj] = poly[j];
      if ((yi > p[1]) !== (yj > p[1]) && p[0] < (xj - xi) * (p[1] - yi) / (yj - yi) + xi) inside = !inside;
    }
    return inside ? -best : best;
  }
})();
