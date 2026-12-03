// Side-scan thickness: scan 1 = box flat (box_walls_offset or box_overhead), scan 2 = box on its side (box_side).
const fs = require('fs'), path = require('path');
const cvp = require('@techstark/opencv-js'); const ClipperLib = require('clipper-lib'); const Core = require('../tracer-core.js');
(async () => {
  let cv = cvp; if (cv instanceof Promise) cv = await cv; else await new Promise(r => { if (cv.Mat) r(); else cv.onRuntimeInitialized = r; });
  const geo = JSON.parse(fs.readFileSync(path.join(__dirname, '..', 'geometry_A4.json')));
  const load = (f) => { const [w, h] = JSON.parse(fs.readFileSync(f.replace(/\.(rgba)$/, '.size.json'))); const m = new cv.Mat(h, w, cv.CV_8UC4); m.data.set(fs.readFileSync(f)); return m; };
  const run = (f) => Core.processStill(cv, ClipperLib, load(f), geo, { heights: { 4: 50, 5: 50 }, ppm: 8, tools: [] });
  const [first, second, T0] = process.argv.slice(2);
  const r1 = run(first), r2 = run(second);
  const t1 = Core.buildOutlines(ClipperLib, r1.raw, r1.blocks, { ppm: 8, clearanceMm: 0, tools: [{ preset: 'flat', thickness: parseFloat(T0 || '44.8') }] });
  const dims1 = t1.map((t) => Core.rectDims(t.outline));
  console.log('scan 1 footprint', dims1.map((d) => `${d.w.toFixed(1)} x ${d.l.toFixed(1)}`));
  console.log('scan 2 raw', r2.raw.map((c) => { const d = Core.rectDims(c); return `${d.w.toFixed(1)} x ${d.l.toFixed(1)}`; }));
  console.log('side-scan thickness', JSON.stringify(Core.sideScanThickness(r2.raw, r2.blocks, dims1)));
})();
