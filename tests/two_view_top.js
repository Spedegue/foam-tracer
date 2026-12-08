// Top-face height from two top-down photos by matching the face's texture.
const fs = require('fs'), path = require('path');
const cvp = require('@techstark/opencv-js'); const ClipperLib = require('clipper-lib'); const Core = require('../tracer-core.js');
(async () => {
  let cv = cvp; if (cv instanceof Promise) cv = await cv; else await new Promise(r => { if (cv.Mat) r(); else cv.onRuntimeInitialized = r; });
  const geo = JSON.parse(fs.readFileSync(path.join(__dirname, '..', 'geometry_A4.json')));
  const load = (f) => { const [w, h] = JSON.parse(fs.readFileSync(f.replace(/\.(rgba)$/, '.size.json'))); const m = new cv.Mat(h, w, cv.CV_8UC4); m.data.set(fs.readFileSync(f)); return m; };
  const run = (f) => Core.processStill(cv, ClipperLib, load(f), geo, { heights: { 4: 50, 5: 50 }, ppm: 8, tools: [] });
  const [first, second] = process.argv.slice(2);
  const r1 = run(first), r2 = run(second);
  const t0 = Date.now();
  const res = r1.raw.map((c) => Core.topHeightTwoView(cv, r1.top, r1.blocks, r2.top, r2.blocks, c, 8, JSON.parse(process.env.OPTS || "{}")));
  const edge = Core.twoViewThickness(r1.raw, r1.blocks, r2.raw, r2.blocks, { preset: 'flat' });
  console.log('top height', JSON.stringify(res.map((x) => ({ H: x.H, spread: x.spread && +x.spread.toFixed(2), n: x.n, of: x.of, reason: x.reason }))), 'edge', edge.map((e) => e.Tbest && e.Tbest.toFixed(1)), (Date.now() - t0) + ' ms');
})();
