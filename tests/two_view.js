// Two-photo thickness: the same tool photographed from two camera positions (tool not moved).
const fs = require('fs'), path = require('path');
const cvp = require('@techstark/opencv-js'); const ClipperLib = require('clipper-lib'); const Core = require('../tracer-core.js');
(async () => {
  let cv = cvp; if (cv instanceof Promise) cv = await cv; else await new Promise(r => { if (cv.Mat) r(); else cv.onRuntimeInitialized = r; });
  const geo = JSON.parse(fs.readFileSync(path.join(__dirname, '..', 'geometry_A4.json')));
  const load = (f) => { const [w, h] = JSON.parse(fs.readFileSync(f.replace(/\.(rgba)$/, '.size.json'))); const m = new cv.Mat(h, w, cv.CV_8UC4); m.data.set(fs.readFileSync(f)); return m; };
  const run = (f) => Core.processStill(cv, ClipperLib, load(f), geo, { heights: { 4: 50, 5: 50 }, ppm: 8, tools: [] });
  const [first, second, preset] = process.argv.slice(2);
  const r1 = run(first), r2 = run(second);
  console.log('C1', r1.blocks.C.map((v) => v.toFixed(1)), 'C2', r2.blocks.C.map((v) => v.toFixed(1)));
  const t0 = Date.now();
  const res = Core.twoViewThickness(r1.raw, r1.blocks, r2.raw, r2.blocks, { preset: preset || 'flat' });
  console.log('two-view thickness', JSON.stringify(res.map((x) => ({ T: x.T, Tbest: x.Tbest && +x.Tbest.toFixed(1), rms: x.rmsMm && +x.rmsMm.toFixed(2), sharp: x.sharpness && +x.sharpness.toFixed(2), sd: x.Tsd && +x.Tsd.toFixed(1), base: x.baselineMm && +x.baselineMm.toFixed(0), reason: x.reason }))), (Date.now() - t0) + ' ms');
})();
