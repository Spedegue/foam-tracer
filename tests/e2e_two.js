// End-to-end: first scan, then a 2nd photo of the same scene from another camera spot, from file.
const { chromium } = require('playwright'); const path = require('path');
(async () => {
  const b = await chromium.launch(); const p = await b.newPage({ viewport: { width: 420, height: 900 } });
  p.on('pageerror', e => console.log('pageerror', e.message));
  await p.route('https://cdn.jsdelivr.net/**', route => { const u = route.request().url(); route.fulfill({ path: path.join(__dirname, '..', 'node_modules', u.includes('opencv') ? '@techstark/opencv-js/dist/opencv.js' : 'clipper-lib/clipper.js'), contentType: 'application/javascript' }); });
  await p.goto('http://localhost:8765/index.html');
  await p.waitForFunction(() => document.getElementById('status').textContent === 'Ready', null, { timeout: 120000 });
  const [first, side] = process.argv.slice(2);
  await p.setInputFiles('#filePhoto', `tests/synth/${first}.jpg`);
  await p.waitForFunction(() => document.getElementById('status').textContent === 'Ready' && document.getElementById('review').classList.contains('active'), null, { timeout: 120000 });
  console.log('after scan 1:', await p.$$eval('.tool', els => els.map(e => e.textContent.replace(/\s+/g, ' ').trim())));
  await p.setInputFiles('#fileTwo', `tests/synth/${side}.jpg`);
  await p.waitForFunction(() => document.getElementById('status').textContent === 'Ready' && /2nd photo/.test(document.getElementById("twoNote").textContent), null, { timeout: 120000 });
  console.log('after 2nd photo:', await p.$$eval('.tool', els => els.map(e => e.textContent.replace(/\s+/g, ' ').trim())), '|', await p.textContent('#twoNote'));
  await p.screenshot({ path: 'shot_two_photo.png', fullPage: true });
  await b.close();
})();
