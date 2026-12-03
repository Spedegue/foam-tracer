// End-to-end test: load the app in headless Chromium, serve the CDN libraries from local
// node_modules copies (same versions), feed synthetic photos through the file input.
const { chromium } = require('playwright');
const path = require('path');
(async () => {
  const browser = await chromium.launch();
  const page = await browser.newPage({ viewport: { width: 420, height: 900 }, deviceScaleFactor: 1 });
  page.on('pageerror', e => console.log('pageerror', e.message));
  await page.route('https://cdn.jsdelivr.net/**', route => {
    const u = route.request().url();
    const f = u.includes('opencv') ? '../node_modules/@techstark/opencv-js/dist/opencv.js' : '../node_modules/clipper-lib/clipper.js';
    route.fulfill({ path: path.resolve(f), contentType: 'application/javascript' });
  });
  await page.goto('http://localhost:8765/index.html');
  await page.waitForFunction(() => document.getElementById('status').textContent === 'Ready', null, { timeout: 120000 });
  for (const name of process.argv.slice(2)) {
    await page.setInputFiles('#filePhoto', `tests/synth/${name}.jpg`);
    await page.waitForFunction(() => document.getElementById('status').textContent === 'Ready' && document.getElementById('review').classList.contains('active'), null, { timeout: 120000 });
    await page.waitForTimeout(300);
    console.log(name, '|', await page.textContent('#reviewInfo'), '|', await page.textContent('#qualityNote'));
    console.log('  tools:', await page.$$eval('.tool', els => els.map(e => e.textContent.replace(/\s+/g, ' ').trim())));
    await page.screenshot({ path: `shot_${name}.png`, fullPage: true });
    await page.click('#btnBack');
  }
  await page.setInputFiles('#filePhoto', `tests/synth/${process.argv[2]}.jpg`);
  await page.waitForFunction(() => document.getElementById('status').textContent === 'Ready' && document.getElementById('review').classList.contains('active'));
  const [dl] = await Promise.all([page.waitForEvent('download'), page.click('#btnSVG')]);
  await dl.saveAs('out.svg');
  const [dl2] = await Promise.all([page.waitForEvent('download'), page.click('#btnDXF')]);
  await dl2.saveAs('out.dxf');
  await browser.close();
})();
