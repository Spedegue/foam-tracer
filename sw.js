// Cache-first for the big OpenCV.js download and the app shell, so later visits start fast and work offline.
const CACHE = 'foam-tracer-v1';
const SHELL = ['./', 'index.html', 'tracer-core.js', 'geometry_A4.json', 'geometry_A3.json'];
self.addEventListener('install', (e) => e.waitUntil(caches.open(CACHE).then((c) => c.addAll(SHELL)).then(() => self.skipWaiting())));
self.addEventListener('activate', (e) => e.waitUntil(caches.keys().then((ks) => Promise.all(ks.filter((k) => k !== CACHE).map((k) => caches.delete(k)))).then(() => self.clients.claim())));
self.addEventListener('fetch', (e) => {
  const url = new URL(e.request.url);
  const isLib = url.hostname === 'cdn.jsdelivr.net';
  if (e.request.method !== 'GET') return;
  if (isLib) {
    // versioned CDN files never change: cache first
    e.respondWith(caches.open(CACHE).then(async (c) => (await c.match(e.request)) || fetch(e.request).then((r) => { if (r.ok) c.put(e.request, r.clone()); return r; })));
  } else if (url.origin === location.origin) {
    // app files: network first so updates show up, cache as fallback
    e.respondWith(fetch(e.request).then((r) => { const cp = r.clone(); caches.open(CACHE).then((c) => c.put(e.request, cp)); return r; }).catch(() => caches.match(e.request)));
  }
});
