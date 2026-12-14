// sw.js — Service Worker Offline & Auto-Update untuk KNIGHT DAC // RP2040
const CACHE_NAME = 'knight-dac-v7-10band';
const CORE_ASSETS = [
  './',
  './index.html',
  './manifest.json'
];

// 1. INSTALL: Simpan aset inti ke cache tanpa gagal meski file diunggah bertahap
self.addEventListener('install', (event) => {
  event.waitUntil(
    caches.open(CACHE_NAME).then(async (cache) => {
      await Promise.allSettled(
        CORE_ASSETS.map((url) =>
          fetch(url, { cache: 'no-store' }).then((res) => {
            if (res && res.ok) return cache.put(url, res);
          })
        )
      );
    })
  );
  self.skipWaiting();
});

// 2. ACTIVATE: Bersihkan cache versi lama & ambil kendali tab aktif
self.addEventListener('activate', (event) => {
  event.waitUntil(
    caches.keys().then((keys) =>
      Promise.all(
        keys
          .filter((key) => key !== CACHE_NAME)
          .map((oldKey) => caches.delete(oldKey))
      )
    ).then(() => self.clients.claim())
  );
});

// 3. MESSAGE: Terima sinyal pembaruan langsung dari index.html
self.addEventListener('message', (event) => {
  if (event.data && event.data.type === 'SKIP_WAITING') {
    self.skipWaiting();
  }
});

// 4. FETCH: Network-First untuk pembaruan terbaru, otomatis jatuh ke Cache saat offline
self.addEventListener('fetch', (event) => {
  const req = event.request;
  if (req.method !== 'GET') return;

  const url = new URL(req.url);
  if (url.origin !== self.location.origin) return;

  event.respondWith(
    fetch(req)
      .then((networkRes) => {
        if (networkRes && networkRes.ok) {
          const copy = networkRes.clone();
          caches.open(CACHE_NAME).then((cache) => cache.put(req, copy));
        }
        return networkRes;
      })
      .catch(async () => {
        const cached = await caches.match(req, { ignoreSearch: true });
        if (cached) return cached;
        if (req.mode === 'navigate') {
          return caches.match('./index.html');
        }
        return new Response('OFFLINE', {
          status: 503,
          statusText: 'Service Unavailable'
        });
      })
  );
});
