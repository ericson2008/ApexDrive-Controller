const CACHE_NAME = 'apexdrive-pwa-v1';

self.addEventListener('install', (event) => {
  self.skipWaiting();
});

self.addEventListener('activate', (event) => {
  event.waitUntil(self.clients.claim());
});

self.addEventListener('fetch', (event) => {
  // Always prefer network so live server updates are immediate
  event.respondWith(
    fetch(event.request).catch(() => caches.match(event.request))
  );
});
