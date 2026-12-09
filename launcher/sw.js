// The public launch page has no offline copy. For a few minutes on 2026-12-09 this site served the
// trainer, whose service worker lives at this same path; a browser that installed it gets this one
// instead, which deletes the trainer's cached files, removes itself and reloads the page.
self.addEventListener('install', () => self.skipWaiting());
self.addEventListener('activate', (event) => {
  event.waitUntil((async () => {
    for (const key of await caches.keys()) await caches.delete(key);
    await self.registration.unregister();
    for (const client of await self.clients.matchAll({ type: 'window' })) client.navigate(client.url);
  })());
});
