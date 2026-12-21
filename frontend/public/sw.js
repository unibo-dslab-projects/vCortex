// earlier releases left a service worker that keeps showing its saved copy of the page; browsers
// look here for its update, and this one removes both. delete once no browser has the old one
self.addEventListener('install', () => self.skipWaiting())
self.addEventListener('activate', (event) => event.waitUntil(removeSavedPage()))

async function removeSavedPage() {
  for (const name of await caches.keys()) await caches.delete(name)
  await self.registration.unregister()

  for (const tab of await self.clients.matchAll({ type: 'window' })) tab.navigate(tab.url)
}
