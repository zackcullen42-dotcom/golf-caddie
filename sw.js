// Keeps the app opening without signal: network first, saved copy as fallback. The body tracking files are big and never change, so they're kept.
const C='golf-14',B='pose-1',F=['./','index.html','manifest.json','icon.png','cards.js','swing-lib.js'];
self.addEventListener('install',e=>e.waitUntil(caches.open(C).then(c=>c.addAll(F)).then(()=>self.skipWaiting())));
self.addEventListener('activate',e=>e.waitUntil(caches.keys().then(k=>Promise.all(k.filter(x=>/^golf-/.test(x)&&x!==C).map(x=>caches.delete(x)))).then(()=>self.clients.claim())));
self.addEventListener('fetch',e=>{if(e.request.method!=='GET'||new URL(e.request.url).origin!==location.origin)return;
 if(e.request.url.includes('/pose/')){e.respondWith(caches.match(e.request).then(h=>h||fetch(e.request).then(r=>{if(r.status===200){const k=r.clone();caches.open(B).then(c=>c.put(e.request,k)).catch(()=>{})}return r})));return}
 e.respondWith(fetch(e.request).then(r=>{if(r.ok){const k=r.clone();caches.open(C).then(c=>c.put(e.request,k))}return r}).catch(()=>caches.match(e.request,{ignoreSearch:true})))});
