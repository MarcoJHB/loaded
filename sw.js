// Opens from the saved copy, then refreshes it in the background.
// Workout data is not stored here, so clearing old caches never touches it.
const C='loaded-v5';
const IMGS='loaded-img-1';
const FILES=['./','rep/engine.js','rep/exercises.js','rep/player.js','manifest.webmanifest','icons/icon-192.png','icons/icon-512.png','fonts/barlow-latin-400-normal.woff2','fonts/barlow-latin-500-normal.woff2','fonts/barlow-latin-600-normal.woff2','fonts/barlow-condensed-latin-600-normal.woff2','fonts/barlow-condensed-latin-700-normal.woff2'];
self.addEventListener('install',e=>e.waitUntil(caches.open(C).then(c=>c.addAll(FILES)).then(()=>self.skipWaiting())));
// Pages on the same github.io address share caches, so only remove our own old ones.
self.addEventListener('activate',e=>e.waitUntil(caches.keys().then(k=>Promise.all(k.filter(n=>n.startsWith('loaded-')&&n!==C&&n!==IMGS).map(n=>caches.delete(n)))).then(()=>self.clients.claim())));
self.addEventListener('fetch',e=>{
  const r=e.request;
  if(r.method!=='GET'||new URL(r.url).origin!==location.origin)return;
  if(new URL(r.url).pathname.includes('/img/'))return e.respondWith(caches.open(IMGS).then(async c=>await c.match(r)||fetch(r).then(x=>{if(x.ok)c.put(r,x.clone());return x})));
  const key=r.mode==='navigate'?'./':r;
  e.respondWith(caches.open(C).then(async c=>{
    const hit=await c.match(key);
    const net=fetch(r).then(x=>{if(x.ok)c.put(key,x.clone());return x});
    if(hit){e.waitUntil(net.catch(()=>{}));return hit}
    return net;
  }));
});
self.addEventListener('notificationclick',e=>{e.notification.close();e.waitUntil(self.clients.matchAll({type:'window'}).then(l=>l[0]?l[0].focus():self.clients.openWindow('./')))});
// After the app opens, save every drawing so they show with no signal.
self.addEventListener('message',e=>{if(e.data!=='images')return;e.waitUntil((async()=>{
  const c=await caches.open(IMGS),l=await(await fetch('img/list.json')).json();
  for(const n of l)if(!await c.match('img/'+n))await c.add('img/'+n).catch(()=>{});
})().catch(()=>{}))});
