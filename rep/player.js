/* Shows the 3D exercise animations inside Loaded.
   One hidden WebGL canvas draws everything and is copied into the small tiles, so a long list stays light.
   If WebGL is missing or fails, has() says no and the app shows its drawings instead. */
window.Rep = (() => {
  'use strict';
  const D = {}, move = id => D[id] ??= RepEngine.unpack(RepEngine.pack(MOVES[id]())), still = {}, calm = matchMedia('(prefers-reduced-motion:reduce)'), FPS = 30;
  let eng = null, gl = null, dead = false, raf = 0, last = 0, t0 = 0;
  if (!window.MOVES || !window.RepEngine) dead = true;

  function engine() {
    if (eng || dead) return eng;
    try {
      gl = document.createElement('canvas'); eng = RepEngine.create(gl);
      // phones drop the graphics context in the background: start again with a fresh one
      gl.addEventListener('webglcontextlost', () => { eng = null; });
    } catch (e) { console.warn(e); eng = null; }
    if (!eng) dead = true;
    return eng;
  }
  function draw(c, id, t) {
    const e = engine(); if (!e) return false;
    if (gl.width !== c.width || gl.height !== c.height) { gl.width = c.width; gl.height = c.height; }
    e.state.ex = move(id); e.render(t, c.width, c.height);
    if (!eng) return false;
    const x = c.getContext('2d'); x.clearRect(0, 0, c.width, c.height); x.drawImage(gl, 0, 0);
    return true;
  }
  // the frame that best shows the exercise: most of the way to the second stop, or mid-stride for a loop
  const rest = d => { let s = 0; const stops = d.keys.map(k => { const t = s; s += k[0] + k[1]; return k[1] > 0 ? t : -1; }).filter(t => t >= 0); return stops.length > 1 ? stops[stops.length - 1] * .8 : d.length * .22; };
  function size(c) {
    const r = Math.min(2, devicePixelRatio || 1), w = Math.round(c.clientWidth * r), h = Math.round(c.clientHeight * r);
    if (!w || !h) return false;
    if (c.width !== w || c.height !== h) { c.width = w; c.height = h; c.dataset.ok = ''; }
    return true;
  }
  function paint(c) {
    const id = c.dataset.rep; if (c.dataset.ok || !size(c)) return;
    const k = id + c.width + 'x' + c.height;
    if (!still[k]) { const s = document.createElement('canvas'); s.width = c.width; s.height = c.height; if (!draw(s, id, rest(move(id)))) return; still[k] = s; }
    c.getContext('2d').drawImage(still[k], 0, 0); c.dataset.ok = 1;
  }
  const moving = () => calm.matches ? [] : [...document.querySelectorAll('canvas[data-rep][data-mv]')];
  function loop(now) {
    const L = moving(); raf = L.length ? requestAnimationFrame(loop) : 0;
    if (now - last < 1000 / FPS - 4) return; last = now; t0 ||= now;
    for (const c of L) { const b = c.getBoundingClientRect(); if (b.bottom > 0 && b.top < innerHeight && size(c)) draw(c, c.dataset.rep, (now - t0) / 1000); }
  }
  // stills are drawn as they come near the screen, a few per frame, so a long list opens at once
  const queue = new Set(), near = new IntersectionObserver(L => { L.forEach(({ target: c, isIntersecting: on }) => on ? queue.add(c) : queue.delete(c)); work(); }, { rootMargin: '300px' });
  let busy = 0; const work = () => { if (busy || !queue.size) return; busy = requestAnimationFrame(() => { busy = 0; let n = 6; for (const c of queue) { queue.delete(c); if (c.isConnected) { near.unobserve(c); paint(c); } if (!--n) break; } work(); }); };
  function scan() {
    document.querySelectorAll('canvas[data-rep]').forEach(c => { if ((calm.matches || !('mv' in c.dataset)) && !c.dataset.ok) near.observe(c); });
    if (!raf && moving().length) raf = requestAnimationFrame(loop);
  }
  let due = 0; const later = () => due ||= requestAnimationFrame(() => { due = 0; scan(); });
  new MutationObserver(later).observe(document.body, { childList: true, subtree: true });
  addEventListener('resize', later);
  return {
    has: id => !dead && Object.hasOwn(MOVES, id) && !!engine(),
    html: (id, mv, cls) => `<span class="pic rep ${cls}"><canvas data-rep="${id}" ${mv ? 'data-mv' : ''} aria-hidden="true"></canvas></span>`
  };
})();
