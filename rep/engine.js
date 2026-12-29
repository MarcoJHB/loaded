/* Rep engine: a tiny procedural 3D engine for exercise animations. WebGL2, no libraries.
   No meshes, images or textures are stored. An exercise is a few dozen numbers (key poses + equipment),
   packed to bytes. Poses are solved with IK. The body is a low-poly mesh of a few hundred flat triangles, rebuilt around the bones every frame.

   const eng = RepEngine.create(canvas)
   eng.load(RepEngine.pack(definition))   // or bytes from RepEngine.fromText(string)
   eng.render(seconds)
*/
(function (root) {
'use strict';

/* ---------- 1. Binary format: quantise, delta-code the key poses, zigzag varints ---------- */
const MUSCLES = ['Chest', 'Back', 'Shoulders', 'Arms', 'Core', 'Glutes', 'Legs', 'Calves'];
// key: dur hold | pelvis xyz | lean curve head twist | hand xyz | elbow pole xyz | foot xyz pitch | knee pole xyz
const KS = [100, 100, 200, 200, 200, 1, 1, 1, 1, 200, 200, 200, 10, 10, 10, 200, 200, 200, 1, 10, 10, 10];
// equipment: kind anchor a.xyz b.xyz ra rb widthScale side colour mirror
const ES = [1, 1, 200, 200, 200, 200, 200, 200, 400, 400, 10, 1, 1, 1];
const CS = [1, 1, 50, 100];

function pack(d) {
  const o = [], put = v => { v = Math.round(v); let z = v < 0 ? -2 * v - 1 : 2 * v; while (z > 127) { o.push(z & 127 | 128); z = Math.floor(z / 128); } o.push(z); };
  const str = s => { const b = new TextEncoder().encode(s); put(b.length); b.forEach(x => o.push(x)); };
  str(d.name); str(d.kit);
  put((d.gait ? 1 : 0) | (d.chestHands ? 2 : 0) | (d.climb ? 4 : 0));
  put(d.muscles.reduce((m, n) => m | 1 << MUSCLES.indexOf(n), 0));
  put((d.scroll || 0) * 200);
  d.cam.forEach((v, i) => put(v * CS[i]));
  put(d.eq.length); d.eq.forEach(e => ES.forEach((s, i) => put((e[i] || 0) * s)));
  put(d.keys.length); let prev = KS.map(() => 0);
  d.keys.forEach(k => { const q = KS.map((s, i) => Math.round(k[i] * s)); q.forEach((v, i) => put(v - prev[i])); prev = q; });
  return new Uint8Array(o);
}
function unpack(b) {
  let p = 0;
  const get = () => { let z = 0, m = 1, c; do { c = b[p++]; z += (c & 127) * m; m *= 128; } while (c > 127); return z % 2 ? -(z + 1) / 2 : z / 2; };
  const str = () => { const n = get(); p += n; return new TextDecoder().decode(b.subarray(p - n, p)); };
  const d = { name: str(), kit: str() }, f = get(), m = get();
  d.gait = !!(f & 1); d.chestHands = !!(f & 2); d.climb = !!(f & 4);
  d.muscles = MUSCLES.filter((_, i) => m >> i & 1);
  d.scroll = get() / 200; d.cam = CS.map(s => get() / s);
  d.eq = Array.from({ length: get() }, () => ES.map(s => get() / s));
  let prev = KS.map(() => 0);
  d.keys = Array.from({ length: get() }, () => (prev = prev.map(v => v + get())).map((v, i) => v / KS[i]));
  d.length = d.keys.reduce((s, k) => s + k[0] + k[1], 0);
  d.bytes = b.length;
  return d;
}
const toText = b => btoa(String.fromCharCode(...b));
const fromText = s => Uint8Array.from(atob(s), c => c.charCodeAt(0));

/* ---------- 2. Vector helpers ---------- */
const add = (a, b, s = 1) => [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s];
const sub = (a, b) => add(a, b, -1), dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const mul = (a, s) => [a[0] * s, a[1] * s, a[2] * s], len = a => Math.hypot(a[0], a[1], a[2]);
const norm = a => mul(a, 1 / (len(a) || 1)), mix = (a, b, t) => add(mul(a, 1 - t), b, t);
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const rad = Math.PI / 180;

/* ---------- 3. Rig: key poses -> joints ---------- */
const UP = .29, FORE = .27, THIGH = .44, SHIN = .42;

// Hermite between keys. A key with a hold is a dead stop; a key without one is passed through smoothly.
function sample(d, t) {
  const K = d.keys, n = K.length;
  t = (t % d.length + d.length) % d.length;
  let i = 0;
  for (; i < n - 1; i++) { const s = K[i][0] + K[i][1]; if (t < s) break; t -= s; }
  const a = K[i], b = K[(i + 1) % n], h = a[1];
  if (t <= h) return a;
  const dt = a[0], u = Math.min(1, (t - h) / dt), p = K[(i + n - 1) % n], q = K[(i + 2) % n];
  const u2 = u * u, u3 = u2 * u;
  return a.map((v, j) => {
    const m0 = a[1] > 0 ? 0 : (b[j] - p[j]) / (dt + p[0]) * dt, m1 = b[1] > 0 ? 0 : (q[j] - v) / (dt + b[0]) * dt;
    return (2 * u3 - 3 * u2 + 1) * v + (u3 - 2 * u2 + u) * m0 + (3 * u2 - 2 * u3) * b[j] + (u3 - u2) * m1;
  });
}
// Two-bone IK: bend is placed towards the pole, and the target is pulled in if it is out of reach.
function ik(a, c, l1, l2, pole) {
  let v = sub(c, a), D = len(v); const dir = norm(v), M = (l1 + l2) * .999;
  if (D > M) { D = M; c = add(a, dir, D); }
  D = Math.max(D, Math.abs(l1 - l2) + .01);
  const x = (l1 * l1 - l2 * l2 + D * D) / (2 * D), h = Math.sqrt(Math.max(0, l1 * l1 - x * x));
  const p = norm(add(pole, dir, -dot(pole, dir)));
  return [add(add(a, dir, x), p, h), c, p];
}
function solve(d, t) {
  const k = sample(d, t), r = d.gait ? sample(d, t + d.length / 2) : k;
  const pel = [k[2], k[3], k[4]], a1 = k[5] * rad, a2 = (k[5] + k[6]) * rad, tw = k[8] * rad;
  const d1 = [0, Math.cos(a1), Math.sin(a1)], d2 = [0, Math.cos(a2), Math.sin(a2)];
  const X = [Math.cos(tw), 0, -Math.sin(tw)], F = norm(cross(X, d2));
  const mid = add(pel, d1, .22), neck = add(mid, d2, .28), ha = (k[5] + k[6] + k[7]) * rad;
  const hu = [0, Math.cos(ha), Math.sin(ha)], head = add(add(neck, d2, .055), hu, .122);
  const J = { pel, mid, neck, head, hu, hf: norm([Math.sin(tw) * .5, -Math.sin(ha), Math.cos(ha)]), X, F, d1, d2, side: [] };
  [[1, k], [-1, r]].forEach(([s, q]) => {
    let sh = add(add(mid, d2, .225), X, s * .158), h = [s * q[9], q[10], q[11]]; const hip = add(pel, [s * .07, -.02, 0]);
    if (d.chestHands) h = add(add(add(mid, X, h[0]), d2, h[1]), F, h[2]);
    // the shoulder blade lifts as the arm goes overhead
    sh = add(sh, d2, .05 * Math.max(0, Math.min(1, dot(sub(h, sh), d2) / .5)));
    const [el, hand, ap] = ik(sh, h, UP, FORE, [s * q[12], q[13], q[14]]);
    const [kn, an, lp] = ik(hip, [s * q[15], q[16], q[17]], THIGH, SHIN, [s * q[19], q[20], q[21]]);
    J.side.push({ s, sh, el, hand, hip, kn, an, ap, lp, fp: q[18] * rad });
  });
  J.hands = mix(J.side[0].hand, J.side[1].hand, .5);
  return J;
}

/* ---------- 4. Colours ---------- */
const hex = h => [1, 3, 5].map(i => Math.pow(parseInt(h.substr(i, 2), 16) / 255, 2.2));
// skin wall - - metal rubber pad accent hold trim
const PAL = ['#d9a07c', '#2f8f8b', '#3b4160', '#e8743b', '#b4bcc8', '#3a3f52', '#b9503f', '#d8574a', '#e0a93e', '#f1ead9'].map(hex);
const HAIR = hex('#5b3526'), SHIRT = hex('#f4f1ea'), PANTS = hex('#25272e'), SHOE = hex('#f4f1ea'), SOLE = hex('#c9ccd3'), KG = 60;

/* ---------- 5. Low-poly primitives for equipment: rod, cylinder, box ---------- */
// vertex = offset.xyz, end(0|1). Facets get their normal in the shader, so none are stored.
function shapes() {
  const N = 6, M = 12, cap = [], cyl = [], box = [];
  const quad = (o, a, b, c, d) => o.push(...a, ...b, ...c, ...a, ...c, ...d);
  const rows = [[-90, 0], [-40, 0], [0, 0], [0, 1], [40, 1], [90, 1]];
  const cv = ([e, t], j) => { const a = j / N * 2 * Math.PI, c = Math.cos(e * rad); return [c * Math.sin(a), Math.sin(e * rad), c * Math.cos(a), t]; };
  for (let i = 0; i < rows.length - 1; i++) for (let j = 0; j < N; j++) quad(cap, cv(rows[i], j), cv(rows[i], j + 1), cv(rows[i + 1], j + 1), cv(rows[i + 1], j));
  const y = (j, e) => { const a = (j + .5) / M * 2 * Math.PI; return [Math.sin(a), 0, Math.cos(a), e]; };
  for (let j = 0; j < M; j++) { quad(cyl, y(j, 0), y(j + 1, 0), y(j + 1, 1), y(j, 1)); quad(cyl, [0, 0, 0, 1], y(j, 1), y(j + 1, 1), [0, 0, 0, 1]); quad(cyl, [0, 0, 0, 0], y(j, 0), y(j + 1, 0), [0, 0, 0, 0]); }
  const c = [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([x, z]) => t => [x, 0, z, t]);
  c.forEach((p, i) => { const q = c[(i + 1) % 4]; quad(box, p(0), q(0), q(1), p(1)); });
  [0, 1].forEach(t => quad(box, ...c.map(p => p(t))));
  return [cap, cyl, box].map(a => new Float32Array(a));
}

const TINT = `flat out float vR; float rnd(int i){return fract(sin(float(i)*12.9898)*43758.5);}`;
const VS = `#version 300 es
precision highp float; precision highp int;
layout(location=0) in vec4 o; layout(location=3) in vec4 A; layout(location=4) in vec4 B; layout(location=5) in vec4 S; layout(location=6) in vec4 C;
uniform mat4 M; out vec3 vP; out vec4 vC; ${TINT}
void main(){
  vec3 d=B.xyz-A.xyz; vec3 Y=length(d)<1e-4?vec3(0,1,0):normalize(d);
  vec3 X=S.xyz-Y*dot(S.xyz,Y); X=length(X)<1e-3?normalize(vec3(Y.y,Y.z,Y.x)-Y*dot(vec3(Y.y,Y.z,Y.x),Y)):normalize(X);
  vP=mix(A.xyz,B.xyz,o.w)+mix(A.w,B.w,o.w)*(X*o.x*S.w+Y*o.y+cross(X,Y)*o.z);
  vC=C; vR=C.w>.5?.5:rnd(gl_VertexID/6); gl_Position=M*vec4(vP,1);
}`;
const BV = `#version 300 es
precision highp float; precision highp int;
layout(location=0) in vec3 p; layout(location=1) in vec3 c;
uniform mat4 M; out vec3 vP; out vec4 vC; ${TINT}
void main(){vP=p;vC=vec4(c,0);vR=rnd(gl_VertexID/3);gl_Position=M*vec4(p,1);}`;
const SHADE = `uniform highp sampler2DShadow map; uniform mat4 LM;
float sun(vec3 p){vec3 q=(LM*vec4(p,1)).xyz*.5+.5; float s=0.;
  for(int x=-1;x<2;x++)for(int y=-1;y<2;y++)s+=texture(map,vec3(q.xy+vec2(x,y)*.0008,q.z-.0012)); return s/9.;}`;
const FS = `#version 300 es
precision highp float; precision highp int;
in vec3 vP; in vec4 vC; flat in float vR; out vec4 f; uniform vec3 L, E; ${SHADE}
void main(){
  vec3 n=normalize(cross(dFdx(vP),dFdy(vP))); if(dot(n,E-vP)<0.) n=-n;           // one normal per facet
  float d=max(dot(n,L),0.); d*=sun(vP+n*.012);
  vec3 sky=mix(vec3(.34,.25,.30),vec3(.46,.52,.74),n.y*.5+.5);
  vec3 c=vC.rgb*(sky*.95+vec3(1.12,.98,.80)*d)*(.93+.14*vR);
  if(vC.a>.5) c+=pow(max(dot(n,normalize(L+normalize(E-vP))),0.),24.)*.35*d;
  f=vec4(pow(clamp(c,0.,1.),vec3(1./2.2)),1);
}`;
const GV = `#version 300 es
precision highp float; uniform mat4 M; uniform vec3 T; out vec3 p;
void main(){vec2 q=vec2(gl_VertexID&1,gl_VertexID>>1)*2.-1.;p=vec3(q.x*3.4+T.x,0,q.y*3.4+T.z);gl_Position=M*vec4(p,1);}`;
const GF = `#version 300 es
precision highp float; in vec3 p; out vec4 f; uniform vec3 T; uniform float slide; ${SHADE}
void main(){vec2 g=vec2(p.x+.4,p.z+slide)/.8, w=fwidth(g)*1.2, d=abs(fract(g-.5)-.5)/w; float r=length(p.xz-T.xz);
float line=(1.-min(min(d.x,d.y),1.))*.16*(1.-smoothstep(.8,2.6,r)), s=(1.-sun(p+vec3(0,.004,0)))*.62*(1.-smoothstep(2.,3.3,r));
f=vec4(vec3(.13,.13,.33)*s+vec3(1.)*line*(1.-s),s+line*(1.-s));}`;

/* ---------- 6. Engine ---------- */
function create(canvas) {
  const gl = canvas.getContext('webgl2', { antialias: true, alpha: true, premultipliedAlpha: true });
  if (!gl) return null;
  const prog = (v, f) => {
    const p = gl.createProgram();
    [[gl.VERTEX_SHADER, v], [gl.FRAGMENT_SHADER, f]].forEach(([t, s]) => { const o = gl.createShader(t); gl.shaderSource(o, s); gl.compileShader(o); if (!gl.getShaderParameter(o, gl.COMPILE_STATUS)) throw Error(gl.getShaderInfoLog(o)); gl.attachShader(p, o); });
    gl.linkProgram(p); if (!gl.getProgramParameter(p, gl.LINK_STATUS)) throw Error(gl.getProgramInfoLog(p));
    const u = {};
    for (let i = 0; i < gl.getProgramParameter(p, gl.ACTIVE_UNIFORMS); i++) { const n = gl.getActiveUniform(p, i).name; u[n] = gl.getUniformLocation(p, n); }
    return { p, u };
  };
  const P = prog(VS, FS), Q = prog(BV, FS), G = prog(GV, GF), MAX = 120;
  const attr = (list, stride, div) => list.forEach(([l, n, o]) => { gl.enableVertexAttribArray(l); gl.vertexAttribPointer(l, n, gl.FLOAT, false, stride, o); if (div) gl.vertexAttribDivisor(l, 1); });
  const kinds = shapes().map(v => {
    const vao = gl.createVertexArray(), ib = gl.createBuffer(); gl.bindVertexArray(vao);
    gl.bindBuffer(gl.ARRAY_BUFFER, gl.createBuffer()); gl.bufferData(gl.ARRAY_BUFFER, v, gl.STATIC_DRAW); attr([[0, 4, 0]], 16);
    gl.bindBuffer(gl.ARRAY_BUFFER, ib); gl.bufferData(gl.ARRAY_BUFFER, MAX * 64, gl.DYNAMIC_DRAW); attr([[3, 4, 0], [4, 4, 16], [5, 4, 32], [6, 4, 48]], 64, true);
    return { vao, ib, verts: v.length / 4, data: new Float32Array(MAX * 16), n: 0 };
  });
  const mesh = new Float32Array(6 * 3 * 1600), mb = gl.createBuffer(), mvao = gl.createVertexArray(), gvao = gl.createVertexArray(); let mn = 0;
  gl.bindVertexArray(mvao); gl.bindBuffer(gl.ARRAY_BUFFER, mb); gl.bufferData(gl.ARRAY_BUFFER, mesh.byteLength, gl.DYNAMIC_DRAW); attr([[0, 3, 0], [1, 3, 12]], 24);
  const SM = 1536, tex = gl.createTexture(), fbo = gl.createFramebuffer();
  gl.bindTexture(gl.TEXTURE_2D, tex); gl.texStorage2D(gl.TEXTURE_2D, 1, gl.DEPTH_COMPONENT24, SM, SM);
  [[gl.TEXTURE_COMPARE_MODE, gl.COMPARE_REF_TO_TEXTURE], [gl.TEXTURE_COMPARE_FUNC, gl.LEQUAL], [gl.TEXTURE_MIN_FILTER, gl.LINEAR], [gl.TEXTURE_MAG_FILTER, gl.LINEAR], [gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE], [gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE]].forEach(([k, v]) => gl.texParameteri(gl.TEXTURE_2D, k, v));
  gl.bindFramebuffer(gl.FRAMEBUFFER, fbo); gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.DEPTH_ATTACHMENT, gl.TEXTURE_2D, tex, 0); gl.drawBuffers([gl.NONE]); gl.readBuffer(gl.NONE); gl.bindFramebuffer(gl.FRAMEBUFFER, null);
  const S = { yaw: 0, pitch: 0, ex: null };

  const prim = (kind, a, b, ra, rb, col, side = [1, 0, 0], k = 1, mat = 0) => {
    const g = kinds[kind]; if (g.n >= MAX) return;
    g.data.set([...a, ra, ...b, rb, ...side, k, ...(typeof col === 'number' ? PAL[col] : col), mat], g.n++ * 16);
  };

  /* Body. Everything is a loft: rings of points joined by flat facets, open or closed at each end. */
  const tri = (a, b, c, k) => { for (const p of [a, b, c]) { mesh.set(p, mn); mesh.set(k, mn + 3); mn += 6; } };
  const loft = (rings, col, capA, capB) => {
    const n = rings[0].length, pick = (i, j) => typeof col === 'function' ? col(i, j) : col;
    for (let i = 0; i < rings.length - 1; i++) for (let j = 0; j < n; j++) {
      const a = rings[i][j], b = rings[i][(j + 1) % n], c = rings[i + 1][(j + 1) % n], d = rings[i + 1][j], k = pick(i, j);
      if ((i + j) % 2) { tri(a, b, c, k); tri(a, c, d, k); } else { tri(a, b, d, k); tri(b, c, d, k); }
    }
    [[capA, rings[0], 0], [capB, rings[rings.length - 1], rings.length - 2]].forEach(([on, q, i]) => { if (on) for (let j = 1; j < n - 1; j++) tri(q[0], q[j], q[j + 1], pick(i, 0)); });
  };
  // ring: centre, side axis, front axis, half width, depth to the front, depth to the back
  const ring = (c, X, F, w, f, b = f, n = 8, sq = .8) => Array.from({ length: n }, (_, j) => {
    const a = (j + .5) / n * 2 * Math.PI, s = Math.sin(a), k = Math.cos(a), g = v => Math.sign(v) * Math.pow(Math.abs(v), sq);
    return add(add(c, X, g(s) * w), F, g(k) * (k > 0 ? f : b));
  });
  // shortest rotation that carries direction a onto b, applied to v
  const turn = (v, a, b) => { const c = cross(a, b), d = 1 / (1 + Math.max(-.95, dot(a, b))); return add(add(v, cross(c, v)), cross(c, cross(c, v)), d); };

  /* A limb: root ring set into the body, a half-turned ring at the socket, then rings down both bones.
     Rings share one hinge axis, so elbows and knees fold cleanly instead of twisting. */
  function limb(a, m, c, pole, out, inset, n, root, upper, lower) {
    const u = norm(sub(m, a)), l = norm(sub(c, m)), H = norm(cross(u, pole)), Fu = cross(H, u), Fl = cross(H, l);
    const f = dot(Fu, pole) < 0 ? -1 : 1, mid = norm(add(u, l)), Fm = cross(H, mid), half = norm(add(u, out));
    const at = (o, d, F, L) => ([t, w, fr, bk]) => ring(add(o, d, t * L), H, mul(F, f), w, fr, bk, n);
    const rootRing = (p, d, [w, fr, bk]) => ring(p, turn(H, u, d), mul(turn(Fu, u, d), f), w, fr, bk, n);
    return {
      top: [rootRing(add(a, out, -inset), out, root[0]), rootRing(a, half, root[1])],
      up: upper.map(at(a, u, Fu, len(sub(m, a)))), low: lower.map(at(m, l, Fl, len(sub(c, m)))),
      joint: (w, fr, bk) => ring(m, H, mul(Fm, f), w, fr, bk, n), H, l, F: mul(Fl, f)
    };
  }

  function body(J) {
    const X = J.X, F2 = J.F, F1 = cross([1, 0, 0], J.d1), Fm = norm(add(F1, F2)), Xm = norm(add([1, 0, 0], X));
    const lo = (y, ...a) => ring(add(J.pel, J.d1, y), [1, 0, 0], F1, ...a), hi = (y, ...a) => ring(add(J.mid, J.d2, y), X, F2, ...a);
    // hips and shirt
    loft([lo(-.085, .075, .05, .065), lo(-.02, .146, .088, .108), lo(.06, .142, .09, .10), lo(.11, .13, .085, .085)], PANTS, 1, 1);
    loft([lo(.072, .150, .103, .108), lo(.10, .146, .102, .102), ring(J.mid, Xm, Fm, .143, .104, .092), hi(.075, .160, .116, .104), hi(.145, .172, .122, .112), hi(.222, .172, .086, .096), hi(.262, .118, .064, .078), hi(.288, .062, .050, .060)], SHIRT, 1, 1);
    // neck and head
    const c = J.head, hf = J.hf, hx = norm(cross(J.hu, hf)), h = (y, w, f, b, tilt = 0, n = 8) => ring(add(c, J.hu, y), hx, norm(add(hf, J.hu, tilt)), w, f, b, n);
    loft([hi(.262, .060, .052, .062), hi(.300, .058, .049, .058), ring(mix(J.neck, c, .35), X, F2, .05, .046, .052), h(-.05, .05, .04, .065)], i => i ? PAL[0] : SHIRT);
    loft([h(-.122, .036, .088, -.03), h(-.088, .066, .096, .03), h(-.035, .083, .098, .078), h(.02, .088, .094, .098), h(.065, .088, .096, .102), h(.11, .07, .08, .085)], PAL[0], 1, 1);
    loft([h(.03, .097, .082, .112, .50), h(.075, .101, .112, .116, .30), h(.122, .092, .112, .102, .22), h(.155, .05, .078, .058, .18)], HAIR, 0, 1);

    J.side.forEach(q => {
      // arm: sleeve, bare arm, fist
      const A = limb(q.sh, q.el, q.hand, mul(q.ap, -1), norm(add(mul(X, q.s), J.d2, -.9 * Math.max(0, dot(norm(sub(q.el, q.sh)), J.d2)))), .07, 6,
        [[.050, .054, .054], [.054, .057, .057]],
        [[.24, .055, .055, .055], [.50, .054, .054, .052], [.48, .043, .046, .042], [.80, .038, .037, .036]], [[.20, .040, .040, .040], [.52, .034, .034, .034], [.82, .025, .024, .024]]);
      loft([...A.top, A.up[0], A.up[1]], SHIRT, 1, 1);
      loft([A.up[2], A.up[3], A.joint(.038, .037, .040), ...A.low], PAL[0]);
      const w = t => add(q.hand, A.l, t), fist = (t, a, b) => ring(w(t), A.H, A.F, a, b, b, 6);
      loft([fist(-.055, .025, .024), fist(-.03, .036, .034), fist(.018, .041, .038), fist(.042, .032, .028)], PAL[0], 0, 1);
      loft([ring(add(w(-.02), A.H, -q.s * .026), A.H, A.F, .014, .016, .016, 4), ring(add(add(w(.022), A.H, -q.s * .034), A.F, -.026), A.H, A.F, .012, .013, .013, 4)], PAL[0], 1, 1);
      // leg: long trousers down to the shoe
      const B = limb(q.hip, q.kn, q.an, q.lp, mul(J.d1, -1), .05, 8,
        [[.066, .078, .092], [.076, .084, .092]],
        [[.30, .077, .083, .080], [.70, .064, .067, .064]], [[.16, .056, .058, .058], [.36, .057, .050, .068], [.66, .049, .046, .056], [.96, .046, .050, .050]]);
      loft([...B.top, ...B.up, B.joint(.058, .062, .056), ...B.low], PANTS, 1, 1);
      // shoe
      const f = norm([q.s * .16, -Math.sin(q.fp), Math.cos(q.fp)]), sd = norm(cross([0, Math.cos(q.fp), Math.sin(q.fp)], f)), up = cross(f, sd), g = add(q.an, up, -.08);
      const pt = (z, x, y) => add(add(add(g, f, z), sd, x), up, y), sec = ([z, w, h]) => [[-w, .016], [-w * .98, h * .62], [-w * .5, h], [w * .5, h], [w * .98, h * .62], [w, .016]].map(([x, y]) => pt(z, x, y));
      loft([[-.066, .030, .082], [-.045, .040, .110], [.028, .042, .108], [.075, .047, .072], [.130, .046, .058], [.168, .028, .036]].map(sec), SHOE, 1, 1);
      const sole = y => [[-.074, .026], [-.05, .043], [.03, .044], [.09, .051], [.14, .047], [.177, .026]].flatMap(([z, w]) => [[z, w]]).reduce((o, [z, w]) => [pt(z, -w, y), ...o, pt(z, w, y)], []);
      loft([sole(0), sole(.022)], SOLE, 1, 1);
    });
  }

  function barbell(c, sag) {
    const kg = KG, y = v => [v * 1, 0, 0], at = (x, k = 1) => add(c, [x, sag * k, 0]);
    prim(1, add(c, y(-.62)), add(c, y(.62)), .013, .013, 4, [0, 1, 0], 1, 1);
    [1, -1].forEach(s => {
      prim(1, add(c, y(s * .62)), at(s * 1.02), .02, .02, 4, [0, 1, 0], 1, 1);
      prim(1, add(c, y(s * .61)), add(c, y(s * .635)), .034, .034, 4, [0, 1, 0], 1, 1);
      let left = Math.max(0, (kg - 20) / 2), x = .645;
      [[20, .225, .042, 7], [10, .225, .026, 6], [5, .16, .024, 5], [2.5, .11, .02, 4]].forEach(([w, r, t, col]) => {
        while (left >= w - 1e-6) {
          prim(1, at(s * x, .5), at(s * (x + t), .5), r, r, col, [0, 1, 0]);
          prim(1, at(s * (x - .004), .5), at(s * (x + t + .004), .5), r * .42, r * .42, 5, [0, 1, 0]);
          left -= w; x += t + .012;
        }
      });
    });
  }

  function gear(J, t) {
    const d = S.ex, AX = [[1, 0, 0], [0, 1, 0], [0, 0, 1]], ph = t / d.length;
    d.eq.forEach(e => {
      const [kind, anc, ax, ay, az, bx, by, bz, ra, rb, k, side, col, mir] = e, mat = col === 4 ? 1 : 0;
      if (kind === 3) { // bar whip: the ends lag behind the hands' acceleration
        const h = .06, y = s => solve(d, t + s).hands[1], acc = (y(h) + y(-h) - 2 * J.hands[1]) / (h * h);
        return barbell(J.hands, Math.max(-.05, Math.min(.05, -acc * .0035 * Math.min(1.6, KG / 60))) - KG * .00006);
      }
      (mir ? [1, -1] : [1]).forEach(s => {
        const a = [ax * s, ay, az], b = [bx * s, by, bz], hand = J.side[s > 0 ? 0 : 1].hand;
        const go = (A, B, z = 1) => prim(kind, A, B, ra * z, rb * z, col, AX[side], k, mat);
        if (anc === 0) go(a, b);
        else if (anc === 1) go(add(J.hands, a), add(J.hands, b));      // rides with both hands
        else if (anc === 2) go(add(hand, a), add(hand, b));            // one per hand
        else if (anc === 3) go(a, add(J.hands, b));                    // cable: fixed point to hands
        else if (anc === 4) { const o = [0, -J.hands[1], 0]; go(add(a, o), add(b, o)); } // counterweight
        else if (anc === 5) {                                          // wall hold, slides past and wraps
          const w = d.scroll, off = -(ph + (s < 0 ? .5 : 0)) % 1 * w;
          for (let i = -3; i < 5; i++) { const y = ay + off + i * w, z = Math.min(1, (y - .03) * 9, (2.42 - y) * 9); if (z > .05) go([a[0], y, a[2]], [b[0], y + by - ay, b[2]], z); }
        }
      });
    });
  }

  function camera(asp) {
    const [yaw, pitch, dist, ty] = S.ex.cam, y = (yaw + S.yaw) * rad, p = Math.max(-2, Math.min(75, pitch + S.pitch)) * rad;
    const D = dist * .88 * Math.max(1, 0.8 / asp), T = [0, ty, 0], f = 1 / Math.tan(14 * rad), n = .5, r = 40;
    const E = add(T, [Math.sin(y) * Math.cos(p), Math.sin(p), Math.cos(y) * Math.cos(p)], D);
    const z = norm(sub(E, T)), x = norm(cross([0, 1, 0], z)), u = cross(z, x);
    const V = [x[0], u[0], z[0], 0, x[1], u[1], z[1], 0, x[2], u[2], z[2], 0, -dot(x, E), -dot(u, E), -dot(z, E), 1];
    const Q = [f / asp, 0, 0, 0, 0, f, 0, 0, 0, 0, (r + n) / (n - r), -1, 0, 0, 2 * r * n / (n - r), 0], M = new Float32Array(16);
    for (let c = 0; c < 4; c++) for (let i = 0; i < 4; i++) { let s = 0; for (let j = 0; j < 4; j++) s += Q[j * 4 + i] * V[c * 4 + j]; M[c * 4 + i] = s; }
    return { M, E };
  }

  function sunMatrix(z0) {
    const z = light, x = norm(cross([0, 1, 0], z)), u = cross(z, x), T = [0, 1, z0], r = 2.1, M = new Float32Array(16);
    [x, u, mul(z, -1)].forEach((a, i) => { const k = i < 2 ? 1 / r : 1 / 4; for (let c = 0; c < 3; c++) M[c * 4 + i] = a[c] * k; M[12 + i] = -dot(a, T) * k; }); M[15] = 1; return M;
  }
  const light = [0, 1, 0];

  function render(t, w = canvas.width, h = canvas.height) {
    const d = S.ex; if (!d) return;
    kinds.forEach(g => g.n = 0); mn = 0;
    const J = solve(d, t); body(J); gear(J, t);
    const la = (d.cam[0] + 46) * rad; light.splice(0, 3, ...norm([Math.sin(la) * .62, .82, Math.cos(la) * .62]));
    const { M, E } = camera(w / h), T = [0, 0, J.pel[2] * .5], LM = sunMatrix(T[2]);
    kinds.forEach(g => { gl.bindBuffer(gl.ARRAY_BUFFER, g.ib); gl.bufferSubData(gl.ARRAY_BUFFER, 0, g.data, 0, g.n * 16); });
    gl.bindBuffer(gl.ARRAY_BUFFER, mb); gl.bufferSubData(gl.ARRAY_BUFFER, 0, mesh, 0, mn);
    const scene = view => {
      [P, Q].forEach(({ p, u }) => { gl.useProgram(p); gl.uniformMatrix4fv(u.M, false, view); gl.uniformMatrix4fv(u.LM, false, LM); gl.uniform3fv(u.L, light); gl.uniform3fv(u.E, E); });
      gl.bindVertexArray(mvao); gl.drawArrays(gl.TRIANGLES, 0, mn / 6);
      gl.useProgram(P.p); kinds.forEach(g => { if (g.n) { gl.bindVertexArray(g.vao); gl.drawArraysInstanced(gl.TRIANGLES, 0, g.verts, g.n); } });
    };
    gl.disable(gl.BLEND); gl.disable(gl.CULL_FACE); gl.enable(gl.DEPTH_TEST); gl.depthMask(true);
    gl.bindTexture(gl.TEXTURE_2D, null); gl.bindFramebuffer(gl.FRAMEBUFFER, fbo); gl.viewport(0, 0, SM, SM); gl.clear(gl.DEPTH_BUFFER_BIT); scene(LM);
    gl.bindFramebuffer(gl.FRAMEBUFFER, null); gl.bindTexture(gl.TEXTURE_2D, tex);
    gl.viewport(0, 0, w, h); gl.clearColor(0, 0, 0, 0); gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.enable(gl.BLEND); gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA); gl.depthMask(false);
    gl.useProgram(G.p); gl.bindVertexArray(gvao); gl.uniformMatrix4fv(G.u.M, false, M); gl.uniformMatrix4fv(G.u.LM, false, LM); gl.uniform3fv(G.u.T, T);
    gl.uniform1f(G.u.slide, d.gait && !d.climb ? t / d.length * d.scroll % .8 : 0);
    gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
    gl.disable(gl.BLEND); gl.depthMask(true); scene(M);
  }
  return { state: S, render, load(b) { S.ex = unpack(b); S.yaw = S.pitch = 0; return S.ex; } };
}

root.RepEngine = { create, pack, unpack, toText, fromText, solve, MUSCLES };
})(typeof window === 'undefined' ? globalThis : window);
