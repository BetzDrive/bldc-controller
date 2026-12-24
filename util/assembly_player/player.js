// Draws the build steps in 3D. Data comes from make_film.py: packed meshes, wire centre lines and one track of moves per part.
try { (() => {
"use strict";
const host = document.getElementById("asm3d"), box = document.getElementById("asm-data");
if (!host || !box) return;
const say = (t) => { const p = host.querySelector("[data-asm-note]"); if (p) p.textContent = t; };
const cv = document.createElement("canvas"), gl = cv.getContext("webgl2", { antialias: true, alpha: true, premultipliedAlpha: true });
if (!gl) { say("This browser cannot show the 3D view. The pictures below show the same steps."); return; }

// --- data
// Unpacks zlib data. The browser's own DecompressionStream has to wait for the page to load, which took seconds in WebKitGTK.
function unpack(a, size) {
  const out = new Uint8Array(size), base = (e) => { const r = []; let v = 0; for (const n of e) { r.push(v); v += 1 << n; } return r; };
  const LE = [0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0], DE = [0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13], LB = base(LE).map((v) => v + 3), DB = base(DE).map((v) => v + 1); LB[28] = 258;
  let i = 2, b = 0, n = 0, o = 0; const bits = (k) => { while (n < k) { b |= a[i++] << n; n += 8; } const v = b & ((1 << k) - 1); b >>>= k; n -= k; return v; };
  const tree = (l) => { const c = new Uint16Array(16), f = new Uint16Array(16), t = new Uint16Array(l.length); for (const v of l) c[v]++; c[0] = 0; for (let k = 1; k < 16; k++) f[k] = f[k - 1] + c[k - 1]; l.forEach((v, k) => { if (v) t[f[v]++] = k; }); return [c, t]; };
  const sym = ([c, t]) => { for (let code = 0, first = 0, at = 0, k = 1; k < 16; k++) { code |= bits(1); if (code - c[k] < first) return t[at + code - first]; at += c[k]; first = (first + c[k]) << 1; code <<= 1; } throw new Error("damaged data"); };
  for (let end = 0; !end;) {
    end = bits(1); const type = bits(2); let L, W;
    if (type === 0) { b = n = 0; const len = a[i] | a[i + 1] << 8; i += 4; out.set(a.subarray(i, i + len), o); o += len; i += len; continue; }
    if (type === 1) { L = tree(Array.from({ length: 288 }, (_, k) => k < 144 ? 8 : k < 256 ? 9 : k < 280 ? 7 : 8)); W = tree(Array(30).fill(5)); }
    else {
      const hl = bits(5) + 257, hd = bits(5) + 1, hc = bits(4) + 4, cl = Array(19).fill(0), l = []; for (let k = 0; k < hc; k++) cl[[16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15][k]] = bits(3);
      const C = tree(cl); while (l.length < hl + hd) { const v = sym(C); if (v < 16) l.push(v); else { const w = v === 16 ? l[l.length - 1] : 0; for (let q = v === 16 ? 3 + bits(2) : v === 17 ? 3 + bits(3) : 11 + bits(7); q--;) l.push(w); } }
      L = tree(l.slice(0, hl)); W = tree(l.slice(hl));
    }
    for (;;) { let v = sym(L); if (v < 256) { out[o++] = v; continue; } if (v === 256) break; v -= 257; const len = LB[v] + bits(LE[v]), d = sym(W), far = DB[d] + bits(DE[d]); for (let k = 0; k < len; k++, o++) out[o] = out[o - far]; }
  }
  if (o !== size) throw new Error("damaged data"); return out;
}
const packed = atob(box.textContent.trim()), bytes = new Uint8Array(packed.length); for (let i = 0; i < packed.length; i++) bytes[i] = packed.charCodeAt(i); box.textContent = "";
const [cutAt, size] = box.dataset.meta.split(" ").map(Number), raw = unpack(bytes, size);
const D = JSON.parse(new TextDecoder().decode(raw.subarray(cutAt)));
const names = Object.keys(D.parts), i16 = new Int16Array(raw.buffer.slice(0, cutAt)), last = D.end;
const hex = (h) => [1, 3, 5].map((i) => (parseInt(h.slice(i, i + 2), 16) / 255) ** 1.6);

// --- small maths
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2], add = (a, b, s = 1) => [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const unit = (a) => { const l = Math.hypot(a[0], a[1], a[2]) || 1; return [a[0] / l, a[1] / l, a[2] / l]; };
const clamp = (x, a, b) => Math.min(b, Math.max(a, x)), ease = (x) => { x = clamp(x, 0, 1); return x * x * (3 - 2 * x); };
const turn = (x, deg) => {      // turn about the axis x, as three rows
  const a = deg * Math.PI / 180, c = Math.cos(a), s = Math.sin(a), t = 1 - c, [i, j, k] = x;
  return [[t * i * i + c, t * i * j - s * k, t * i * k + s * j], [t * i * j + s * k, t * j * j + c, t * j * k - s * i], [t * i * k - s * j, t * j * k + s * i, t * k * k + c]];
};
const mv = (m, v) => [dot(m[0], v), dot(m[1], v), dot(m[2], v)], col = (m, i) => [m[0][i], m[1][i], m[2][i]];
const mm = (a, b) => a.map((r) => [0, 1, 2].map((i) => dot(r, col(b, i))));
const ID = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
const mix3 = (a, b, u) => a.map((v, i) => v + (b[i] - v) * u);
const quat = (m) => {
  const t = m[0][0] + m[1][1] + m[2][2]; let q;
  if (t > 0) { const s = 2 * Math.sqrt(t + 1); q = [s / 4, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s]; }
  else { const i = m[0][0] > m[1][1] ? (m[0][0] > m[2][2] ? 0 : 2) : (m[1][1] > m[2][2] ? 1 : 2), j = (i + 1) % 3, k = (i + 2) % 3, s = 2 * Math.sqrt(1 + m[i][i] - m[j][j] - m[k][k]); q = [(m[k][j] - m[j][k]) / s, 0, 0, 0]; q[i + 1] = s / 4; q[j + 1] = (m[j][i] + m[i][j]) / s; q[k + 1] = (m[k][i] + m[i][k]) / s; }
  return q;
};
const rot = ([w, x, y, z]) => [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]];
const slerp = (a, b, u) => {
  let c = a.reduce((s, v, i) => s + v * b[i], 0); if (c < 0) { b = b.map((v) => -v); c = -c; }
  let p = 1 - u, q = u; if (c < .9995) { const t = Math.acos(c), s = Math.sin(t); p = Math.sin(p * t) / s; q = Math.sin(q * t) / s; }
  const r = a.map((v, i) => v * p + b[i] * q), l = Math.hypot(...r); return r.map((v) => v / l);
};

// --- meshes: smooth over curves, sharp at edges, thin lines along the edges
const tri = [], lin = [], G = {}; let at = 0, nTri = 0, nLin = 0;
for (const k of names) {
  const [nv, nf] = D.parts[k].n, P = new Float32Array(nv * 3), F = new Uint16Array(nf * 3);
  for (let a = 0; a < 3; a++) for (let i = 0, s = 0; i < nv; i++) { s += i16[at++]; P[i * 3 + a] = s * D.unit; }
  for (let i = 0, s = 0; i < nf * 3; i++) { s = (s + i16[at++]) & 65535; F[i] = s; }
  const N = new Float32Array(nf * 3), A = new Float32Array(nf), head = new Int32Array(nv + 1), of = new Int32Array(nf * 3);
  for (let f = 0; f < nf; f++) {
    const [a, b, c] = [F[f * 3] * 3, F[f * 3 + 1] * 3, F[f * 3 + 2] * 3], ux = P[b] - P[a], uy = P[b + 1] - P[a + 1], uz = P[b + 2] - P[a + 2], vx = P[c] - P[a], vy = P[c + 1] - P[a + 1], vz = P[c + 2] - P[a + 2];
    const x = uy * vz - uz * vy, y = uz * vx - ux * vz, z = ux * vy - uy * vx, l = Math.hypot(x, y, z) || 1; N[f * 3] = x / l; N[f * 3 + 1] = y / l; N[f * 3 + 2] = z / l; A[f] = l;
    for (let i = 0; i < 3; i++) head[F[f * 3 + i] + 1]++;
  }
  for (let i = 0; i < nv; i++) head[i + 1] += head[i];
  const fill = head.slice(); for (let i = 0; i < nf * 3; i++) of[fill[F[i]]++] = (i / 3) | 0;
  const out = new Float32Array(nf * 18), edges = new Map(), ln = [];
  for (let f = 0; f < nf; f++) for (let i = 0; i < 3; i++) {
    const v = F[f * 3 + i], w = F[f * 3 + (i + 1) % 3], o = (f * 3 + i) * 6; let x = 0, y = 0, z = 0;
    for (let q = head[v]; q < head[v + 1]; q++) { const h = of[q]; if (N[h * 3] * N[f * 3] + N[h * 3 + 1] * N[f * 3 + 1] + N[h * 3 + 2] * N[f * 3 + 2] > .8) { x += N[h * 3] * A[h]; y += N[h * 3 + 1] * A[h]; z += N[h * 3 + 2] * A[h]; } }
    const l = Math.hypot(x, y, z) || 1; out[o] = P[v * 3]; out[o + 1] = P[v * 3 + 1]; out[o + 2] = P[v * 3 + 2]; out[o + 3] = x / l; out[o + 4] = y / l; out[o + 5] = z / l;
    const key = v < w ? v * 65536 + w : w * 65536 + v, e = edges.get(key); if (e === undefined) edges.set(key, f);
    else if (N[e * 3] * N[f * 3] + N[e * 3 + 1] * N[f * 3 + 1] + N[e * 3 + 2] * N[f * 3 + 2] < .82) for (const q of [v, w]) ln.push(P[q * 3], P[q * 3 + 1], P[q * 3 + 2], 0, 0, 0);
  }
  const some = []; for (let i = 0, st = Math.max(1, Math.floor(nv / 90)); i < nv; i += st) some.push([P[i * 3], P[i * 3 + 1], P[i * 3 + 2]]);
  G[k] = { c: hex(D.parts[k].c), t: [nTri, nf * 3], l: [nLin, ln.length / 6], some, p: D.parts[k].p, x: D.parts[k].x };
  tri.push(out); lin.push(new Float32Array(ln)); nTri += nf * 3; nLin += ln.length / 6;
}
const join = (list, n) => { const r = new Float32Array(n * 6); let o = 0; for (const a of list) { r.set(a, o); o += a.length; } return r; };

// --- WebGL
const sh = (type, src) => { const s = gl.createShader(type); gl.shaderSource(s, "#version 300 es\nprecision highp float;\n" + src); gl.compileShader(s); if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s)); return s; };
const pr = gl.createProgram();
gl.attachShader(pr, sh(gl.VERTEX_SHADER, `layout(location=0) in vec3 p; layout(location=1) in vec3 n; uniform mat3 R,V; uniform vec3 T,F; uniform vec2 S; uniform float Z; out vec3 vn,wp;
void main(){ wp=R*p+T; vec3 e=V*(wp-F); vn=V*(R*n); gl_Position=vec4(e.xy*S,-e.z/400.-Z,1.); }`));
gl.attachShader(pr, sh(gl.FRAGMENT_SHADER, `in vec3 vn,wp; uniform vec3 C,H; uniform float A,L; uniform vec3 K; out vec4 o;
void main(){ if(K.z>.5&&dot(wp.xy,K.xy)>0.) discard;
 if(A<.99){ ivec2 q=ivec2(gl_FragCoord.xy)&3; int i=q.x+q.y*4; float b=(float(int[16](0,8,2,10,12,4,14,6,3,11,1,9,15,7,13,5)[i])+.5)/16.; if(A<b) discard; }
 vec3 c; if(L>.5) c=C*.22; else if(!gl_FrontFacing) c=C*.42; else { vec3 N=normalize(vn);
 float d=max(dot(N,normalize(vec3(-.4,.6,.7))),0.), f=max(dot(N,normalize(vec3(.8,-.1,.5))),0.), s=pow(max(dot(N,normalize(vec3(-.2,.35,1.))),0.),30.); c=C*(.26+.72*d+.24*f)+s*.12; }
 c+=H; o=vec4(pow(c,vec3(.625)),1.); }`));
gl.linkProgram(pr); if (!gl.getProgramParameter(pr, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(pr));
gl.useProgram(pr); const U = {}; for (const u of "R V T F S Z C H A L K".split(" ")) U[u] = gl.getUniformLocation(pr, u);
const vao = (data) => { const a = gl.createVertexArray(), b = gl.createBuffer(); gl.bindVertexArray(a); gl.bindBuffer(gl.ARRAY_BUFFER, b); if (data) gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW); for (const i of [0, 1]) { gl.enableVertexAttribArray(i); gl.vertexAttribPointer(i, 3, gl.FLOAT, false, 24, i * 12); } return [a, b]; };
const [vt] = vao(join(tri, nTri)), [vl] = vao(join(lin, nLin)), [vw, bw] = vao(null);
gl.enable(gl.DEPTH_TEST); gl.enable(gl.POLYGON_OFFSET_FILL); gl.polygonOffset(1, 1);

// --- wires
for (const w of Object.values(D.wires)) { w.rgb = hex(w.c); for (const k in w.k) w.k[k] = Float32Array.from(w.k[k]); w.n = Object.values(w.k)[0].length / 3; }
const SIDES = 8, ring = Array.from({ length: SIDES }, (_, i) => [Math.cos(i * 2 * Math.PI / SIDES), Math.sin(i * 2 * Math.PI / SIDES)]);
function tube(P, n, r) {
  const rings = []; let e = [.3, .9, .31];
  for (let i = 0; i < n; i++) {
    const a = Math.max(0, i - 1) * 3, b = Math.min(n - 1, i + 1) * 3, t = unit([P[b] - P[a], P[b + 1] - P[a + 1], P[b + 2] - P[a + 2]]); e = unit(add(e, t, -dot(e, t))); const f = cross(t, e), c = [P[i * 3], P[i * 3 + 1], P[i * 3 + 2]];
    const rg = ring.map(([x, y]) => { const m = [e[0] * x + f[0] * y, e[1] * x + f[1] * y, e[2] * x + f[2] * y]; return [add(c, m, r), m]; });
    if (i === 0) rings.push(ring.map(() => [c, t.map((v) => -v)])); rings.push(rg); if (i === n - 1) rings.push(ring.map(() => [c, t]));
  }
  const o = new Float32Array((rings.length - 1) * SIDES * 36); let k = 0;
  for (let i = 0; i + 1 < rings.length; i++) for (let j = 0; j < SIDES; j++) { const q = (j + 1) % SIDES; for (const [u, v] of [[i, j], [i, q], [i + 1, j], [i, q], [i + 1, q], [i + 1, j]]) { const [p, m] = rings[u][v]; o.set(p, k); o.set(m, k + 3); k += 6; } }
  return o;
}

// --- where is everything at time T
const seg = (tr, T) => { let s = tr[0]; for (const q of tr) if (q[0] <= T) s = q; else break; return s; };
const val = (k, ch, T, d) => { const tr = D.track[k]?.[ch]; if (!tr) return d; const s = seg(tr, T), u = ease((T - s[0]) / (s[1] - s[0])); return typeof s[2] === "number" ? s[2] + (s[3] - s[2]) * u : mix3(s[2], s[3], u); };
function place(k, T) {
  const o = val(k, "o", T, [0, 0, 0]), r = val(k, "r", T, 0), a = val(k, "a", T, 0), g = G[k]; let R = r ? turn([0, 0, 1], r) : ID, t = o;
  if (a) { const S = turn(g.x, a), p = add(g.p, mv(S, g.p), -1); t = add(o, mv(R, p)); R = mm(R, S); }
  return { R, t };
}
const plugged = (w, T) => {     // a J2 lead whose contact sits in the plug: follows the plug
  const [x, k0, k1, tx, ty] = w.plug, m = place("plug_J2_output", T), a = [tx, ty, 1.5], b = [tx, ty, 1.5 - k1 / 3], d = add(mv(m.R, [x, 4, D.plugz]), m.t), c = add(d, mv(m.R, [0, -k0 / 3, 0])), n = w.n, P = new Float32Array(n * 3), z0 = Object.values(w.k)[0][2], N0 = 14;
  for (let i = 0; i < n; i++) { let q; if (i < N0) q = [tx, ty, z0 + (1.5 - z0) * i / N0]; else { const u = (i - N0) / (n - 1 - N0), v = 1 - u; q = [0, 1, 2].map((j) => v * v * v * a[j] + 3 * v * v * u * b[j] + 3 * v * u * u * c[j] + u * u * u * d[j]); } P.set(q, i * 3); }
  return P;
};
function line(k, T) {
  const w = D.wires[k], s = seg(D.track[k].k, T), u = ease((T - s[0]) / (s[1] - s[0])), get = (q) => q === "P" ? plugged(w, T) : w.k[q], a = get(s[2]); if (u <= 0 || s[2] === s[3]) return { P: u > 0 ? get(s[3]) : a, s, u };
  const b = get(s[3]); if (u >= 1) return { P: b, s, u }; const P = new Float32Array(a.length); for (let i = 0; i < P.length; i++) P[i] = a[i] + (b[i] - a[i]) * u; return { P, s, u };
}
const tip = (P) => { const i = P.length - 3, j = i - 6; return [[P[i], P[i + 1], P[i + 2]], unit([P[i] - P[j], P[i + 1] - P[j + 1], P[i + 2] - P[j + 2]])]; };
function carried(k, T) {        // contacts and P_T1 sit on the ends of their leads
  const lead = k === "T1_receptacle" ? ["pair_0", "pair_1"] : D.contacts[+k.slice(8)], L = lead.map((q) => line(q, T)), m = place(lead[0], T), o = place(k, T).t;
  let c = [0, 0, 0], d = [0, 0, 0]; for (const q of L) { let [p, t] = tip(q.P); if (k === "T1_receptacle") { const e = q.P.length - 3, f = e - 45; t = unit([p[0] - q.P[f], p[1] - q.P[f + 1], p[2] - q.P[f + 2]]); } c = add(c, p, 1 / L.length); d = add(d, t); } d = unit(d);
  let R; if (k === "T1_receptacle") { const { s, u } = L[0]; if (u >= 1 && s[3] === "final") d = [0, 1, 0]; let z = mix3(D.up[s[2]], D.up[s[3]], u); z = unit(add(z, d, -dot(z, d))); const x = cross(d, z); R = [0, 1, 2].map((i) => [x[i], d[i], z[i]]); c = add(c, mv(R, G[k].p), -1); }
  else { let x = unit(add([1, 0, 0], d, -d[0])); const y = cross(d, x); R = [0, 1, 2].map((i) => [x[i], y[i], d[i]]); }
  return { R: mm(m.R, R), t: add(add(mv(m.R, c), m.t), o) };
}
const pos = (k, T) => k === "T1_receptacle" || k.startsWith("contact_") ? carried(k, T) : place(k, T);
const cams = D.beats.filter((b) => b.cam).map((b) => ({ t: b.t, q: quat(b.cam.slice(0, 3)), f: b.cam[3], h: b.cam[4], w: b.cam[5], lie: b.cam[6], jump: b.cam[7] })), TURN = 1.3;
function camera(T) {
  let i = 0; while (i + 1 < cams.length && cams[i + 1].t <= T) i++; const b = cams[i], a = cams[Math.max(0, i - 1)], u = ease((T - b.t) / TURN); if (!i || u >= 1 || b.jump) return b;
  return { q: slerp(a.q, b.q, u), f: mix3(a.f, b.f, u), h: a.h + (b.h - a.h) * u, w: a.w + (b.w - a.w) * u, lie: b.lie };
}
const beatAt = (T) => { let i = 0; while (i + 1 < D.beats.length && D.beats[i + 1].t <= T + 1e-6) i++; return i; };
const stepEnd = (s) => s + 1 < D.steps.length ? D.steps[s + 1].t - .02 : last;
const busy = D.steps.map((s, i) => { if (!i) return new Set(names); const e = stepEnd(i), r = new Set(); for (const [k, tr] of Object.entries(D.track)) for (const ch in tr) for (const q of tr[ch]) if (ch !== "v" && q[1] > s.t + .5 && q[0] < e) r.add(k); for (const b of D.beats) if (b.s === i) for (const k of b.hi || []) r.add(k); for (const k of r) if (k.startsWith("lead_")) names.filter((n) => n.startsWith("contact_")).forEach((n) => r.add(n)); return r; });

// --- page
const css = document.createElement("style"); css.textContent = `
#asm3d.is-live{width:min(1240px,calc(100vw - 24px));margin-left:50%;transform:translateX(-50%);background:var(--surface);border:1px solid var(--border);border-radius:14px;overflow:hidden;scroll-margin-top:10px}
.asm-stage{display:grid;grid-template-columns:minmax(0,1.75fr) minmax(0,1fr)}
.asm-view{position:relative;height:clamp(300px,62vh,600px);background:radial-gradient(circle at 50% 45%,#23252b,var(--surface-code)); /* crew-palette-ok */}
.asm-view canvas{position:absolute;inset:0;width:100%;height:100%;touch-action:pan-y;cursor:grab;outline-offset:-3px}
.asm-view canvas:active{cursor:grabbing}
#asm3d .asm-view svg{position:absolute;inset:0;width:100%;height:100%;max-width:none;pointer-events:none}
.asm-l{stroke:var(--muted);stroke-width:1}.asm-d{fill:var(--accent)}
.asm-a,.asm-b{font-family:var(--font-sans);fill:var(--text);font-size:13px;font-weight:600;paint-order:stroke;stroke:var(--surface-code);stroke-width:4px;stroke-linejoin:round}
.asm-b{fill:var(--muted);font-size:11.5px;font-weight:400}
.asm-side{display:flex;flex-direction:column;height:clamp(300px,62vh,600px);border-left:1px solid var(--border);padding:16px 0 0 18px}
.asm-side .asm-title{margin:0 14px 10px 0;font-size:16px}
.asm-text{overflow-y:auto;padding:0 14px 14px 0;font-size:14px;position:relative}
.asm-text ol{padding-left:26px}.asm-text li{padding:4px 8px;border-radius:8px;border-left:2px solid transparent;color:var(--muted);transition:background .2s,color .2s}
.asm-text li.is-now{color:var(--text);background:var(--surface2);border-left-color:var(--accent)}
.asm-scrub{padding:12px 16px 0}.asm-marks{display:flex;gap:3px;padding:0 1px}.asm-marks i{height:4px;border-radius:2px;background:var(--border-strong);min-width:0;flex-basis:0}.asm-marks i.is-past{background:var(--accent)}
.asm-bar{width:100%;margin:2px 0 0;height:28px;accent-color:var(--accent);cursor:pointer}
.asm-row{display:flex;flex-wrap:wrap;gap:8px;padding:4px 16px 14px;align-items:center}.asm-gap{flex:1}
.asm-btn{font:600 13px var(--font-sans);color:var(--text);background:var(--surface2);border:1px solid var(--border-strong);border-radius:9px;min-height:40px;padding:0 14px;cursor:pointer}
.asm-btn:hover{border-color:var(--accent)}.asm-btn:focus-visible{outline:2px solid var(--accent);outline-offset:2px}.asm-btn:disabled{opacity:.4;cursor:default}.asm-btn[aria-pressed=true]{border-color:var(--accent);color:var(--accent)}
.asm-btn.is-main{background:var(--accent);color:var(--bg);border-color:var(--accent);min-width:84px}.asm-btn.is-small{min-height:28px;padding:0 11px;border-radius:999px;font-size:12px;color:var(--accent)}
.asm-pick{max-width:min(320px,100%);min-width:0;-webkit-appearance:none;appearance:none;color-scheme:dark}.asm-pick option{background:var(--surface2);color:var(--text)}
.asm-big{position:absolute;left:50%;top:50%;transform:translate(-50%,-50%);display:flex;align-items:center;gap:12px;font:700 17px var(--font-sans);color:var(--bg);background:var(--accent);border:0;border-radius:999px;padding:0 26px 0 22px;height:58px;white-space:nowrap;cursor:pointer;box-shadow:0 6px 28px rgba(0,0,0,.55)}
.asm-big::before{content:"";border-left:16px solid var(--bg);border-top:10px solid transparent;border-bottom:10px solid transparent}.asm-big[hidden]{display:none}.asm-big:focus-visible{outline:3px solid var(--text);outline-offset:3px}
@media(max-width:760px){#asm3d.is-live{display:flex;flex-direction:column}.asm-stage{display:contents}.asm-view{height:min(88vw,50vh);min-height:250px}.asm-scrub{order:1;padding:10px 12px 0}
.asm-row{order:2;display:grid;grid-template-columns:repeat(3,minmax(0,1fr));padding:2px 12px 12px}.asm-gap{display:none}.asm-btn{padding:0 6px;min-height:44px}.asm-btn.is-small{padding:0 12px;min-height:36px}.asm-pick{grid-column:1/-1;order:9;max-width:none;padding:0 12px}
.asm-side{order:3;height:auto;border-left:0;border-top:1px solid var(--border);padding:14px 0 0 14px}.asm-text{overflow:visible}.asm-a{font-size:11.5px}}
`; document.head.append(css);
const el = (tag, cls, ...kids) => { const e = document.createElement(tag); if (cls) e.className = cls; e.append(...kids); return e; };
const btn = (text, label, fn, cls = "") => { const b = el("button", "asm-btn " + cls, text); b.type = "button"; b.setAttribute("aria-label", label); b.title = label; b.addEventListener("click", fn); return b; };
const NS = "http://www.w3.org/2000/svg", svg = document.createElementNS(NS, "svg"); svg.setAttribute("aria-hidden", "true");
cv.setAttribute("role", "img"); cv.tabIndex = 0;
const cards = D.steps.map((s) => document.querySelector(`[data-crew-id="step-${s.n}"]`)), titles = cards.map((c) => c.querySelector("h3").textContent);
const head = el("h3", "asm-title"), text = el("div", "asm-text"), view = el("div", "asm-view", cv, svg), side = el("div", "asm-side", head, text);
const bPlay = btn("Play", "Play", () => playing ? stop() : play(last), "is-main"), bPrev = btn("Back", "Previous step", () => go(-1)), bNext = btn("Next step", "Play the next step", () => go(1), "is-main2");
const bBig = btn("Play the build", "Play the whole build", () => play(last)); bBig.className = "asm-big"; view.append(bBig);
const bCut = btn("See inside", "Cut the case open", () => { userCut = !inside; draw(); }), bHome = btn("Reset view", "Reset the view", () => { yaw = pitch = 0; zoom = 1; draw(); }), bSpeed = btn("1×", "Change the speed", () => { speed = speed === 1 ? 2 : speed === 2 ? .5 : 1; bSpeed.textContent = speed + "×"; });
const pick = el("select", "asm-btn asm-pick"); pick.setAttribute("aria-label", "Go to a step"); titles.forEach((t, i) => { const o = el("option", "", t); o.value = i; pick.append(o); });
const bar = el("input", "asm-bar"); bar.type = "range"; bar.min = 0; bar.max = last; bar.step = .05; bar.setAttribute("aria-label", "Position in the film");
const marks = el("div", "asm-marks"); D.steps.forEach((s, i) => { const m = el("i"); m.style.flexGrow = stepEnd(i) - s.t; marks.append(m); });
host.replaceChildren(el("div", "asm-stage", view, side), el("div", "asm-scrub", marks, bar), el("div", "asm-row", bPrev, bPlay, bNext, pick, el("span", "asm-gap"), bCut, bHome, bSpeed)); host.classList.add("is-live");
const calm = matchMedia("(prefers-reduced-motion: reduce)").matches;
let T = last, playing = false, until = last, speed = 1, yaw = 0, pitch = 0, zoom = 1, userCut = null, inside = false, shown = -1, lines = [], queued = false, tPrev = 0, dragging = false, home = false, lit = -2, lag = .016, sharp = 2;
const stepOf = (t) => D.beats[beatAt(t)].s;
function play(end) { if (T >= last - .05) T = 0; until = end; playing = true; tPrev = 0; draw(); }
function stop() { playing = false; draw(); }
function toStep(s) { T = D.steps[s].t; userCut = null; if (calm) { T = stepEnd(s); stop(); } else play(stepEnd(s)); }
function go(d) {
  const s = stepOf(T), fresh = T >= last - .05;
  if (d > 0) toStep(fresh ? 0 : Math.min(s + 1, D.steps.length - 1)); else toStep(fresh ? s : T > D.steps[s].t + 1.5 ? s : Math.max(0, s - 1));
}
pick.addEventListener("change", () => toStep(+pick.value)); bar.addEventListener("input", () => { T = +bar.value; playing = false; userCut = null; draw(); });
cards.forEach((c, i) => c.querySelector(".doc-meta").append(btn("Play in 3D", "Play this step in 3D", () => { host.scrollIntoView({ behavior: calm ? "auto" : "smooth", block: "start" }); toStep(i); }, "is-small")));
function words(s) {             // the written step, next to the picture
  const c = cards[s].cloneNode(true); c.querySelectorAll("figure,h3,.doc-meta").forEach((q) => q.remove()); c.querySelectorAll("[data-crew-id]").forEach((q) => { q.removeAttribute("data-crew-id"); q.removeAttribute("data-crew-label"); });
  head.textContent = titles[s]; text.replaceChildren(...c.childNodes); text.scrollTop = 0; lines = [...text.querySelectorAll("ol > li")]; shown = s; lit = -2; pick.value = s;
}
function light(li) {
  if (li === lit) return; lit = li; lines.forEach((q, i) => q.classList.toggle("is-now", i === li)); const q = lines[li]; if (!q) return;
  const a = q.getBoundingClientRect(), b = text.getBoundingClientRect(); if (a.top < b.top || a.bottom > b.bottom) text.scrollTop += a.top - b.top - 12;
}

// --- turning the model by hand
const pts = new Map(); let pinch = 0;
cv.addEventListener("pointerdown", (e) => { pts.set(e.pointerId, [e.clientX, e.clientY]); cv.setPointerCapture(e.pointerId); dragging = true; home = false; });
cv.addEventListener("pointermove", (e) => {
  const p = pts.get(e.pointerId); if (!p) return; const dx = e.clientX - p[0], dy = e.clientY - p[1]; pts.set(e.pointerId, [e.clientX, e.clientY]);
  if (pts.size === 2) { const [a, b] = [...pts.values()], d = Math.hypot(a[0] - b[0], a[1] - b[1]); if (pinch) zoom = clamp(zoom * d / pinch, .5, 6); pinch = d; } else { yaw += dx * .5; pitch = clamp(pitch + dy * .5, -120, 120); } draw();
});
for (const n of ["pointerup", "pointercancel"]) cv.addEventListener(n, (e) => { pts.delete(e.pointerId); pinch = 0; dragging = pts.size > 0; });
cv.addEventListener("wheel", (e) => { if (!e.ctrlKey && !e.metaKey && document.activeElement !== cv) return; e.preventDefault(); zoom = clamp(zoom * Math.exp(-e.deltaY * .0015), .5, 6); draw(); }, { passive: false });
cv.addEventListener("keydown", (e) => { const f = { ArrowRight: () => go(1), ArrowLeft: () => go(-1), " ": () => bPlay.click(), "+": () => { zoom = clamp(zoom * 1.2, .5, 6); draw(); }, "-": () => { zoom = clamp(zoom / 1.2, .5, 6); draw(); } }[e.key]; if (f) { e.preventDefault(); f(); } });

// --- labels: names left and right of the model, each with a line to its part
const tags = new Map();
function labels(st, bi, Vw, S, cam, W, H, poses, gone) {
  const small = W < 560, first = D.beats.findIndex((b) => b.s === st), rel = bi - first, now = new Set(), sides = { l: [], r: [], t: [], b: [] };
  D.steps[st].l.forEach(([to, title, sub, a, b], i) => {
    if (rel < a || rel > b) return; const id = st + "/" + i, pre = typeof to === "string" ? to : to[0], prev = tags.get(id), cand = []; let hold = null;
    const eye = (p) => { const e = mv(Vw, add(p, cam.f, -1)); return [W / 2 + e[0] * S[0] * W / 2, H / 2 - e[1] * S[1] * H / 2, e[2]]; };
    if (typeof to !== "string") { const m = poses[pre]; if (m) cand.push(eye(add(mv(m.R, to[1]), m.t))); }
    else for (const k in poses) if (k.startsWith(pre)) { const m = poses[k]; if (m.a < .5) continue;
      if (m.P) for (let q = Math.floor(m.P.length / 3 * .62), n = m.P.length / 3; q < n; q += 6) cand.push([...eye(add(mv(m.R, [m.P[q * 3], m.P[q * 3 + 1], m.P[q * 3 + 2]]), m.t)), k + q]); else G[k].some.forEach((v, q) => { const p = add(mv(m.R, v), m.t); if (!gone(k, p)) cand.push([...eye(p), k + q]); }); }
    const inn = cand.filter((c) => c[0] > 0 && c[0] < W && c[1] > 0 && c[1] < H); if (!inn.length) return;
    const mid = inn.reduce((s, c) => s + c[0], 0) / inn.length, sd = cam.lie ? "tb"[prev ? +(prev.sd === "b") : sides.t.length > sides.b.length ? 1 : 0] : prev ? prev.sd : mid < W / 2 - 4 ? "l" : mid > W / 2 + 4 ? "r" : sides.l.length <= sides.r.length ? "l" : "r", g = sd === "l" ? -1 : 1, score = cam.lie ? (c) => (sd === "t" ? -1 : 1) * c[1] - Math.abs(c[0] - mid) : (c) => c[2] * S[0] * W / 2 + g * c[0] * .7;
    let best = inn[0]; for (const c of inn) { if (score(c) > score(best)) best = c; if (prev && c[3] === prev.key) hold = c; } if (hold && score(hold) > score(best) - 25) best = hold;
    sides[sd].push({ id, title, sub: small ? "" : sub, x: best[0], y: best[1], key: best[3], sd, prev }); now.add(id);
  });
  for (const [id, t] of tags) if (!now.has(id)) { t.g.remove(); tags.delete(id); }
  const pack = (L, k, lo, hi, gap) => { L.sort((a, b) => a[k] - b[k]); let v = lo; for (const q of L) { q.to = Math.max(v, Math.min(q[k], hi)); v = q.to + gap; } v = hi; for (const q of L.reverse()) { q.to = Math.min(q.to, v); v = q.to - gap; } return L; };
  for (const sd of ["l", "r", "t", "b"]) {
    const flat = sd === "t" || sd === "b", L = flat ? pack(sides[sd], "x", small ? 50 : 75, W - (small ? 50 : 75), small ? 100 : 150) : pack(sides[sd], "y", 18, H - (small ? 10 : 24), small ? 20 : 36);
    for (const q of L) {
      let t = q.prev; if (!t) { const g = document.createElementNS(NS, "g"), mk = (n, c) => { const e = document.createElementNS(NS, n); e.setAttribute("class", c); g.append(e); return e; }; t = { g, ln: mk("line", "asm-l"), dt: mk("circle", "asm-d"), a: mk("text", "asm-a"), b: mk("text", "asm-b"), sd: q.sd, ax: q.x, ay: q.y, to: q.to }; t.dt.setAttribute("r", 2.6); t.a.textContent = q.title; for (const e of [t.a, t.b]) e.setAttribute("text-anchor", flat ? "middle" : q.sd === "l" ? "start" : "end"); svg.append(g); tags.set(q.id, t); }
      const s = playing || dragging ? .3 : 1; t.key = q.key; t.ax += (q.x - t.ax) * s; t.ay += (q.y - t.ay) * s; t.to += (q.to - t.to) * s; if (t.b.textContent !== q.sub) t.b.textContent = q.sub;
      const x = flat ? t.to : q.sd === "l" ? 10 : W - 10, y = flat ? (sd === "t" ? H * .2 : H * .78) : t.to; if (!t.w || t.small !== small) { t.w = t.a.getComputedTextLength(); t.small = small; } const x1 = flat ? x : q.sd === "l" ? x + t.w + 6 : x - t.w - 6, y1 = flat ? (sd === "t" ? y + (q.sub ? 20 : 6) : y - 16) : y - 4, set = (e, o) => { for (const k in o) e.setAttribute(k, typeof o[k] === "number" ? o[k].toFixed(1) : o[k]); };
      set(t.a, { x, y }); set(t.b, { x, y: y + 14 }); set(t.ln, { x1, y1, x2: t.ax, y2: t.ay }); set(t.dt, { cx: t.ax, cy: t.ay });
    }
  }
}

// --- one picture
const GREY = [.36, .39, .43], ACC = [.05, .28, .42];
function frame(ms) {
  queued = false; const dt = tPrev ? Math.min(.1, (ms - tPrev) / 1000) : 0; tPrev = ms;
  if (playing) { T = Math.min(until, T + dt * speed); if (T >= until) playing = false; }
  if (home && !dragging) { const q = Math.exp(-dt * 5); yaw *= q; pitch *= q; if (Math.abs(yaw) + Math.abs(pitch) < .2) { yaw = pitch = 0; home = false; } }
  if (playing && dt) { lag += (dt - lag) * .1; if (lag > .045) sharp = Math.min(sharp, 1); }
  const W = cv.clientWidth, H = cv.clientHeight, dpr = Math.min(devicePixelRatio || 1, sharp); if (!W || !H) return;
  if (cv.width !== Math.round(W * dpr) || cv.height !== Math.round(H * dpr)) { cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr); svg.setAttribute("viewBox", `0 0 ${W} ${H}`); }
  const bi = beatAt(T), b = D.beats[bi], st = b.s; if (st !== shown) { words(st); if (playing) { yaw = ((yaw + 180) % 360 + 360) % 360 - 180; home = true; } } light(playing || T < last - .05 ? b.li : -1);
  const c = camera(T), Vw = mm(mm(turn([1, 0, 0], pitch), rot(c.q)), turn([0, 0, 1], yaw)), half = Math.max(c.h, c.w * H / W) / zoom, S = [H / W / half, 1 / half];
  inside = userCut ?? b.cut > 0; const cut = new Set(inside ? D.cuts[b.cut || D.steps[st].cs] : []), kd = unit([Vw[2][0], Vw[2][1], 0]), pulse = .5 + .5 * Math.sin((T - b.t) * 5), dim = ease((T - D.steps[st].t) / .5);
  gl.viewport(0, 0, cv.width, cv.height); gl.clearColor(0, 0, 0, 0); gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
  gl.uniformMatrix3fv(U.V, true, Vw.flat()); gl.uniform3fv(U.F, c.f); gl.uniform2fv(U.S, S); const poses = {};
  const done = T >= last - .05 && !playing, paint = (k, m, rgb) => { const g = done ? 0 : .62 * ((busy[st].has(k) ? 0 : dim) + (st && !busy[st - 1].has(k) ? 1 - dim : 0)), h = b.hi?.includes(k) ? pulse : 0;
    gl.uniformMatrix3fv(U.R, true, m.R.flat()); gl.uniform3fv(U.T, m.t); gl.uniform3fv(U.C, rgb.map((v, i) => v + (GREY[i] * (.45 + v) - v) * g)); gl.uniform3fv(U.H, ACC.map((v) => v * h)); gl.uniform1f(U.A, m.a); gl.uniform3f(U.K, kd[0], kd[1], cut.has(k) ? 1 : 0); };
  for (const k of names) { const a = val(k, "v", T, 0); if (a > .01) { poses[k] = pos(k, T); poses[k].a = a; } }
  gl.uniform1f(U.L, 0); gl.uniform1f(U.Z, 0); gl.bindVertexArray(vt); for (const k in poses) { paint(k, poses[k], G[k].c); gl.drawArrays(gl.TRIANGLES, ...G[k].t); }
  gl.uniform1f(U.L, 1); gl.uniform1f(U.Z, .0004); gl.bindVertexArray(vl); for (const k in poses) if (poses[k].a > .5 && G[k].l[1]) { paint(k, poses[k], G[k].c); gl.drawArrays(gl.LINES, ...G[k].l); }
  gl.uniform1f(U.L, 0); gl.uniform1f(U.Z, 0); gl.bindVertexArray(vw); gl.bindBuffer(gl.ARRAY_BUFFER, bw);
  for (const k in D.wires) { const a = val(k, "v", T, 0); if (a < .01) continue; const w = D.wires[k], m = place(k, T), P = line(k, T).P, d = tube(P, w.n, w.r); m.a = a; m.P = P; poses[k] = m; paint(k, m, w.rgb); gl.bufferData(gl.ARRAY_BUFFER, d, gl.DYNAMIC_DRAW); gl.drawArrays(gl.TRIANGLES, 0, d.length / 6); }
  labels(st, bi, Vw, S, c, W, H, poses, (k, p) => cut.has(k) && p[0] * kd[0] + p[1] * kd[1] > 0);
  bar.value = T; [...marks.children].forEach((m, i) => m.classList.toggle("is-past", i < st || (i === st && T >= last - .05) || (i === st && T > D.steps[i].t)));  bPlay.textContent = playing ? "Pause" : T >= last - .05 ? "Play all" : "Play"; bPlay.setAttribute("aria-label", bPlay.textContent); bBig.hidden = !done; bCut.setAttribute("aria-pressed", inside); bHome.disabled = !(yaw || pitch || zoom !== 1); cv.setAttribute("aria-label", "3D view. " + titles[st]);
  if ((playing || home) && live) draw(); else tPrev = 0;
}
let live = true; const draw = () => { if (!queued) { queued = true; requestAnimationFrame(frame); } };
new IntersectionObserver((e) => { live = e[e.length - 1].isIntersecting; if (live) draw(); }).observe(cv); new ResizeObserver(draw).observe(cv);
cv.addEventListener("webglcontextlost", () => say("The 3D view stopped. Open the document again to restart it."));
window.asmTest = { at: (t, o = {}) => { T = t; playing = false; ({ yaw = 0, pitch = 0, userCut = null } = o); tags.forEach((q) => q.g.remove()); tags.clear(); draw(); }, D, T: () => T, playing: () => playing };
draw();
})(); } catch (e) { const p = document.querySelector("#asm3d [data-asm-note]"); if (p) p.textContent = "The 3D view could not start: " + e.message + ". The pictures below show the same steps."; console.error(e); }
