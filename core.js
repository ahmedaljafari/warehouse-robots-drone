/* Warehouse simulation without any drawing: x right, y up the plan, z up, metres and seconds. */
(function (G) {
'use strict';
const W = 22.6, H = 16, C = 0.2, NX = Math.round(W / C), NY = Math.round(H / C);
const RR = 0.32, INF = 0.40, GAP = 2 * RR + 0.08, VMAX = 1.2, ACC = 1.2, DT = 0.02;
const ROWS = [2.4, 5.8, 9.2, 12.6], BLOCKS = [5, 13.8], RD = 1, RL = 6.4, BAY = 1.6, RTOP = 4.2, LEVELS = [1.3, 2.5, 3.7], FLY = 4.9;
const racks = []; ROWS.forEach((y, r) => BLOCKS.forEach((x, b) => racks.push({ x0: x, x1: x + RL, y0: y, y1: y + RD, r, b })));
const STATIONS = [3, 6.5, 10].map((y, i) => ({ i, y, x: 1.3, rect: { x0: 0, x1: 0.8, y0: y - 0.5, y1: y + 0.5 } }));
const PAD = { x: 1.2, y: 14.5, z: 0.35, rect: { x0: 0.4, x1: 2, y0: 13.7, y1: 15.3 } };
const solids = [...racks, ...STATIONS.map(s => s.rect), PAD.rect];
const clamp = (v, a, b) => v < a ? a : v > b ? b : v, wrap = a => Math.atan2(Math.sin(a), Math.cos(a)), hyp = Math.hypot;
const rng = s => () => { s |= 0; s = s + 0x6D2B79F5 | 0; let t = Math.imul(s ^ s >>> 15, 1 | s); t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t; return ((t ^ t >>> 14) >>> 0) / 4294967296; };
const rectDist = (x, y, r) => hyp(Math.max(r.x0 - x, 0, x - r.x1), Math.max(r.y0 - y, 0, y - r.y1));
const cx = i => (i + 0.5) * C, cell = (x, y) => clamp(Math.floor(x / C), 0, NX - 1) + NX * clamp(Math.floor(y / C), 0, NY - 1);

// ---- known map: fixed things are known from the start, everything else must be seen by a lidar
const FIX = new Uint8Array(NX * NY), SOFT = new Float32Array(NX * NY);
for (let j = 0; j < NY; j++) for (let i = 0; i < NX; i++) {
  const x = cx(i), y = cx(j), d = Math.min(x, y, W - x, H - y, ...solids.map(r => rectDist(x, y, r)));
  FIX[i + NX * j] = d < INF ? 1 : 0; SOFT[i + NX * j] = d < 0.6 ? 0.25 : 0;
}
const inX = x => BLOCKS.some(b => x > b && x < b + RL), aisles = [1.2, 4.6, 8, 11.4, 14.8], lanesV = [12.6, 21.4];
// extra cost for driving on the left side of an aisle
function lane(x, y, dx, dy) {
  if (inX(x)) { for (const a of aisles) if (Math.abs(y - a) < 1.2) return dx * (y - a) > 0.02 ? 0.8 : 0; }
  for (const v of lanesV) if (Math.abs(x - v) < 1.2) return -dy * (x - v) > 0.02 ? 0.8 : 0;
  return 0;
}
const N8 = [[1, 0], [-1, 0], [0, 1], [0, -1], [1, 1], [1, -1], [-1, 1], [-1, -1]];
function nearestFree(block, x, y) {
  let k = cell(x, y); if (!block[k]) return k;
  const i0 = k % NX, j0 = (k / NX) | 0; let best = -1, bd = 1e9;
  for (let dj = -4; dj <= 4; dj++) for (let di = -4; di <= 4; di++) { const i = i0 + di, j = j0 + dj; if (i < 0 || j < 0 || i >= NX || j >= NY || block[i + NX * j]) continue; const d = hyp(cx(i) - x, cx(j) - y); if (d < bd) { bd = d; best = i + NX * j; } }
  return bd <= 0.65 ? best : -1;
}
function clear(block, a, b) {
  const d = hyp(b[0] - a[0], b[1] - a[1]), n = Math.ceil(d / 0.05); for (let i = 0; i <= n; i++) { const u = n ? i / n : 0; if (block[cell(a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u)]) return false; } return true;
}
function segCost(a, b) {
  const d = hyp(b[0] - a[0], b[1] - a[1]); if (!d) return 0; const n = Math.ceil(d / 0.1), ux = (b[0] - a[0]) / d, uy = (b[1] - a[1]) / d; let c = 0;
  for (let i = 0; i < n; i++) { const u = (i + 0.5) / n, x = a[0] + (b[0] - a[0]) * u, y = a[1] + (b[1] - a[1]) * u; c += 1 + SOFT[cell(x, y)] + lane(x, y, ux, uy); } return c * d / n;
}
// A* on the grid, then straight lines wherever they are clear and not more expensive
function plan(block, x, y, gx, gy) {
  const s = nearestFree(block, x, y), g = cell(gx, gy); if (s < 0 || block[g]) return null;
  const cost = new Float64Array(NX * NY).fill(Infinity), from = new Int32Array(NX * NY).fill(-1), shut = new Uint8Array(NX * NY), heap = [];
  const push = (k, f) => { let i = heap.length; heap.push([k, f]); while (i) { const p = (i - 1) >> 1; if (heap[p][1] <= f) break; heap[i] = heap[p]; i = p; } heap[i] = [k, f]; };
  const pop = () => { const top = heap[0], l = heap.pop(); if (heap.length) { let i = 0; for (;;) { let c = 2 * i + 1; if (c >= heap.length) break; if (c + 1 < heap.length && heap[c + 1][1] < heap[c][1]) c++; if (heap[c][1] >= l[1]) break; heap[i] = heap[c]; i = c; } heap[i] = l; } return top[0]; };
  const gi = g % NX, gj = (g / NX) | 0; cost[s] = 0; push(s, 0);
  while (heap.length) {
    const k = pop(); if (shut[k]) continue; shut[k] = 1; if (k === g) break; const i = k % NX, j = (k / NX) | 0;
    for (const [di, dj] of N8) {
      const a = i + di, b = j + dj; if (a < 0 || b < 0 || a >= NX || b >= NY) continue; const q = a + NX * b; if (block[q] || shut[q]) continue;
      if (di && dj && (block[a + NX * j] || block[i + NX * b])) continue; const l = di && dj ? Math.SQRT2 : 1, c = cost[k] + C * l * (1 + SOFT[q] + lane(cx(a), cx(b), di / l, dj / l));
      if (c < cost[q]) { cost[q] = c; from[q] = k; push(q, c + C * hyp(gi - a, gj - b)); }
    }
  }
  if (cost[g] === Infinity) return null;
  const raw = []; for (let k = g; k >= 0; k = from[k]) raw.push([cx(k % NX), cx((k / NX) | 0)]); raw.reverse(); raw[raw.length - 1] = [gx, gy];
  const out = [[x, y]], own = !block[cell(x, y)]; let i = 0; if (own) raw[0] = [x, y]; else out.push(raw[0]);
  const cum = [0]; for (let j = 1; j < raw.length; j++) cum.push(cum[j - 1] + segCost(raw[j - 1], raw[j]));
  while (i < raw.length - 1) { let best = i + 1, miss = 0; for (let j = i + 2; j < raw.length && miss < 10; j++) { if (clear(block, raw[i], raw[j]) && segCost(raw[i], raw[j]) <= cum[j] - cum[i] + 0.03) { best = j; miss = 0; } else miss++; } out.push(raw[best]); i = best; }
  return out;
}
class Path {
  constructor(p) { this.p = p.filter((a, i) => !i || hyp(a[0] - p[i - 1][0], a[1] - p[i - 1][1]) > 1e-6); this.c = [0]; for (let i = 1; i < this.p.length; i++) this.c.push(this.c[i - 1] + hyp(this.p[i][0] - this.p[i - 1][0], this.p[i][1] - this.p[i - 1][1])); this.len = this.c[this.c.length - 1]; }
  at(s) {
    const p = this.p, n = p.length; if (n < 2) return p[0].slice(); let i = 1; while (i < n - 1 && this.c[i] < s) i++;
    const u = (s - this.c[i - 1]) / (this.c[i] - this.c[i - 1]); return [p[i - 1][0] + (p[i][0] - p[i - 1][0]) * u, p[i - 1][1] + (p[i][1] - p[i - 1][1]) * u];
  }
}
function rayRect(x, y, dx, dy, r) {
  let a = 0, b = Infinity; for (const [o, d, l, h] of [[x, dx, r.x0, r.x1], [y, dy, r.y0, r.y1]]) { if (Math.abs(d) < 1e-9) { if (o < l || o > h) return Infinity; continue; } let t = (l - o) / d, u = (h - o) / d; if (t > u) [t, u] = [u, t]; a = Math.max(a, t); b = Math.min(b, u); }
  return a <= b ? a : Infinity;
}

// ---- mobile robot: two driven wheels, round body
const BEAMS = 72, RANGE = 5;
class Robot {
  constructor(id, x, y) { Object.assign(this, { id, x, y, th: 0, v: 0, w: 0, wl: 0, wr: 0, path: null, s: 0, limit: Infinity, commit: [[x, y]], state: 'idle', job: null, load: false, t: 0, wait: 0, stuck: 0, scan: new Float32Array(BEAMS).fill(RANGE), done: 0, dist: 0, msg: '', after: null, need: false }); }
  get stopLen() { return this.v * this.v / (2 * ACC); }
}

// ---- drone: rigid body, four rotors, position and attitude control
const D = { m: 1.2, J: [0.012, 0.012, 0.022], arm: 0.13, c: 0.016, tmax: 7, lag: 0.03, drag: 0.35, tilt: 0.42 }, SPIN = [1, -1, 1, -1], MX = [1, -1, -1, 1], MY = [1, 1, -1, -1], HOVER = D.m * 9.81 / 4;
class Drone {
  constructor() { Object.assign(this, { p: [PAD.x, PAD.y, PAD.z], v: [0, 0, 0], q: [1, 0, 0, 0], w: [0, 0, 0], T: [0, 0, 0, 0], I: [0, 0, 0], sp: [PAD.x, PAD.y, PAD.z], sv: [0, 0, 0], yaw: 0, state: 'ready', leg: null, legs: [], bat: 1, t: 0, next: 0, vs: 0, tiltMax: 0 }); }
  R() { const [w, x, y, z] = this.q; return [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y), 2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x), 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]; }
  get heading() { const R = this.R(); return Math.atan2(R[3], R[0]); }
  get tilt() { return Math.acos(clamp(this.R()[8], -1, 1)); }
  fly(dt, wind) {
    const R = this.R(), a = [0, 0, 0], ev = [0, 0, 0];
    for (let i = 0; i < 3; i++) { ev[i] = clamp(2 * (this.sp[i] - this.p[i]), -2, 2) + this.sv[i] - this.v[i]; this.I[i] = clamp(this.I[i] + ev[i] * dt * 1.2, -2.5, 2.5); a[i] = clamp(4 * ev[i], -5, 5) + this.I[i]; }
    a[2] += 9.81; if (a[2] < 3) a[2] = 3; const h = hyp(a[0], a[1]), lim = Math.tan(D.tilt) * a[2]; if (h > lim) { a[0] *= lim / h; a[1] *= lim / h; }
    const n = hyp(...a), b3 = a.map(v => v / n), cyaw = Math.cos(this.yaw), syaw = Math.sin(this.yaw);
    let b2 = [b3[1] * 0 - b3[2] * syaw, b3[2] * cyaw - b3[0] * 0, b3[0] * syaw - b3[1] * cyaw]; const l = hyp(...b2); b2 = b2.map(v => v / l);
    const b1 = [b2[1] * b3[2] - b2[2] * b3[1], b2[2] * b3[0] - b2[0] * b3[2], b2[0] * b3[1] - b2[1] * b3[0]], Rd = [b1[0], b2[0], b3[0], b1[1], b2[1], b3[1], b1[2], b2[2], b3[2]];
    const M = (A, B, i, j) => A[i] * B[j] + A[3 + i] * B[3 + j] + A[6 + i] * B[6 + j], e = [(M(Rd, R, 2, 1) - M(R, Rd, 2, 1)) / 2, (M(Rd, R, 0, 2) - M(R, Rd, 0, 2)) / 2, (M(Rd, R, 1, 0) - M(R, Rd, 1, 0)) / 2];
    const T = D.m * (a[0] * R[2] + a[1] * R[5] + a[2] * R[8]), wn = [13, 13, 5], tq = e.map((x, i) => D.J[i] * (-wn[i] * wn[i] * x - 1.8 * wn[i] * this.w[i]));
    let sum = 0; const tau = [0, 0, 0];
    for (let i = 0; i < 4; i++) { const c = clamp(T / 4 + MY[i] * tq[0] / (4 * D.arm) - MX[i] * tq[1] / (4 * D.arm) + SPIN[i] * clamp(tq[2], -0.06, 0.06) / (4 * D.c), 0.2, D.tmax); this.T[i] += (c - this.T[i]) * Math.min(1, dt / D.lag); sum += this.T[i]; tau[0] += MY[i] * D.arm * this.T[i]; tau[1] -= MX[i] * D.arm * this.T[i]; tau[2] += SPIN[i] * D.c * this.T[i]; }
    for (let i = 0; i < 3; i++) { this.v[i] += dt * (R[i * 3 + 2] * sum / D.m - (i === 2 ? 9.81 : 0) - D.drag * (this.v[i] - wind[i]) / D.m); this.p[i] += dt * this.v[i]; }
    const w = this.w, J = D.J; const dw = [(tau[0] - (J[2] - J[1]) * w[1] * w[2]) / J[0], (tau[1] - (J[0] - J[2]) * w[2] * w[0]) / J[1], (tau[2] - (J[1] - J[0]) * w[0] * w[1]) / J[2]]; for (let i = 0; i < 3; i++) w[i] += dw[i] * dt;
    const [q0, q1, q2, q3] = this.q, k = dt / 2; const q = [q0 - k * (q1 * w[0] + q2 * w[1] + q3 * w[2]), q1 + k * (q0 * w[0] + q2 * w[2] - q3 * w[1]), q2 + k * (q0 * w[1] - q1 * w[2] + q3 * w[0]), q3 + k * (q0 * w[2] + q1 * w[1] - q2 * w[0])], m = hyp(...q); this.q = q.map(v => v / m);
    let pw = 0; for (const t of this.T) pw += Math.pow(t, 1.5); this.bat -= dt * pw / (4 * Math.pow(HOVER, 1.5) * 260); this.tiltMax = Math.max(this.tiltMax, this.tilt);
  }
}

class Sim {
  constructor(seed) {
    this.seed = seed || 1; this.rnd = rng(this.seed * 7919); this.time = 0; this.n = 0; this.log = []; this.wind = 0; this.gust = [0, 0, 0]; this.air = [0, 0, 0]; this.on = () => {};
    this.boxes = []; this.score = new Int8Array(NX * NY); this.found = new Set(); this.dyn = new Uint8Array(NX * NY); this.block = FIX.slice(); this.ver = 0; this.stats = { delivered: 0, replans: 0, scans: 0, near: Infinity };
    this.robots = STATIONS.map((s, i) => new Robot(i, 3.4, s.y)); this.drone = new Drone();
    this.bays = []; for (const k of racks) for (const f of [-1, 1]) for (let b = 0; b < RL / BAY; b++) LEVELS.forEach((z, l) => { this.bays.push({ i: this.bays.length, r: k.r, b: k.b, f, n: b, l, x: k.x0 + BAY * (b + 0.5), y: f < 0 ? k.y0 : k.y1, z, box: true, book: true, seen: null, name: `${'ABCD'[k.r]}${k.b * 4 + b + 1}-${l + 1}${f < 0 ? 'S' : 'N'}` }); });
    for (let k = 0; k < 5;) { const b = this.bays[(this.rnd() * this.bays.length) | 0]; if (b.box && b.l) { b.box = false; k++; } }
    this.route = this.mission();
  }
  say(t) { this.log.push({ t: this.time, text: t }); if (this.log.length > 60) this.log.shift(); this.on(t); }
  // ---- map
  remap() {
    this.dyn.fill(0); for (const k of this.found) { const i0 = k % NX, j0 = (k / NX) | 0; for (let dj = -3; dj <= 3; dj++) for (let di = -3; di <= 3; di++) { const i = i0 + di, j = j0 + dj; if (i < 0 || j < 0 || i >= NX || j >= NY) continue; if (hyp(di, dj) * C <= INF + 0.06) this.dyn[i + NX * j] = 1; } }
    for (let i = 0; i < FIX.length; i++) this.block[i] = FIX[i] | this.dyn[i]; this.ver++;
  }
  dropBox(x, y) {
    const r = { x0: x - 0.3, x1: x + 0.3, y0: y - 0.3, y1: y + 0.3, x, y }; if (x < 0.5 || y < 0.5 || x > W - 0.5 || y > H - 0.5 || solids.some(s => rectDist(x, y, s) < 0.45) || this.boxes.some(b => hyp(b.x - x, b.y - y) < 0.7)) return 'There is no room there';
    if (this.robots.some(q => hyp(q.x - x, q.y - y) < 1.8)) return 'Too close to a robot'; this.boxes.push(r); this.say('Box dropped on the floor'); return null;
  }
  removeBox(b) { this.boxes = this.boxes.filter(k => k !== b); this.say('Box removed'); }
  lidar(r) {
    let change = false; const others = this.robots.filter(o => o !== r);
    for (let k = 0; k < BEAMS; k++) {
      const a = r.th + k * 2 * Math.PI / BEAMS, dx = Math.cos(a), dy = Math.sin(a); let d = Math.min(RANGE, dx > 0 ? (W - r.x) / dx : dx < 0 ? -r.x / dx : 99, dy > 0 ? (H - r.y) / dy : dy < 0 ? -r.y / dy : 99), hit = d < RANGE ? 1 : 0;
      for (const s of solids) { const t = rayRect(r.x, r.y, dx, dy, s); if (t < d) { d = t; hit = 1; } }
      for (const s of this.boxes) { const t = rayRect(r.x, r.y, dx, dy, s); if (t < d) { d = t; hit = 2; } }
      for (const o of others) { const ex = o.x - r.x, ey = o.y - r.y, b = ex * dx + ey * dy, q = b * b - ex * ex - ey * ey + RR * RR; if (b > 0 && q > 0 && b - Math.sqrt(q) < d) { d = b - Math.sqrt(q); hit = 3; } }
      r.scan[k] = d;
      for (let t = 0.3; t < d - 0.3; t += 0.1) { const c = cell(r.x + dx * t, r.y + dy * t); if (this.score[c] > 0 && --this.score[c] < 2 && this.found.delete(c)) change = true; }
      // a hit that the known map and the other robots' reported positions do not explain is an obstacle
      if (hit && d < RANGE) { const x = r.x + dx * (d + 0.03), y = r.y + dy * (d + 0.03); if (x > 0.05 && y > 0.05 && x < W - 0.05 && y < H - 0.05 && !solids.some(s => rectDist(x, y, s) < 0.05) && !others.some(o => hyp(o.x - x, o.y - y) < RR + 0.1)) { const c = cell(x, y); this.score[c] = Math.min(6, this.score[c] + 3); if (!this.found.has(c)) { if (!this.found.size) this.say(`Robot ${r.id + 1} lidar sees something new`); this.found.add(c); change = true; } } }
    }
    if (change) this.remap();
  }
  // ---- robots
  newJob(r) {
    const taken = this.robots.filter(o => o !== r && o.job); let free = this.bays.filter(b => b.l === 0 && b.box && !taken.some(o => hyp(o.job.px - b.x, o.job.py - (b.y + b.f * 0.55)) < 1.5) && !this.block[cell(b.x, b.y + b.f * 0.55)] && b !== r.skip);
    if (!free.length) { for (const b of this.bays) if (b.l === 0) b.box = b.book = true; this.say('Lower shelves filled again'); return; }
    const b = free[(this.rnd() * free.length) | 0]; r.job = { bay: b, px: b.x, py: b.y + b.f * 0.55, st: null }; r.goal = [r.job.px, r.job.py, b.f < 0 ? Math.PI / 2 : -Math.PI / 2]; r.state = 'toShelf'; r.need = true;
  }
  toStation(r) { const used = this.robots.filter(o => o !== r && o.job && o.job.st).map(o => o.job.st), open = STATIONS.filter(s => !used.includes(s) && s !== r.skipS), s = open.sort((a, b) => Math.abs(a.y - r.y) - Math.abs(b.y - r.y))[0] || STATIONS.find(s => !used.includes(s)); r.job.st = s; r.goal = [s.x, s.y, Math.PI]; r.state = 'toStation'; r.need = true; }
  route1(r, avoid) {
    let b = this.block; if (avoid) { b = b.slice(); for (const o of this.robots) if (o !== r) for (const c of o.commit) { const i0 = (c[0] / C) | 0, j0 = (c[1] / C) | 0; for (let dj = -5; dj <= 5; dj++) for (let di = -5; di <= 5; di++) { const i = i0 + di, j = j0 + dj; if (i >= 0 && j >= 0 && i < NX && j < NY && hyp(cx(i) - c[0], cx(j) - c[1]) < GAP + 0.08) b[i + NX * j] = 1; } } }
    const g = r.away || r.goal, p = plan(b, r.x, r.y, g[0], g[1]); if (!p) return false; r.path = new Path(p); r.s = 0; r.limit = Infinity; r.ver = this.ver; r.need = false; r.wait = 0; return true;
  }
  pathBlocked(r) { for (let s = r.s + 0.1; s < r.path.len; s += 0.1) { const p = r.path.at(s); if (this.dyn[cell(p[0], p[1])]) return true; } return false; }
  robot(r, dt) {
    if (r.state === 'idle') { this.newJob(r); return; }
    if (r.state === 'load' || r.state === 'unload') {
      r.t -= dt; if (r.t > 0) return;
      if (r.state === 'load') { r.load = true; r.job.bay.box = r.job.bay.book = false; this.say(`Robot ${r.id + 1} took ${r.job.bay.name}`); this.toStation(r); }
      else { r.load = false; r.done++; this.stats.delivered++; this.say(`Robot ${r.id + 1} delivered ${r.job.bay.name}`); r.job = null; r.skip = null; r.skipS = null; r.state = 'idle'; }
      return;
    }
    if (r.path && !r.need && r.ver !== this.ver) { r.ver = this.ver; if (this.pathBlocked(r)) { r.need = true; this.stats.replans++; this.say(`Robot ${r.id + 1} way blocked, planning a new one`); } }
    if (r.need) {
      if (r.path && r.v > 0.02) { if (r.limit === Infinity) r.limit = r.s + r.stopLen + 0.06; }
      else {
        r.v = 0; r.stuck += dt; if (r.stuck < 0.1 || (r.msg === 'No route' && r.stuck < 1.5)) { r.commit = [[r.x, r.y]]; return this.turn(r, null, dt); }
        r.stuck = 0; if (!this.route1(r, false)) {
          r.path = null; r.commit = [[r.x, r.y]]; if (r.msg !== 'No route') { r.msg = 'No route'; r.fail = 0; this.say(`Robot ${r.id + 1} has no route, waiting`); }
          if (++r.fail > 4) { if (r.away) r.away = null; else if (r.state === 'toShelf') { r.skip = r.job.bay; r.job = null; r.state = 'idle'; r.msg = ''; } else { r.skipS = r.job.st; r.job.st = null; this.toStation(r); } r.fail = 0; }
          return this.turn(r, null, dt);
        }
        r.msg = '';
      }
    }
    if (!r.path) return this.turn(r, null, dt);
    // progress: nearest path point just ahead
    { let bs = r.s, bd = 1e9; for (let s = r.s; s <= Math.min(r.path.len, r.s + 0.25); s += 0.01) { const p = r.path.at(s), d = hyp(p[0] - r.x, p[1] - r.y); if (d < bd) { bd = d; bs = s; } } r.s = bs; const e = r.path.at(r.path.len); if (r.path.len - r.s < 0.05 && hyp(e[0] - r.x, e[1] - r.y) < 0.08) r.s = r.path.len; }
    const rem = r.path.len - r.s;
    if (rem < 0.03) {
      r.v = 0; r.commit = [[r.x, r.y]]; if (r.away) { r.away = null; r.need = true; r.path = null; return; }
      if (this.turn(r, r.goal[2], dt)) { r.path = null; r.wait = 0; if (r.state === 'toShelf') { r.state = 'load'; r.t = 2; } else { r.state = 'unload'; r.t = 1.5; } } return;
    }
    // claim floor ahead: no point of it may come near what another robot has claimed
    const want = Math.min(rem, r.stopLen + 0.7, r.limit - r.s); let free = 0; const c = [[r.x, r.y]];
    for (let s = 0.1; s < want + 0.1; s += 0.1) { const q = Math.min(s, want), p = r.path.at(r.s + q); let ok = true; for (const o of this.robots) if (o !== r) for (const k of o.commit) if (hyp(k[0] - p[0], k[1] - p[1]) < GAP) { const now = hyp(k[0] - r.x, k[1] - r.y); if (now >= GAP || hyp(k[0] - p[0], k[1] - p[1]) < now - 0.001) ok = false; } if (!ok) break; free = q; c.push(p); }
    r.commit = c; const la = r.s + 0.28, p = r.path.at(la), th = Math.atan2(p[1] - r.y, p[0] - r.x), e = wrap(th - r.th);
    const vt = Math.abs(e) > 0.6 ? 0 : Math.min(VMAX * (r.load ? 0.8 : 1), Math.sqrt(2 * ACC * 0.9 * Math.max(0, free - 0.01))) * Math.max(0, Math.cos(e) * (1 - Math.min(0.8, Math.abs(e))));
    this.turn(r, th, dt); r.v += clamp((free < 0.02 ? 0 : vt) - r.v, -ACC * 1.3 * dt, ACC * dt); r.v = Math.max(0, r.v);
    if (free < 0.15 && rem > 0.2 && r.limit === Infinity) {
      r.wait += dt; r.msg = 'Giving way';
      if (r.wait > 1 + 0.7 * r.id && r.v < 0.02) { if (this.route1(r, true)) { r.long = (r.long || 0) + 1; } else { r.wait = 0.1; r.long = (r.long || 0) + 1; } if (r.long > 6) { r.long = 0; for (let k = 0; k < 30; k++) { const a = this.rnd() * 6.283, d = 1.2 + this.rnd() * 3, x = r.x + d * Math.cos(a), y = r.y + d * Math.sin(a); if (x > 0.5 && y > 0.5 && x < W - 0.5 && y < H - 0.5 && !this.block[cell(x, y)]) { const keep = r.away; r.away = [x, y]; if (this.route1(r, true)) break; r.away = keep; } } } }
    } else if (r.v > 0.3) { r.wait = 0; r.long = 0; if (r.msg === 'Giving way') r.msg = ''; }
    const nx = r.x + Math.cos(r.th) * r.v * dt, ny = r.y + Math.sin(r.th) * r.v * dt; r.dist += r.v * dt; r.x = nx; r.y = ny;
  }
  turn(r, th, dt) { const e = th === null ? 0 : wrap(th - r.th), t = clamp(4 * e, -2.4, 2.4); r.w += clamp(t - r.w, -9 * dt, 9 * dt); r.th = wrap(r.th + r.w * dt); return Math.abs(e) < 0.03 && Math.abs(r.w) < 0.15; }
  // ---- drone
  mission() {
    const L = []; let k = 0; aisles.forEach((y, a) => {
      const faces = []; if (a > 0) faces.push([-Math.PI / 2]); if (a < 4) faces.push([Math.PI / 2]); let up = false;
      for (const [yaw] of faces) { const z = up ? LEVELS : [...LEVELS].reverse(); for (const h of z) { const f = k++ % 2 === 0, x0 = BLOCKS[0] + 0.3, x1 = BLOCKS[1] + RL - 0.3; L.push({ y, z: h, a: f ? x0 : x1, b: f ? x1 : x0, yaw }); } up = !up; }
    }); return L;
  }
  startScan() { const d = this.drone; if (d.state !== 'ready') return; if (d.next >= this.route.length) { d.next = 0; } if (d.next === 0) for (const b of this.bays) b.seen = null; this.launch(); }
  launch() { const d = this.drone, m = this.route[d.next], x = d.resume != null ? d.resume : m.a; d.state = 'scan'; d.t = 0; d.sp = d.p.slice(); d.I = [0, 0, 0]; d.vs = 0; d.legs = [{ p: [PAD.x, PAD.y, FLY] }, { p: [x, m.y, FLY], yaw: m.yaw, v: 2 }, { p: [x, m.y, m.z], yaw: m.yaw }, { p: [m.b, m.y, m.z], yaw: m.yaw, v: 1.3, end: 1 }]; d.leg = null; d.resume = null; this.say('Drone takes off'); }
  home() { const d = this.drone; if (d.state !== 'scan') return; d.state = 'home'; d.leg = null; const s = d.sp; d.sv = [0, 0, 0]; d.vs = 0; d.legs = [{ p: [s[0], s[1], FLY] }, { p: [PAD.x, PAD.y, FLY], v: 2 }, { p: [PAD.x, PAD.y, 1], yaw: 0 }, { p: [PAD.x, PAD.y, PAD.z], v: 0.4 }]; }
  droneStep(dt) {
    const d = this.drone, a = 1.2; if (d.state === 'ready') { d.T.fill(0); return; }
    if (d.state === 'battery') { d.bat = Math.min(1, d.bat + dt / 15); if (d.bat >= 1) { d.state = 'ready'; this.say('Drone battery full'); if (d.auto) this.launch(); } return; }
    if (d.state === 'scan') { const far = hyp(d.p[0] - PAD.x, d.p[1] - PAD.y), t = far / 1.6 + (FLY - d.p[2]) / 0.8 + 10; if (d.bat < t * 1.15 / 260 + 0.1) { this.say('Drone battery low, going back'); d.auto = true; const on = d.leg && d.leg.end; d.resume = on ? clamp(d.sp[0] - Math.sign(this.route[d.next].b - this.route[d.next].a) * 0.6, BLOCKS[0] + 0.3, BLOCKS[1] + RL - 0.3) : null; this.home(); } }
    if (!d.leg) {
      d.leg = d.legs.shift(); if (!d.leg) {
        if (d.state === 'home') { d.p = [PAD.x, PAD.y, PAD.z]; d.v = [0, 0, 0]; d.w = [0, 0, 0]; d.q = [1, 0, 0, 0]; d.yaw = 0; d.T.fill(0); d.state = 'battery'; d.low = Math.min(d.low == null ? 1 : d.low, d.bat); this.say('Drone landed'); return; }
        const last = this.route[d.next++], m = this.route[d.next]; if (!m) { d.auto = false; const r = this.report(); this.say(`Stock check finished: ${r.seen} labels, ${r.miss.length} boxes missing`); this.home(); return; }
        d.legs = last.y === m.y ? [{ p: [last.b, m.y, m.z], yaw: m.yaw }] : [{ p: [last.b, last.y, FLY] }, { p: [last.b, m.y, FLY], yaw: m.yaw }, { p: [last.b, m.y, m.z], yaw: m.yaw }]; d.legs.push({ p: [m.a, m.y, m.z], yaw: m.yaw }, { p: [m.b, m.y, m.z], yaw: m.yaw, v: 1.3, end: 1 }); d.leg = d.legs.shift();
      }
      d.vs = 0;
    }
    const g = d.leg.p, e = g.map((v, i) => v - d.sp[i]), l = hyp(...e), lag = hyp(d.p[0] - d.sp[0], d.p[1] - d.sp[1], d.p[2] - d.sp[2]);
    if (d.leg.yaw != null) d.yaw = wrap(d.yaw + clamp(wrap(d.leg.yaw - d.yaw), -1.5 * dt, 1.5 * dt)); const yawOk = d.leg.yaw == null || Math.abs(wrap(d.leg.yaw - d.yaw)) < 0.02;
    if (l < 0.012) { d.sp = g.slice(); d.sv = [0, 0, 0]; if (yawOk && lag < 0.12) d.leg = null; }
    else { d.vs = Math.min(d.vs + a * dt, (d.leg.v || 1.2) * (lag > 0.5 ? 0.2 : 1), Math.sqrt(2 * a * l) + 0.02); const k = Math.min(1, d.vs * dt / l); for (let i = 0; i < 3; i++) { d.sp[i] += e[i] * k; d.sv[i] = e[i] / l * d.vs; } }
    for (let i = 0; i < 5; i++) d.fly(dt / 5, this.air);
  }
  scanLabels() {
    const d = this.drone; if (d.state !== 'scan') return; const R = d.R(), f = [R[0], R[3], R[6]];
    for (const b of this.bays) {
      if (b.seen) continue; const e = [b.x - d.p[0], b.y - d.p[1], b.z - d.p[2]], l = hyp(...e); if (l > 1.9 || (d.p[1] - b.y) * b.f <= 0) continue;
      if ((e[0] * f[0] + e[1] * f[1] + e[2] * f[2]) / l < 0.9 || -e[1] * b.f / l < 0.85) continue; if (racks.some(k => rayRect(d.p[0], d.p[1], e[0], e[1], k) < 0.98)) continue;
      b.seen = b.box === b.book ? (b.box ? 'box' : 'empty') : 'missing'; b.at = this.time; this.stats.scans++; if (b.seen === 'missing') this.say(`Drone: box missing at ${b.name}`);
    }
  }
  report() { const s = this.bays.filter(b => b.seen); return { seen: s.length, all: this.bays.length, miss: s.filter(b => b.seen === 'missing').map(b => b.name) }; }
  step(t) {
    for (let k = Math.round(t / DT); k > 0; k--) {
      this.n++; this.time += DT; if (this.n % 5 === 0) this.lidar(this.robots[(this.n / 5) % 3 | 0]);
      for (const r of this.robots) this.robot(r, DT);
      for (let i = 0; i < 3; i++) { this.gust[i] += (-this.gust[i] * DT / 1.5) + (this.rnd() - 0.5) * 0.5 * Math.sqrt(DT); this.air[i] = this.wind * ([0.7, 0.5, 0][i] + this.gust[i] * (i === 2 ? 0.5 : 2)); }
      this.droneStep(DT); if (this.n % 5 === 0) this.scanLabels();
    }
  }
}
G.Depot = { Sim, W, H, C, NX, NY, RR, racks, STATIONS, PAD, LEVELS, BAY, RL, RD, RTOP, FLY, BEAMS, RANGE, VMAX, HOVER, MX, MY, solids, rectDist, D, plan, cell };
if (typeof module !== 'undefined') module.exports = G.Depot;
})(typeof window !== 'undefined' ? window : globalThis);
