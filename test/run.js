// node test/run.js [seed ...]   checks the simulation without the 3D page
const D = require('../core.js'), hyp = Math.hypot, seeds = process.argv.slice(2).map(Number); if (!seeds.length) seeds.push(1, 2, 3);
let bad = 0; const ok = (n, c, x) => { if (!c) bad++; console.log((c ? 'ok   ' : 'FAIL ') + n + (x !== undefined ? '  ' + x : '')); };
function run(sim, T, each) {
  const m = { rr: 9, rs: 9, ds: 9, dz: 9, lag: 0, tilt: 0, bat: 1, idle: 0 }, last = sim.robots.map(() => 0);
  for (let t = 0; t < T; t += 0.1) {
    sim.step(0.1); if (each) each(t); const R = sim.robots, d = sim.drone;
    R.forEach((r, i) => { for (let j = i + 1; j < 3; j++) m.rr = Math.min(m.rr, hyp(r.x - R[j].x, r.y - R[j].y) - 2 * D.RR); for (const s of [...D.solids, ...sim.boxes]) m.rs = Math.min(m.rs, D.rectDist(r.x, r.y, s) - D.RR); m.rs = Math.min(m.rs, r.x - D.RR, r.y - D.RR, D.W - r.x - D.RR, D.H - r.y - D.RR); if (r.v > 0.05 || /load/.test(r.state)) last[i] = sim.time; m.idle = Math.max(m.idle, sim.time - last[i]); });
    if (/scan|home/.test(d.state)) { m.bat = Math.min(m.bat, d.bat); m.tilt = Math.max(m.tilt, d.tilt); m.lag = Math.max(m.lag, hyp(...d.p.map((v, i) => v - d.sp[i]))); if (d.p[2] < D.RTOP + 0.15) for (const k of D.racks) m.ds = Math.min(m.ds, D.rectDist(d.p[0], d.p[1], k) - 0.3); if (hyp(d.p[0] - D.PAD.x, d.p[1] - D.PAD.y) > 0.5) m.dz = Math.min(m.dz, d.p[2]); }
  } return m;
}
const f = v => v.toFixed(3);
for (const s of seeds) {
  let sim = new D.Sim(s); sim.startScan(); let m = run(sim, 1500); const r = sim.report();
  ok(`seed ${s} robots do not touch each other`, m.rr > 0, f(m.rr)); ok(`seed ${s} robots do not touch racks`, m.rs > 0, f(m.rs)); ok(`seed ${s} deliveries, no deadlock`, sim.stats.delivered > 40 && m.idle < 30, sim.stats.delivered + ', longest stop ' + f(m.idle) + ' s');
  ok(`seed ${s} drone clear of racks and robots`, m.ds > 0.3 && m.dz > 1.1, f(m.ds) + ' ' + f(m.dz)); ok(`seed ${s} drone reads all labels`, r.seen === 192 && r.miss.length === 5, r.seen + ' missing ' + r.miss.length); ok(`seed ${s} drone home with charge left`, m.bat > 0.05 && !/scan|home/.test(sim.drone.state), f(m.bat)); ok(`seed ${s} tilt and lag`, m.tilt < 0.5 && m.lag < 0.6, f(m.tilt) + ' ' + f(m.lag));
  // boxes dropped and removed while driving, strongest wind
  sim = new D.Sim(s + 50); sim.wind = 3; sim.startScan(); let drops = 0; m = run(sim, 1200, t => { if (Math.abs(t % 20) < 0.05) { if (sim.boxes.length > 5) sim.removeBox(sim.boxes[0]); for (let k = 0; k < 20; k++) if (!sim.dropBox(sim.rnd() * D.W, sim.rnd() * D.H)) { drops++; break; } } });
  ok(`seed ${s} ${drops} boxes: no contact`, m.rr > 0 && m.rs > 0, f(m.rr) + ' ' + f(m.rs)); ok(`seed ${s} boxes: new routes and deliveries`, sim.stats.replans > 3 && sim.stats.delivered > 20, sim.stats.replans + ' new routes, ' + sim.stats.delivered + ' delivered, longest stop ' + f(m.idle)); ok(`seed ${s} strong wind`, m.ds > 0.2 && m.tilt < 0.5 && m.bat > 0.03 && m.dz > 1, f(m.ds) + ' ' + f(m.tilt) + ' ' + f(m.bat) + ' ' + f(m.dz));
}
{ // walled in: must say so, then go on when the way opens
  const sim = new D.Sim(9); sim.step(20); const r = sim.robots[0]; let n = 0; for (let a = 0; a < 6.28; a += 0.05) if (!sim.dropBox(r.x + 2.05 * Math.cos(a), r.y + 2.05 * Math.sin(a))) n++; for (let i = 1; i < 3; i++) Object.assign(sim.robots[i], {}); sim.step(40); console.log('ring of', n, 'boxes, state:', r.state, r.msg || '-');
  const b = new D.Sim(9); b.block.fill(1); ok('no route gives null', D.plan(b.block, 3, 3, 10, 1) === null); b.remap = () => {}; b.step(15); ok('no route is reported, no freeze', b.robots.some(q => q.msg === 'No route' || q.state === 'idle')); delete b.remap; b.remap(); b.step(150); ok('goes on when the way opens', b.stats.delivered > 0, b.stats.delivered);
}
console.log(bad ? bad + ' FAILED' : 'ALL PASS'); process.exit(bad ? 1 : 0);
