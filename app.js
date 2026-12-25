(function () {
'use strict';
const $ = i => document.getElementById(i), note = $('note'), D = window.Depot; let moved = false, V, sim, view = 'all', who = 0, speed = 1, run = true, acc = 0, noteT = 0;
if (!window.THREE || !THREE.OrbitControls) { note.textContent = 'The 3D library did not load. Check the internet connection and reload.'; return; }
try { V = buildScene($('gl'), D); } catch (e) { note.textContent = 'This browser cannot show 3D (WebGL is off).'; console.error(e); return; }
const orbit = new THREE.OrbitControls(V.cam, $('gl')); Object.assign(orbit, { enableDamping: true, maxPolarAngle: 1.5, minDistance: 0.8, maxDistance: 45 });
orbit.addEventListener('start', () => { moved = true; });
const at = (x, y, z) => new THREE.Vector3(x, z, -y), say = t => { note.textContent = t; note.hidden = false; noteT = performance.now(); };
const focus = () => view === 'robot' ? at(sim.robots[who].x, sim.robots[who].y, 0.3) : at(...sim.drone.p), last = new THREE.Vector3();
function look(v) {
  if (v === 'robot' && view === 'robot') who = (who + 1) % 3; view = v; document.querySelectorAll('[data-v]').forEach(b => { b.setAttribute('aria-pressed', b.dataset.v === v); if (b.dataset.v === 'robot') b.textContent = 'Robot ' + (who + 1); });
  orbit.enabled = v !== 'cam'; moved = false; if (v === 'cam') return; const tall = V.cam.aspect < 1;
  if (v === 'all') { const c = tall ? at(10.6, 7.4, 0) : at(11, 6.3, 0), dir = (tall ? at(-0.75, -0.42, 1) : at(-0.2, -0.95, 0.9)).normalize(), p = new THREE.Vector3(); orbit.target.copy(c); for (let k = 8; k < 44; k += 0.4) { V.cam.position.copy(c).addScaledVector(dir, k); V.cam.lookAt(c); V.cam.updateMatrixWorld(); let ok = true; for (const x of [0, D.W]) for (const y of [0, D.H]) for (const z of [0, 3]) { p.copy(at(x, y, z)).project(V.cam); if (Math.abs(p.x) > 0.96 || p.y > 0.92 || p.y < -0.84) ok = false; } if (ok) break; } }
  else { const f = focus(); orbit.target.copy(f); last.copy(f); V.cam.position.copy(f).add(v === 'robot' ? at(-1.7, -0.45, 2.7) : at(-1.5, -0.35, 0.9)); } orbit.update();
}
function fresh() { const w = +$('wind').value; sim = new D.Sim((Math.random() * 1e6) | 0); sim.wind = w; sim.on = () => { logs = true; }; sim.startScan(); acc = 0; logs = true; if (view !== 'all') look(view === 'robot' ? 'drone' : view); }
let logs = true; const clock = t => `${Math.floor(t / 60)}:${String(Math.floor(t % 60)).padStart(2, '0')}`;
const doing = r => r.msg || ({ toShelf: r.job && 'To shelf ' + r.job.bay.name, load: 'Loading', toStation: r.job && r.job.st && 'To station ' + (r.job.st.i + 1), unload: 'Unloading' })[r.state] || 'Next job', rows = (el, a) => { while (el.rows.length < a.length) { const r = el.insertRow(); r.insertCell(); r.insertCell(); r.insertCell(); } a.forEach((x, i) => x.forEach((t, j) => { const c = el.rows[i].cells[j]; if (c.textContent !== t) c.textContent = t; })); };
function panel() {
  rows($('bots'), sim.robots.map((r, i) => ['Robot ' + (i + 1), doing(r), `${r.v.toFixed(1)} m/s, ${r.done} done`]));
  const d = sim.drone, rep = sim.report(); rows($('fly'), [['Doing', '', { ready: 'On the pad', scan: 'Reading shelf labels', home: 'Flying back', battery: 'Changing battery' }[d.state]], ['Height', '', d.p[2].toFixed(1) + ' m'], ['Tilt', '', (d.tilt * 57.3).toFixed(1) + '°'], ['Battery', '', Math.round(d.bat * 100) + '%'], ['Labels', '', `${rep.seen} of ${rep.all}, ${rep.miss.length} missing`]]);
  const b = $('scan'); b.textContent = d.state === 'scan' ? 'Return to pad' : d.next && d.next < sim.route.length ? 'Go on with stock check' : 'Start stock check'; b.disabled = !(d.state === 'scan' || d.state === 'ready');
  const g = $('stock').getContext('2d'); g.clearRect(0, 0, 616, 372); g.font = '600 24px Archivo, sans-serif'; g.textBaseline = 'middle'; const X = i => 66 + i * 68 + (i > 3 ? 10 : 0); 'ABCD'.split('').forEach((n, r) => [1, -1].forEach((f, k) => { g.fillStyle = '#16243a'; g.fillText(n + ' ' + (f > 0 ? 'N' : 'S'), 4, 12 + (3 - r) * 93 + k * 45 + 12); })); for (const k of sim.bays) { g.fillStyle = { box: '#2f8f5b', empty: '#9aa5b1', missing: '#d3382c' }[k.seen] || '#e3e7ea'; g.fillRect(X(k.b * 4 + k.n), (3 - k.r) * 93 + (k.f > 0 ? 0 : 45) + 4 + (2 - k.l) * 12, 63, 10); }
  if (logs) { logs = false; const ul = $('log'); ul.replaceChildren(...sim.log.slice(-7).reverse().map(l => { const li = document.createElement('li'), t = document.createElement('time'); t.textContent = clock(l.t); li.append(t, l.text); return li; })); }
}
const step = s => { sim.step(s); V.update(sim, s, view === 'cam'); panel(); };
let t0 = performance.now(), lastPanel = 0, slow = 0; function frame(now) {
  requestAnimationFrame(frame); const dt = Math.min(0.1, (now - t0) / 1000); t0 = now;
  if (run) { acc += dt * speed; const a = performance.now(); while (acc >= 0.02) { sim.step(0.02); acc -= 0.02; if (performance.now() - a > 22) { acc = 0; break; } } }
  if (view === 'robot' || view === 'drone') { const f = focus(), m = f.clone().sub(last); orbit.target.add(m); V.cam.position.add(m); last.copy(f); }
  if (view !== 'cam') orbit.update(); V.update(sim, run ? dt * speed : 0, view === 'cam'); V.render(sim, view); if (now - lastPanel > 200) { lastPanel = now; panel(); } if (!note.hidden && now - noteT > 3500) note.hidden = true;
}
const fit = () => { const s = $('stage'); if (s.clientWidth && s.clientHeight) { V.size(s.clientWidth, s.clientHeight); if (sim && view === 'all' && !moved) look('all'); } }; new ResizeObserver(fit).observe($('stage')); fit();
document.querySelectorAll('[data-v]').forEach(b => b.onclick = () => look(b.dataset.v)); document.querySelectorAll('[data-s]').forEach(b => b.onclick = () => { speed = +b.dataset.s; document.querySelectorAll('[data-s]').forEach(k => k.setAttribute('aria-pressed', k === b)); });
$('rays').onclick = e => { const v = e.target.getAttribute('aria-pressed') !== 'true'; e.target.setAttribute('aria-pressed', v); V.setRays(v); }; $('play').onclick = () => { run = !run; $('play').textContent = run ? 'Pause' : 'Run'; }; $('reset').onclick = () => { fresh(); say('Started again'); };
$('wind').oninput = e => { sim.wind = +e.target.value; $('wv').textContent = sim.wind.toFixed(1) + ' m/s'; }; $('scan').onclick = () => { const d = sim.drone; if (d.state === 'scan') { d.auto = false; sim.home(); sim.say('Drone called back'); } else sim.startScan(); panel(); };
let down = null; const gl = $('gl'); gl.addEventListener('pointerdown', e => { down = e.isPrimary ? [e.clientX, e.clientY] : null; }); gl.addEventListener('pointerup', e => { if (!down || e.button || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 6 || view === 'cam') return; const r = gl.getBoundingClientRect(), p = V.pick((e.clientX - r.left) / r.width * 2 - 1, 1 - (e.clientY - r.top) / r.height * 2); if (!p) return; if (p.box >= 0) { sim.removeBox(sim.boxes[p.box]); say('Box removed'); } else say(sim.dropBox(p.x, p.y) || 'Box dropped. The robots do not know until a lidar sees it.'); });
fresh(); look('all'); V.update(sim, 0); panel(); say('Three robots carry boxes while the drone checks the stock'); requestAnimationFrame(frame);
window.app = { get sim() { return sim; }, step, look, V, set run(v) { run = v; } };
})();
