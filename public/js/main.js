import { S, on, emit, connect, pose, h, post, act, toast, num, fmtTime, fmtDist } from './store.js';
import { drawPfd, drawCompass } from './instruments.js';
import * as map from './map.js';
import * as strip from './strip.js';
import { show, voice, speak, confirmBox } from './panels.js';
import { P, uploaded, upload, checks, kind } from './plan.js';
import { distance } from '/shared/geo.js';

const $ = (id) => document.getElementById(id), mapC = $('map'), v3C = $('view3d'); let view = 'chart', v3 = null;
map.setup(mapC);

// ---- views ----
async function setView(v) {
  view = v; map.closeMenu(); if (v === '3d') { mapC.hidden = true; v3C.hidden = false; if (!v3) { v3 = await import('./view3d.js'); v3.start(v3C); if (v3.V.failed) { toast(v3.V.failed, true); v3 = null; return setView('satellite'); } } } else { mapC.hidden = false; v3C.hidden = true; map.M.base = v; map.touch(); } chrome(); try { localStorage.setItem('view', v); } catch { /* not remembered */ }
}
function chrome() {
  $('views').replaceChildren(...[['chart', 'Chart'], ['satellite', 'Satellite'], ['3d', '3D']].map(([k, t]) => h('button', { 'aria-pressed': String(view === k), onclick: () => setView(k) }, t)));
  const t = $('maptools'); if (view === '3d') { const V = v3?.V; t.replaceChildren(h('div', { class: 'seg' }, [['chase', 'Chase'], ['cockpit', 'Cockpit'], ['field', 'From the field']].map(([k, n]) => h('button', { 'aria-pressed': String(V?.cam === k), onclick: () => { V.cam = k; v3.resetCam(); chrome(); } }, n)))); }
  else t.replaceChildren(h('button', { class: map.M.follow ? 'on' : '', 'aria-pressed': String(map.M.follow), onclick: () => { map.M.follow = !map.M.follow; map.touch(); chrome(); } }, 'Follow'), h('div', { class: 'seg zoom' }, h('button', { 'aria-label': 'Zoom in', onclick: () => map.zoom(0.7) }, '+'), h('button', { 'aria-label': 'Zoom out', onclick: () => map.zoom(-0.7) }, '−')), h('button', { onclick: fitAll }, 'Show all'));
  $('credit').textContent = S.site?.credit ?? ''; hint();
}
function fitAll() { const pts = [S.site.home, ...(S.snap.source.kind === 'sim' ? P.items : S.vehicleMission).filter((m) => m.lat), ...S.track.map((p) => ({ lat: p[0], lon: p[1] }))], la = pts.map((p) => p.lat), lo = pts.map((p) => p.lon), a = { lat: Math.min(...la), lon: Math.min(...lo) }, b = { lat: Math.max(...la), lon: Math.max(...lo) }; map.M.follow = false; map.centre((a.lat + b.lat) / 2, (a.lon + b.lon) / 2); const w = Math.max(120, distance({ lat: a.lat, lon: a.lon }, { lat: a.lat, lon: b.lon })), t = Math.max(120, distance(a, { lat: b.lat, lon: a.lon })), mpp = Math.max(w / (mapC.clientWidth - 160), t / (mapC.clientHeight - 170)); map.M.z = Math.min(18, Math.log2(40075016 * Math.cos(a.lat * Math.PI / 180) / 256 / mpp)); map.touch(); chrome(); }
function hint() { $('hint').textContent = view === '3d' ? '' : P.tool === 'add' ? 'Click the map to add waypoints. Drag a waypoint to move it. Esc when done.' : P.tool === 'survey' ? 'Click the corners of the area to photograph. Drag a corner to adjust it.' : ''; mapC.classList.toggle('add', !!P.tool); }
on('plan', () => { hint(); if (P.tool && view === '3d') setView('chart'); }); on('follow', chrome); on('site', chrome);

// ---- header ----
function header() {
  const d = S.snap, s = d?.source, src = $('source'); if (!S.connected || !d) { src.replaceChildren(h('i', { class: 'dot bad' }), h('span', {}, 'Server not running')); $('status').replaceChildren(h('div', {}, 'Start the ground station again. This page reconnects by itself.')); return; }
  const v = d.v, link = d.alerts.some((a) => a.key === 'link'), lv = (k) => d.alerts.find((a) => k.includes(a.key))?.level ?? '';
  src.replaceChildren(h('i', { class: `dot ${link ? 'bad' : s.kind === 'listen' && !s.packets ? 'off' : ''}` }), h('span', {}, s.kind === 'sim' ? `Simulator, ${s.vehicle}` : s.kind === 'replay' ? 'Replaying a flight' : `Listening on ${s.port}`));
  const it = (k, val, c = '') => h('div', {}, h('span', {}, k), h('b', { class: c }, val)); $('status').replaceChildren(it('Mode', v.mode ?? '–'), it('', v.armed ? 'Armed' : 'Disarmed'), it('Battery', v.battery === null ? '–' : `${v.battery}%`, lv(['battery-low', 'battery-critical'])), it('GPS', v.fix === null ? '–' : v.fix >= 3 ? `${v.sats ?? '?'} satellites` : 'No position', lv(['gps', 'sats'])), it('Link', link ? 'Lost' : v.rssi === null ? 'OK' : `${v.rssi}%`, link ? 'warning' : ''), s.kind === 'sim' && s.rate > 1 ? it('Time', `${s.rate}×`) : '', s.paused ? it('', 'Paused', 'caution') : '', d.rec ? h('div', { class: 'rec' }, d.rec.error ? 'Recording failed' : 'Recording') : '');
  $('clock').textContent = v.armed && v.armedAt !== null ? fmtTime(d.t - v.armedAt) : v.flightTime ? fmtTime(v.flightTime) : '0:00'; $('clock').title = 'Time since arming';
}
$('source').onclick = () => show(S.snap?.source.kind === 'listen' ? 'telemetry' : S.snap?.source.kind === 'replay' ? 'flights' : 'sim');

// ---- gauges ----
function gauges() {
  const d = S.snap, v = d?.v; if (!v) return; const home = v.home ?? S.site?.home, g = (k, val, pct, c) => h('div', {}, h('dt', {}, k), h('dd', {}, val), pct === undefined ? null : h('i', { style: `--v:${Math.max(0, Math.min(100, pct ?? 0))}%;${c ? `--c:${c}` : ''}` })), b = v.battery;
  $('gauges').replaceChildren(g('Battery', `${num(v.volts, 1)} V`, b, b !== null && b <= (S.limits.batteryCritical ?? 18) ? '#ff8a80' : b !== null && b <= (S.limits.batteryLow ?? 30) ? '#ffd569' : null), g('Current', `${num(v.amps, 1)} A`), g('Throttle', `${num(v.throttle)}%`, v.throttle), g('Home', home && v.lat !== null ? fmtDist(distance(v, home)) : '–'), g('Next point', v.armed && v.wpDist ? fmtDist(v.wpDist) : '–'), g('Wind', v.wind && v.wind.speed > 0.3 ? `${v.wind.speed.toFixed(0)} m/s, ${String(Math.round(v.wind.from) % 360).padStart(3, '0')}°` : '–'));
}

// ---- actions ----
const cmd = (type, o = {}) => act(() => post('command', { type, ...o }));
const fly = act(async () => { if (S.snap.source.crashed) await post('sim', { reset: true }); if (!uploaded()) { const stop = checks().find((c) => c.level === 'stop'); if (stop) { show('mission'); throw new Error(stop.text); } await upload(); } await post('command', { type: 'arm' }); await post('command', { type: 'start-mission' }); map.M.follow = true; chrome(); });
let actKey = '';
function actions() {
  const d = S.snap, s = d?.source; if (!d) return; const v = d.v, k = JSON.stringify([s.kind, v.armed, v.mode, s.crashed, s.flying, S.hand, kind(), P.items.length]); if (k === actKey) return; actKey = k; const box = $('actions'), quad = s.vehicle === 'quad', b = (t, f, o = {}) => h('button', { onclick: f, disabled: o.off, class: o.on ? 'on' : o.go ? 'go' : '', title: o.title }, t);
  if (s.kind !== 'sim') { box.replaceChildren(h('p', {}, s.kind === 'replay' ? 'Replay: instruments and map show the recording.' : 'Listening only. Commands are off because this app never controls real aircraft.')); $('hand').replaceChildren(); return; }
  if (s.crashed) box.replaceChildren(h('button', { class: 'go', onclick: act(() => post('sim', { reset: true })) }, 'Reset after crash'));
  else if (!v.armed) box.replaceChildren(b('Fly the mission', fly, { go: true }), b('Arm', cmd('arm')), h('button', { style: 'grid-column: span 2', onclick: act(async () => { await post('command', { type: 'arm' }); await post('command', { type: 'takeoff', alt: 30 }); }) }, quad ? 'Take off and hover' : 'Take off and circle'));
  else box.replaceChildren(b('Return home', cmd('mode', { mode: 'RTL' }), { on: v.mode === 'Return' }), b(quad ? 'Hold here' : 'Circle here', cmd('mode', { mode: 'LOITER' }), { on: v.mode === 'Loiter' }), b('Mission', act(() => post('command', { type: 'mode', mode: 'AUTO' })), { on: v.mode === 'Auto' }), quad ? b('Land here', cmd('mode', { mode: 'LAND' }), { on: v.mode === 'Land' }) : '', !s.flying ? b('Disarm', cmd('disarm')) : '');
  hand();
}

// ---- flying by hand: keyboard or gamepad ----
const keys = new Set(), stick = { x: 0, y: 0, z: 0, r: 0 }; let handTimer = null, sending = false; const USED = ['ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight', 'KeyW', 'KeyS', 'KeyA', 'KeyD'];
const setHand = act(async (onOff) => { S.hand = onOff; keys.clear(); clearInterval(handTimer); actKey = ''; if (onOff) { const quad = S.snap.source.vehicle === 'quad'; Object.assign(stick, { x: 0, y: 0, r: 0, z: quad ? 0.5 : (S.snap.v.armed ? (S.snap.v.throttle ?? 0) / 100 : 0) }); await post('command', { type: 'mode', mode: quad ? 'LOITER' : 'FBWA' }); if (!S.snap.v.armed) await post('command', { type: 'arm' }); handTimer = setInterval(tickHand, 50); document.activeElement?.blur(); } else if (S.snap?.source.kind === 'sim' && S.snap.source.flying) await post('command', { type: 'mode', mode: 'LOITER' }); actions(); });
async function tickHand() {
  if (S.snap?.source.kind !== 'sim' || S.snap.source.crashed) { S.hand = false; clearInterval(handTimer); actKey = ''; return; } const quad = S.snap.source.vehicle === 'quad', k = (c) => keys.has(c), ax = (neg, pos) => (k(pos) ? 1 : 0) - (k(neg) ? 1 : 0), ease = (a, b) => a + (b - a) * 0.22; let x = ax('ArrowUp', 'ArrowDown') * 0.8, y = ax('ArrowLeft', 'ArrowRight') * 0.8, r = ax('KeyA', 'KeyD'), z = ax('KeyS', 'KeyW'); const pad = [...(navigator.getGamepads?.() ?? [])].find((p) => p?.connected && p.axes.length >= 4); if (pad) { const dz = (q) => (Math.abs(q) < 0.08 ? 0 : q); if (dz(pad.axes[2])) y = pad.axes[2]; if (dz(pad.axes[3])) x = pad.axes[3]; if (dz(pad.axes[0])) r = pad.axes[0]; if (dz(pad.axes[1])) z = -pad.axes[1]; }
  stick.x = ease(stick.x, x); stick.y = ease(stick.y, y); stick.r = ease(stick.r, r); stick.z = quad ? ease(stick.z, 0.5 + z * 0.5) : Math.max(0, Math.min(1, stick.z + z * 0.03)); const el = document.getElementById('thr'); if (el) el.textContent = quad ? (z > 0 ? 'climbing' : z < 0 ? 'descending' : 'holding height') : `throttle ${Math.round(stick.z * 100)}%`; if (sending) return; sending = true; try { await post('command', { type: 'stick', ...stick, x: quad ? stick.x : stick.x }); } catch { /* the header already shows a lost server */ } finally { sending = false; }
}
function hand() { const quad = S.snap.source.vehicle === 'quad'; if (S.snap.source.crashed) return $('hand').replaceChildren(); $('hand').replaceChildren(h('button', { onclick: () => setHand(!S.hand) }, S.hand ? 'Give control back to the autopilot' : 'Fly by hand'), S.hand ? h('div', { class: 'keys' }, h('kbd', {}, 'W S'), h('span', {}, quad ? 'Climb and descend' : 'Throttle up and down'), h('kbd', {}, 'Arrows'), h('span', {}, quad ? 'Move forward, back, left, right' : 'Down arrow raises the nose, left and right bank'), h('kbd', {}, 'A D'), h('span', {}, 'Turn left and right'), h('kbd', {}, 'Now'), h('span', { id: 'thr' })) : ''); }
addEventListener('keydown', (e) => { if (!S.hand || !USED.includes(e.code) || ['INPUT', 'SELECT', 'TEXTAREA'].includes(document.activeElement?.tagName)) return; e.preventDefault(); keys.add(e.code); }, true);
addEventListener('keyup', (e) => keys.delete(e.code)); addEventListener('blur', () => keys.clear());
on('source', () => { if (S.hand) { S.hand = false; clearInterval(handTimer); } actKey = ''; });

// ---- alerts ----
let bannerKey = ''; const spoken = new Set();
function banner() { const a = (S.snap?.alerts ?? []).filter((x) => x.level !== 'advisory'), k = JSON.stringify(a.map((x) => [x.key, x.text, x.seen])); if (k === bannerKey) return; bannerKey = k; $('banner').replaceChildren(...a.slice(0, 3).map((x) => h('button', { class: `${x.level} ${x.seen ? 'seen' : ''}`, onclick: act(() => post('acknowledge', { key: x.key })) }, x.text, x.seen ? null : h('small', {}, 'Acknowledge')))); for (const x of a) if (x.level === 'warning' && !spoken.has(x.id)) { spoken.add(x.id); if (voice && S.snap.source.kind !== 'replay') speak(x.text.replace(/, \d.*$/, '')); } }

// ---- loop ----
let slow = 0; on('state', () => { const n = performance.now(); if (n - slow > 180) { slow = n; header(); gauges(); } actions(); banner(); }); on('connection', () => { header(); map.touch(); });
let last = 0; function frame(now) { requestAnimationFrame(frame); if (now - last < 30) return; last = now; const v = pose(); drawPfd($('pfd'), v); drawCompass($('compass'), v); if (view === '3d') v3?.render(v3C); else map.draw(mapC); strip.draw(); }
let saved = null; try { saved = localStorage.getItem('view'); } catch { /* default view */ } chrome(); show('mission'); connect(); document.fonts.load('13px B612').then(() => document.fonts.load('700 13px B612')).then(() => { map.touch(); strip.redraw(); }); setView(['chart', 'satellite', '3d'].includes(saved) ? saved : 'chart'); requestAnimationFrame(frame);
window.GS = { S, P, map, confirmBox, emit }; // handy in the browser console
