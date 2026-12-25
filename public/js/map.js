// Slippy map drawn on one canvas: chart or satellite base, terrain contours, mission, track and vehicle.
import { S, on, emit, fit, pose, post, act, h, fmtDist } from './store.js';
import { P, edit, addWaypoint, changed, surveyResult, kind } from './plan.js';
import { mercX, mercY, unmercX, unmercY, LocalFrame, D2R, clamp, distance } from '/shared/geo.js';
import { HAS_POSITION, CMD, CMD_NAME, route } from '/shared/mission.js';

const T = 256, ROUTE = '#b0127a', BLUE = '#1c5a9e', INK = '#10222e';
export const M = { base: 'chart', z: 15, x: 0, y: 0, follow: true, dirty: true, measure: null };
let cv, cache = new Map(), hover = null, drag = null, pointers = new Map(), pinch = null, cursor = null;
export const touch = () => { M.dirty = true; };
for (const e of ['plan', 'mission', 'sync', 'site', 'connection']) on(e, touch);
export function centre(lat, lon) { M.x = mercX(lon); M.y = mercY(lat); touch(); }
on('site', () => { const s = S.site; centre(s.home.lat, s.home.lon); M.z = 15.2; cache.clear(); });

const scale = () => 2 ** M.z * T;
const toPx = (lat, lon, W, H) => { const s = scale(); return [(mercX(lon) - M.x) * s + W / 2, (mercY(lat) - M.y) * s + H / 2]; };
const toLL = (x, y) => { const s = scale(); return { lat: unmercY((y - cv.clientHeight / 2) / s + M.y), lon: unmercX((x - cv.clientWidth / 2) / s + M.x) }; };

// ---- base tiles ----
// Tints and contour drawing follow the look of FAA sectional charts, computed from the terrain grid.
const RAMP = [[205, 225, 184], [222, 230, 188], [240, 229, 180], [236, 210, 150], [219, 184, 122], [198, 156, 98]];
let range = null; on('site', () => { let lo = 1e9, hi = -1e9; const g = S.terrain.grid; for (let i = 0; i < g.length; i += 37) { if (g[i] < lo) lo = g[i]; if (g[i] > hi) hi = g[i]; } range = [lo / 10, hi / 10]; });
function chartTile(z, x, y) {
  const c = document.createElement('canvas'); c.width = c.height = T; const t = S.terrain; if (!t) return c; const g = c.getContext('2d'), im = g.createImageData(T, T), d = im.data, S0 = t.S, k = 2 ** (t.site.dem.z - z), ox = x * T * k - t.ox - 0.5, oy = y * T * k - t.oy - 0.5, grid = t.grid, mpp = 156543 * Math.cos(t.site.home.lat * D2R) / 2 ** z, step = z >= 16 ? 5 : z >= 14 ? 10 : 25, W = T + 2, el = new Float32Array(W * W);
  for (let j = 0; j < W; j++) for (let i = 0; i < W; i++) { const u = ox + (i - 0.5) * k, v = oy + (j - 0.5) * k; if (u < 0 || v < 0 || u >= S0 - 1 || v >= S0 - 1) { el[j * W + i] = NaN; continue; } const a = u | 0, b = v | 0, fu = u - a, fv = v - b, n = b * S0 + a; el[j * W + i] = ((grid[n] * (1 - fu) + grid[n + 1] * fu) * (1 - fv) + (grid[n + S0] * (1 - fu) + grid[n + S0 + 1] * fu) * fv) / 10; }
  const [lo, hi] = range ?? [0, 300];
  for (let j = 0; j < T; j++) for (let i = 0; i < T; i++) {
    const n = (j + 1) * W + i + 1, e = el[n], o = (j * T + i) * 4; if (!(e === e) || !(el[n - 1] === el[n - 1]) || !(el[n + W] === el[n + W])) { d[o] = 226; d[o + 1] = 231; d[o + 2] = 229; d[o + 3] = 255; continue; }
    const gx = (el[n + 1] - el[n - 1]) / 2, gy = (el[n + W] - el[n - W]) / 2, q = clamp((e - lo) / (hi - lo), 0, 0.999) * (RAMP.length - 1), r = q | 0, f = q - r, A = RAMP[r], B = RAMP[r + 1], shade = clamp(1 + (-gx - gy) / mpp * 0.55, 0.62, 1.16);
    let R = (A[0] + (B[0] - A[0]) * f) * shade, G = (A[1] + (B[1] - A[1]) * f) * shade, Bl = (A[2] + (B[2] - A[2]) * f) * shade;
    const grad = Math.hypot(gx, gy); if (grad > 0.004) { const m = e / step, near = Math.abs(m - Math.round(m)) * step / grad, major = Math.round(m) % 5 === 0, w = major ? 1.25 : 0.75, a = clamp(w - near + 0.5, 0, 1) * (major ? 0.62 : 0.36); R += (134 - R) * a; G += (98 - G) * a; Bl += (62 - Bl) * a; }
    d[o] = R; d[o + 1] = G; d[o + 2] = Bl; d[o + 3] = 255;
  }
  g.putImageData(im, 0, 0); return c;
}
const inside = (z, x, y) => { const d = S.site?.dem; if (!d) return false; const s = 2 ** (z - d.z); return (x + 1) / s > d.x0 && x / s < d.x0 + d.tiles && (y + 1) / s > d.y0 && y / s < d.y0 + d.tiles; };
let budget = 0;
function tile(z, x, y) {
  const id = `${M.base}/${z}/${x}/${y}`; let c = cache.get(id); if (c) { cache.delete(id); cache.set(id, c); return c.ok ? c.im : null; }
  if (M.base === 'chart') { if (!inside(z, x, y)) return null; if (budget <= 0) { touch(); return null; } budget--; c = { im: chartTile(z, x, y), ok: true }; }
  else { if (!inside(z, x, y) && !S.settings.onlineImagery) return null; const im = new Image(); c = { im, ok: false }; im.onload = () => { c.ok = true; touch(); }; im.src = `/tiles/${z}/${x}/${y}`; }
  cache.set(id, c); if (cache.size > 220) cache.delete(cache.keys().next().value); return c.ok ? c.im : null;
}
function drawBase(g, W, H) {
  g.fillStyle = '#e2e7e5'; g.fillRect(0, 0, W, H); if (!S.site) return; const dpr = Math.min(2, devicePixelRatio || 1), max = M.base === 'chart' ? 19 : 16, z = clamp(Math.round(M.z + Math.log2(dpr) * 0.8), 10, max), s = 2 ** (M.z - z) * T, n = 2 ** z, x0 = M.x * n - W / 2 / s, y0 = M.y * n - H / 2 / s; budget = 3;
  for (let y = Math.floor(y0); y <= y0 + H / s; y++) for (let x = Math.floor(x0); x <= x0 + W / s; x++) {
    const X = Math.round((x - x0) * s), Y = Math.round((y - y0) * s), w = Math.round((x + 1 - x0) * s) - X, ht = Math.round((y + 1 - y0) * s) - Y, im = tile(z, x, y); if (im) { g.drawImage(im, X, Y, w, ht); continue; }
    for (let up = 1; up < 6; up++) { const k = 2 ** up, pc = cache.get(`${M.base}/${z - up}/${Math.floor(x / k)}/${Math.floor(y / k)}`); if (pc?.ok) { const q = T / k; g.drawImage(pc.im, (x % k) * q, (y % k) * q, q, q, X, Y, w, ht); break; } } // blurry parent until the sharp one is ready
  }
}

// ---- overlays ----
const F = (n, b) => `${b ? '700 ' : ''}${n}px B612`;
function halo(g, t, x, y, col = INK) { g.lineJoin = 'round'; g.strokeStyle = 'rgba(255,255,255,.92)'; g.lineWidth = 3.5; g.strokeText(t, x, y); g.fillStyle = col; g.fillText(t, x, y); }
const line = (g, pts, col, w, dash = []) => { if (pts.length < 2) return; g.beginPath(); pts.forEach(([x, y], i) => (i ? g.lineTo(x, y) : g.moveTo(x, y))); g.setLineDash(dash); g.strokeStyle = col; g.lineWidth = w; g.lineJoin = g.lineCap = 'round'; g.stroke(); g.setLineDash([]); };
export const planeShape = (g, k) => { g.beginPath(); g.moveTo(0, -15 * k); g.quadraticCurveTo(2.4 * k, -12 * k, 2.4 * k, -6 * k); g.lineTo(17 * k, -2.5 * k); g.lineTo(17 * k, 1.5 * k); g.lineTo(2.2 * k, 2 * k); g.lineTo(1.5 * k, 10 * k); g.lineTo(6.5 * k, 12.5 * k); g.lineTo(6.5 * k, 15 * k); g.lineTo(-6.5 * k, 15 * k); g.lineTo(-6.5 * k, 12.5 * k); g.lineTo(-1.5 * k, 10 * k); g.lineTo(-2.2 * k, 2 * k); g.lineTo(-17 * k, 1.5 * k); g.lineTo(-17 * k, -2.5 * k); g.lineTo(-2.4 * k, -6 * k); g.quadraticCurveTo(-2.4 * k, -12 * k, 0, -15 * k); g.closePath(); };
export function draw(c) {
  cv = c; const v = pose(), s = S.snap, home = S.site?.home, moving = v?.armed || s?.source.kind === 'replay' && s.source.playing; if (!M.dirty && !moving) return; M.dirty = false;
  if (M.follow && v && v.lat !== null && !drag) { M.x += (mercX(v.lon) - M.x) * 0.18; M.y += (mercY(v.lat) - M.y) * 0.18; if (Math.abs(mercX(v.lon) - M.x) * scale() > 0.5) touch(); }
  const [g, W, H] = fit(c), px = (p) => toPx(p.lat, p.lon, W, H); drawBase(g, W, H); if (!home) return; g.textBaseline = 'middle'; const mpp = 40075016 * Math.cos(home.lat * D2R) / scale(), sat = M.base !== 'chart';
  g.font = F(11.5); g.textAlign = 'left'; for (const l of S.site.landmarks ?? []) { const [x, y] = px(l); if (x < -80 || y < -20 || x > W + 80 || y > H + 20) continue; g.fillStyle = BLUE; g.strokeStyle = '#fff'; g.lineWidth = 1.5; g.beginPath(); g.moveTo(x, y - 6); g.lineTo(x + 5, y + 4); g.lineTo(x - 5, y + 4); g.closePath(); g.fill(); g.stroke(); halo(g, l.name, x + 9, y, BLUE); }
  // fence and field
  const hp = px(home); if (S.limits.fenceRadius) { g.beginPath(); g.arc(...hp, S.limits.fenceRadius / mpp, 0, 7); g.setLineDash([12, 7]); g.strokeStyle = sat ? '#fff' : BLUE; g.lineWidth = 2; g.stroke(); g.setLineDash([]); }
  g.save(); g.translate(...hp); g.rotate(((s?.source.wind?.from ?? 0)) * D2R); g.fillStyle = 'rgba(60,72,80,.55)'; const rl = 65 / mpp, rw = 9 / mpp; if (rl > 7) { g.fillRect(-rw / 2, -rl, rw, rl * 2); g.setLineDash([rl / 9, rl / 9]); g.strokeStyle = '#fff'; g.lineWidth = Math.max(1, rw / 9); g.beginPath(); g.moveTo(0, -rl); g.lineTo(0, rl); g.stroke(); g.setLineDash([]); } g.restore();
  // mission: solid magenta is the plan in the editor, thin dashed is a different one the vehicle holds
  const ro = s?.source.kind !== 'sim', items = ro ? S.vehicleMission : P.items, same = ro || !S.vehicleMission.length || JSON.stringify(route(S.vehicleMission, home).map((p) => [p.lat.toFixed(6), p.lon.toFixed(6)])) === JSON.stringify(route(P.items, home).map((p) => [p.lat.toFixed(6), p.lon.toFixed(6)]));
  if (!same) line(g, route(S.vehicleMission, home).map(px), sat ? '#ff9ad6' : '#8d5f7e', 2, [3, 6]);
  const rt = route(items, home).map(px); line(g, rt, 'rgba(255,255,255,.85)', 6.5); line(g, rt, ROUTE, 3);
  for (let i = 1; i < rt.length; i++) { const [a, b] = [rt[i - 1], rt[i]], len = Math.hypot(b[0] - a[0], b[1] - a[1]); if (len < 60) continue; g.save(); g.translate((a[0] + b[0]) / 2, (a[1] + b[1]) / 2); g.rotate(Math.atan2(b[1] - a[1], b[0] - a[0])); g.fillStyle = ROUTE; g.beginPath(); g.moveTo(8, 0); g.lineTo(-5, -6); g.lineTo(-5, 6); g.fill(); g.restore(); }
  // survey area being drawn
  if (P.survey) { const poly = P.survey.polygon.map(px); if (poly.length > 1) { g.beginPath(); poly.forEach((p, i) => (i ? g.lineTo(...p) : g.moveTo(...p))); if (cursor && P.tool === 'survey') g.lineTo(...cursor); g.closePath(); g.fillStyle = 'rgba(28,90,158,.18)'; g.fill(); g.strokeStyle = BLUE; g.lineWidth = 2; g.stroke(); } const r = surveyResult(); if (r) line(g, r.points.map(px), sat ? '#fff' : BLUE, 1.6); poly.forEach((p, i) => { g.beginPath(); g.arc(...p, 6, 0, 7); g.fillStyle = hover?.type === 'poly' && hover.i === i ? BLUE : '#fff'; g.fill(); g.strokeStyle = BLUE; g.lineWidth = 2; g.stroke(); }); }
  // track
  if (S.track.length > 1) { const st = Math.max(1, Math.floor(S.track.length / 2500)), pts = []; for (let i = 0; i < S.track.length; i += st) pts.push(toPx(S.track[i][0], S.track[i][1], W, H)); if (v && v.lat !== null) pts.push(px(v)); line(g, pts, 'rgba(255,255,255,.8)', 5); line(g, pts, BLUE, 2.5); }
  // home
  g.beginPath(); g.arc(...hp, 11, 0, 7); g.fillStyle = '#fff'; g.fill(); g.strokeStyle = INK; g.lineWidth = 2; g.stroke(); g.fillStyle = INK; g.font = F(12, 1); g.textAlign = 'center'; g.fillText('H', hp[0], hp[1] + 1);
  // waypoints
  const live = s?.v.armed && (ro || same) ? (s.v.missionSeq ?? 0) - 1 : -1;
  const placed = [];
  items.forEach((m, i) => {
    if (!HAS_POSITION.has(m.command)) return; const [x, y] = px(m), sel = !ro && i === P.sel, act2 = i === live && s.v.mode === 'Auto'; if (x < -200 || y < -200 || x > W + 200 || y > H + 200) return;
    if (!sel && !act2 && placed.some(([a, b]) => Math.hypot(a - x, b - y) < 25)) { g.beginPath(); g.arc(x, y, 4, 0, 7); g.fillStyle = '#fff'; g.fill(); g.strokeStyle = ROUTE; g.lineWidth = 2; g.stroke(); return; } // no room for a number
    placed.push([x, y]);
    if ([CMD.LOITER_TURNS, CMD.LOITER_TIME, CMD.LOITER_UNLIM].includes(m.command)) { g.beginPath(); g.arc(x, y, Math.max(2, Math.abs(m.p3 || (kind() === 'plane' ? 60 : 20)) / mpp), 0, 7); g.strokeStyle = '#fff'; g.lineWidth = 5; g.stroke(); g.strokeStyle = ROUTE; g.lineWidth = 2.5; g.stroke(); }
    const r = sel || (hover?.type === 'wp' && hover.i === i) ? 13 : 11; g.beginPath(); g.arc(x, y, r, 0, 7); g.fillStyle = act2 || sel ? ROUTE : '#fff'; g.fill(); g.strokeStyle = act2 || sel ? '#fff' : ROUTE; g.lineWidth = 2.5; g.stroke(); g.fillStyle = act2 || sel ? '#fff' : ROUTE; g.font = F(11.5, 1); g.textAlign = 'center'; g.fillText(i + 1, x, y + 1); if (items.length < 16 || sel) { g.font = F(11); g.textAlign = 'left'; halo(g, m.command === CMD.LAND ? 'Land' : `${Math.round(m.alt)} m`, x + r + 4, y + 1); }
  });
  // simulator truth beside the estimate, when they part
  const tr = s?.source.truth; if (tr && v?.lat !== null && v) { const gap = distance(tr, v), sig = v.hacc ?? tr.sigma; if (sig / mpp > 9 && s.v.armed) { g.beginPath(); g.arc(...px(v), sig * 2 / mpp, 0, 7); g.fillStyle = 'rgba(224,154,0,.2)'; g.fill(); g.strokeStyle = '#b57a00'; g.lineWidth = 1.5; g.stroke(); } if (gap / mpp > 14 && s.v.armed) { const [x, y] = px(tr); line(g, [px(v), [x, y]], '#b57a00', 1.5, [4, 4]); g.save(); g.translate(x, y); g.rotate((v.yaw ?? 0) * D2R); planeShape(g, 0.9); g.fillStyle = 'rgba(255,255,255,.55)'; g.fill(); g.strokeStyle = '#7a5200'; g.lineWidth = 1.5; g.stroke(); g.restore(); g.font = F(11); g.textAlign = 'left'; halo(g, `True position, ${fmtDist(gap)} off`, x + 20, y); } }
  // vehicle
  if (v && v.lat !== null) { const [x, y] = px(v), sp = Math.hypot(v.vn, v.ve); if (sp > 1.5) { const f = new LocalFrame(v.lat, v.lon), [la, lo] = f.toLL(v.vn * 8, v.ve * 8); line(g, [[x, y], toPx(la, lo, W, H)], '#fff', 5); line(g, [[x, y], toPx(la, lo, W, H)], INK, 2); } g.save(); g.translate(x, y); g.rotate((v.yaw ?? v.heading ?? 0) * D2R); const lost = !S.connected || s.alerts.some((a) => a.key === 'link'); if (v.kind === 'quad') { g.strokeStyle = '#fff'; g.lineWidth = 8; g.lineCap = 'round'; const X = () => { g.beginPath(); g.moveTo(-9, -9); g.lineTo(9, 9); g.moveTo(9, -9); g.lineTo(-9, 9); g.stroke(); }; X(); g.strokeStyle = lost ? '#78868d' : INK; g.lineWidth = 4; X(); for (const [a, b] of [[-9, -9], [9, -9], [-9, 9], [9, 9]]) { g.beginPath(); g.arc(a, b, 6, 0, 7); g.fillStyle = b < 0 ? '#ffd84a' : '#fff'; g.fill(); g.lineWidth = 2; g.stroke(); } } else { planeShape(g, 1.15); g.lineJoin = 'round'; g.strokeStyle = '#fff'; g.lineWidth = 5; g.stroke(); g.fillStyle = lost ? '#78868d' : INK; g.fill(); } g.restore(); }
  // scale
  const nice = [10, 20, 50, 100, 200, 500, 1000, 2000, 5000].find((n) => n / mpp > 60) ?? 5000, w = nice / mpp; g.fillStyle = 'rgba(255,255,255,.82)'; g.fillRect(12, H - 32, w + 16, 22); g.strokeStyle = INK; g.lineWidth = 1.6; g.beginPath(); g.moveTo(20, H - 19); g.lineTo(20, H - 14); g.lineTo(20 + w, H - 14); g.lineTo(20 + w, H - 19); g.stroke(); g.fillStyle = INK; g.font = F(11); g.textAlign = 'center'; g.fillText(fmtDist(nice).replace('.00', ''), 20 + w / 2, H - 23);
}

// ---- interaction ----
function hit(x, y) { const W = cv.clientWidth, H = cv.clientHeight, d = (p) => { const [a, b] = toPx(p.lat, p.lon, W, H); return Math.hypot(a - x, b - y); }; if (P.survey) { const i = P.survey.polygon.findIndex((p) => d(p) < 12); if (i >= 0) return { type: 'poly', i }; } if (S.snap?.source.kind !== 'sim') return null; for (let i = P.items.length - 1; i >= 0; i--) if (HAS_POSITION.has(P.items[i].command) && d(P.items[i]) < 14) return { type: 'wp', i }; return null; }
export function zoom(d, x = cv.clientWidth / 2, y = cv.clientHeight / 2) { const a = toLL(x, y); M.z = clamp(M.z + d, 11, 19.5); if (!M.follow) { const s = scale(); M.x = mercX(a.lon) - (x - cv.clientWidth / 2) / s; M.y = mercY(a.lat) - (y - cv.clientHeight / 2) / s; } touch(); }
function menu(x, y) {
  closeMenu(); const p = toLL(x, y), g = S.terrain?.at(p.lat, p.lon), up = g === null || g === undefined ? null : g - S.terrain.homeAlt, v = S.snap?.v, sim = S.snap?.source.kind === 'sim'; const alt = Math.round(Math.max(v?.relAlt ?? 50, (up ?? 0) + 40));
  const b = (t, f, dis) => h('button', { disabled: dis, onclick: () => { closeMenu(); f(); } }, t);
  const m = h('div', { class: 'menu', id: 'mapmenu', style: `left:${Math.min(x, cv.clientWidth - 220)}px;top:${Math.min(y, cv.clientHeight - 130)}px` }, h('div', { class: 'soft', style: 'padding:5px 10px;font-size:12px' }, up === null ? 'No terrain data here' : `Ground ${Math.round(up)} m from home level, ${Math.round(g)} m above sea`), b(`Fly here at ${alt} m`, act(() => post('command', { type: 'goto', ...p, alt })), !sim || !S.snap.source.flying), b('Add waypoint here', () => addWaypoint(p.lat, p.lon), !sim)); cv.parentElement.append(m);
}
export const closeMenu = () => document.getElementById('mapmenu')?.remove();
export function setup(c) {
  cv = c; const at = (e) => { const r = c.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; };
  c.addEventListener('pointerdown', (e) => {
    closeMenu(); if (e.button) return; c.setPointerCapture(e.pointerId); const [x, y] = at(e); pointers.set(e.pointerId, [x, y]); if (pointers.size === 2) { const [a, b] = [...pointers.values()]; pinch = { d: Math.hypot(a[0] - b[0], a[1] - b[1]), z: M.z }; drag = null; return; }
    const t = hit(x, y); drag = { x, y, mx: M.x, my: M.y, t, moved: false, before: t?.type === 'wp' ? JSON.stringify(P.items) : null }; });
  c.addEventListener('pointermove', (e) => {
    const [x, y] = at(e); cursor = [x, y]; if (pointers.has(e.pointerId)) pointers.set(e.pointerId, [x, y]);
    if (pinch && pointers.size === 2) { const [a, b] = [...pointers.values()]; M.z = clamp(pinch.z + Math.log2(Math.hypot(a[0] - b[0], a[1] - b[1]) / pinch.d), 11, 19.5); return touch(); }
    if (!drag) { const n = hit(x, y); if (n?.i !== hover?.i || n?.type !== hover?.type) { hover = n; c.style.cursor = n ? 'pointer' : ''; touch(); } if (P.tool === 'survey') touch(); return; }
    if (!drag.moved && Math.hypot(x - drag.x, y - drag.y) < 4) return; drag.moved = true; c.classList.add('drag');
    if (drag.t) { const p = toLL(x, y), o = drag.t.type === 'wp' ? P.items[drag.t.i] : P.survey.polygon[drag.t.i]; if (o) { o.lat = p.lat; o.lon = p.lon; if (drag.t.type === 'wp') P.sel = drag.t.i; emit('plan'); } }
    else { if (M.follow) { M.follow = false; emit('follow'); } const s = scale(); M.x = drag.mx - (x - drag.x) / s; M.y = drag.my - (y - drag.y) / s; touch(); }
  });
  const up = (e) => {
    pointers.delete(e.pointerId); if (pinch) { if (pointers.size < 2) pinch = null; drag = null; return; } if (!drag) return; const d = drag; drag = null; c.classList.remove('drag'); if (e.type === 'pointercancel') return; const [x, y] = at(e);
    if (d.moved) { if (d.before) { P.undo.push(d.before); changed(); } return; }
    if (d.t?.type === 'wp') { P.sel = P.sel === d.t.i ? -1 : d.t.i; emit('plan'); emit('selected'); return; }
    const p = toLL(x, y); if (P.tool === 'add') addWaypoint(p.lat, p.lon); else if (P.tool === 'survey') { if (d.t?.type === 'poly') return; P.survey.polygon.push(p); emit('plan'); } else if (P.sel >= 0) { P.sel = -1; emit('plan'); }
  };
  c.addEventListener('pointerup', up); c.addEventListener('pointercancel', up); c.addEventListener('pointerleave', () => { if (cursor) { cursor = null; touch(); } });
  c.addEventListener('wheel', (e) => { e.preventDefault(); const [x, y] = at(e); zoom(clamp(-e.deltaY * (e.ctrlKey ? 0.012 : 0.0035), -0.6, 0.6), x, y); }, { passive: false });
  c.addEventListener('contextmenu', (e) => { e.preventDefault(); menu(...at(e)); });
  c.addEventListener('keydown', (e) => { if (S.hand) return; const s = scale(), k = { ArrowLeft: [-60, 0], ArrowRight: [60, 0], ArrowUp: [0, -60], ArrowDown: [0, 60] }[e.key]; if (k) { M.follow = false; emit('follow'); M.x += k[0] / s; M.y += k[1] / s; touch(); e.preventDefault(); } if (e.key === '+' || e.key === '=') zoom(0.5); if (e.key === '-') zoom(-0.5); if ((e.key === 'Delete' || e.key === 'Backspace') && P.sel >= 0) edit((a) => a.splice(P.sel, 1)); });
  addEventListener('keydown', (e) => { if (e.key === 'Escape') { closeMenu(); if (P.tool) { P.tool = null; emit('plan'); } } }); new ResizeObserver(touch).observe(c);
}
export { CMD_NAME };
