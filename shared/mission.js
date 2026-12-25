// Mission model shared by planner, server and simulator: items, checks, survey grids, file format.
import { LocalFrame, distance, D2R, clamp } from './geo.js';

export const CMD = { WAYPOINT: 16, LOITER_UNLIM: 17, LOITER_TURNS: 18, LOITER_TIME: 19, RTL: 20, LAND: 21, TAKEOFF: 22, SPEED: 178 };
export const CMD_NAME = { 16: 'Waypoint', 17: 'Loiter', 18: 'Circle (turns)', 19: 'Circle (time)', 20: 'Return home', 21: 'Land', 22: 'Take off', 178: 'Set speed' };
export const HAS_POSITION = new Set([16, 17, 18, 19, 21]);
const HAS_ALT = new Set([16, 17, 18, 19, 21, 22]);
export const LEGAL_CEILING = 121.9; // 400 ft above ground, metres

export const item = (command, o = {}) => ({ command, lat: 0, lon: 0, alt: 0, p1: 0, p2: 0, p3: 0, p4: 0, ...o });

/** Items a vehicle flies through, as {lat, lon, alt (above home), index}. Starts and ends at home where that applies. */
export function route(items, home, rtlAlt = 60) {
  const pts = [{ lat: home.lat, lon: home.lon, alt: 0, index: -1 }];
  items.forEach((m, index) => {
    const last = pts[pts.length - 1];
    if (m.command === CMD.TAKEOFF) pts.push({ lat: last.lat, lon: last.lon, alt: m.alt, index, takeoff: true });
    else if (HAS_POSITION.has(m.command)) pts.push({ lat: m.lat, lon: m.lon, alt: m.command === CMD.LAND ? 0 : m.alt, index });
    else if (m.command === CMD.RTL) pts.push({ lat: home.lat, lon: home.lon, alt: Math.max(rtlAlt, 0), index }, { lat: home.lat, lon: home.lon, alt: 0, index, vertical: true });
  });
  return pts;
}

/** Terrain and path heights along the route, sampled every `step` metres. Heights are above sea level. */
export function profile(items, home, terrain, step = 20) {
  const pts = route(items, home), out = []; let d = 0;
  const homeAlt = terrain?.at(home.lat, home.lon) ?? home.alt ?? 0;
  const push = (lat, lon, alt, index, onGround) => out.push({ d, lat, lon, path: homeAlt + alt, ground: terrain?.at(lat, lon) ?? null, index, onGround });
  if (pts.length > 1) push(pts[0].lat, pts[0].lon, pts[0].alt, -1, true);
  for (let i = 1; i < pts.length; i++) {
    const a = pts[i - 1], b = pts[i], len = distance(a, b), n = Math.max(1, Math.ceil(len / step));
    for (let k = 1; k <= n; k++) {
      const t = k / n; d += len / n;
      push(a.lat + (b.lat - a.lat) * t, a.lon + (b.lon - a.lon) * t, a.alt + (b.alt - a.alt) * t, b.index, k === n && b.alt === 0);
    }
  }
  return { samples: out, homeAlt, length: d };
}

/** Problems with a plan. level 'stop' blocks upload; 'warn' does not. */
export function checkMission(items, { home, terrain, kind = 'plane', speed = 15, fence = null, minClearance = 25 } = {}) {
  const out = [], add = (level, index, text) => out.push({ level, index, text });
  if (!items.length) return [{ level: 'stop', index: -1, text: 'The mission is empty. Add a takeoff and at least one waypoint.' }];
  if (items[0].command !== CMD.TAKEOFF) add('stop', 0, 'The first item must be a takeoff.');
  if (!items.some((m) => HAS_POSITION.has(m.command))) add('stop', -1, 'The mission has no waypoints.');
  items.forEach((m, i) => {
    const n = i + 1;
    if (HAS_POSITION.has(m.command) && !(Math.abs(m.lat) <= 90 && Math.abs(m.lon) <= 180 && (m.lat || m.lon))) add('stop', i, `Item ${n} has no valid position.`);
    if (HAS_ALT.has(m.command) && !Number.isFinite(m.alt)) add('stop', i, `Item ${n} has no altitude.`);
    if (m.command === CMD.TAKEOFF && (m.alt < 10)) add('stop', i, 'Take off to at least 10 m.');
    if (i > 0 && m.command === CMD.TAKEOFF) add('stop', i, `Item ${n}: a takeoff can only be first.`);
    if (m.command === CMD.SPEED) {
      const [lo, hi] = kind === 'plane' ? [11, 24] : [1, 15];
      if (!(m.p2 >= lo && m.p2 <= hi)) add('stop', i, `Item ${n}: speed must be ${lo} to ${hi} m/s for this vehicle.`);
    }
    if ((m.command === CMD.LOITER_TURNS || m.command === CMD.LOITER_TIME || m.command === CMD.LOITER_UNLIM) && kind === 'plane' && Math.abs(m.p3 || 60) < 40) add('warn', i, `Item ${n}: a ${Math.abs(m.p3)} m circle is tighter than the plane can hold in wind. Use 40 m or more.`);
    if (fence && HAS_POSITION.has(m.command) && distance(m, home) > fence.radius) add('warn', i, `Item ${n} is outside the ${fence.radius} m fence.`);
    if (fence && HAS_ALT.has(m.command) && m.alt > fence.maxAlt) add('warn', i, `Item ${n} is above the ${fence.maxAlt} m fence ceiling.`);
  });
  const last = items[items.length - 1];
  if (last.command !== CMD.RTL && last.command !== CMD.LAND) add('warn', items.length - 1, 'The mission does not end with a landing or a return home.');
  if (terrain && !out.some((o) => o.level === 'stop')) {
    const { samples } = profile(items, home, terrain);
    const worst = new Map(); let off = false, high = null;
    for (const s of samples) {
      if (s.ground === null) { off = true; continue; }
      const c = s.path - s.ground, m = items[s.index];
      // Climb-out, landing and the final descent are meant to be near the ground.
      const nearHome = distance(s, home) < 320;
      if (!nearHome && m?.command !== CMD.LAND && c < minClearance && c < (worst.get(s.index)?.c ?? 1e9)) worst.set(s.index, { c });
      if (c > LEGAL_CEILING && (!high || c > high.c)) high = { c, index: s.index };
    }
    for (const [index, { c }] of worst) add(c < 5 ? 'stop' : 'warn', index, c < 0 ? `The leg to item ${index + 1} goes ${Math.round(-c)} m into the terrain.` : `The leg to item ${index + 1} clears the terrain by only ${Math.round(c)} m.`);
    if (high) add('warn', high.index, `The leg to item ${high.index + 1} reaches ${Math.round(high.c)} m above ground, over the 120 m (400 ft) limit.`);
    if (off) add('warn', -1, 'Part of the route is outside the bundled terrain, so clearance there is unchecked.');
    const pts = route(items, home), maxGrad = kind === 'plane' ? 0.2 : 1.2;
    for (let i = 2; i < pts.length; i++) {
      if (pts[i].vertical || pts[i].takeoff) continue;
      const len = distance(pts[i - 1], pts[i]), dh = pts[i].alt - pts[i - 1].alt;
      if (len > 1 && dh / len > maxGrad) add('warn', pts[i].index, `The leg to item ${pts[i].index + 1} climbs ${Math.round(dh)} m in ${Math.round(len)} m, steeper than the vehicle can climb.`);
    }
  }
  return out;
}

export function estimate(items, home, { speed = 15 } = {}) {
  let v = speed, dist = 0, time = 0, prev = { ...home };
  for (const m of items) {
    if (m.command === CMD.SPEED) { v = m.p2 || v; continue; }
    if (m.command === CMD.TAKEOFF) { time += m.alt / 2.5 + 4; continue; }
    const to = m.command === CMD.RTL ? home : m, d = distance(prev, to);
    dist += d; time += d / v;
    if (m.command === CMD.LOITER_TURNS) { const c = 2 * Math.PI * Math.abs(m.p3 || 60) * (m.p1 || 1); dist += c; time += c / v; }
    if (m.command === CMD.LOITER_TIME) { time += m.p1; dist += m.p1 * v; }
    if (m.command === CMD.RTL || m.command === CMD.LAND) time += 45;
    prev = to;
  }
  return { distance: dist, time };
}

/**
 * Camera survey: parallel passes over a polygon.
 * camera: { hfov, vfov } in degrees; overlap fractions 0..0.95; altAgl above mean ground.
 */
export function surveyGrid(polygon, { alt = 80, angle = 0, sideOverlap = 0.65, frontOverlap = 0.75, hfov = 64, vfov = 50, turnout = 30, turnDiameter = 0 } = {}) {
  if (polygon.length < 3) return { points: [], spacing: 0, photos: 0, footprint: [0, 0] };
  const o = polygon[0], f = new LocalFrame(o.lat, o.lon), a = angle * D2R, ca = Math.cos(a), sa = Math.sin(a);
  // u runs along the passes (heading = angle), v across them
  const P = polygon.map((p) => { const [n, e] = f.toNE(p.lat, p.lon); return [n * ca + e * sa, -n * sa + e * ca]; });
  const wide = 2 * alt * Math.tan(hfov * D2R / 2), tall = 2 * alt * Math.tan(vfov * D2R / 2);
  let spacing = wide * (1 - clamp(sideOverlap, 0, 0.95));
  const v0 = Math.min(...P.map((p) => p[1])), v1 = Math.max(...P.map((p) => p[1]));
  const lines = Math.max(1, Math.ceil((v1 - v0) / spacing));
  if (lines > 200) return { points: [], spacing, photos: 0, footprint: [wide, tall], tooMany: lines };
  const pitch = (v1 - v0) / lines, points = []; let photos = 0, flip = false;
  // A plane cannot turn into the next lane when lanes are closer than its turning circle, so it flies them interleaved: 1, 4, 2, 5, 3, 6.
  const skip = Math.min(Math.ceil(turnDiameter / pitch) + 1, Math.ceil(lines / 2)), order = [];
  if (pitch >= turnDiameter || skip < 2) for (let i = 0; i < lines; i++) order.push(i);
  else for (let b = 0; b < lines; b += 2 * skip) for (let i = 0; i < skip; i++) for (const k of [b + i, b + i + skip]) if (k < lines) order.push(k);
  for (const i of order) {
    const v = v0 + pitch * (i + 0.5), xs = [];
    for (let k = 0; k < P.length; k++) {
      const [ua, va] = P[k], [ub, vb] = P[(k + 1) % P.length];
      if ((va <= v) !== (vb <= v)) xs.push(ua + (v - va) / (vb - va) * (ub - ua));
    }
    xs.sort((x, y) => x - y);
    for (let k = 0; k + 1 < xs.length; k += 2) {
      let s = [xs[k] - turnout, xs[k + 1] + turnout];
      photos += Math.ceil((xs[k + 1] - xs[k]) / (tall * (1 - clamp(frontOverlap, 0, 0.95)))) + 1;
      if (flip) s.reverse();
      flip = !flip;
      for (const u of s) { const [lat, lon] = f.toLL(u * ca - v * sa, u * sa + v * ca); points.push({ lat, lon }); }
    }
  }
  return { points, spacing: pitch, photos, footprint: [wide, tall], lines };
}

/** QGC WPL 110, the text format Mission Planner and QGroundControl read. Line 0 is home. */
export function toWaypointFile(items, home) {
  const row = (seq, cur, frame, m) => [seq, cur, frame, m.command, m.p1 || 0, m.p2 || 0, m.p3 || 0, m.p4 || 0, (m.lat || 0).toFixed(8), (m.lon || 0).toFixed(8), (m.alt || 0).toFixed(3), 1].join('\t');
  return ['QGC WPL 110', row(0, 1, 0, item(16, { lat: home.lat, lon: home.lon, alt: home.alt || 0 })), ...items.map((m, i) => row(i + 1, 0, 3, m))].join('\n') + '\n';
}
export function fromWaypointFile(text) {
  const lines = text.split(/\r?\n/).filter((l) => l.trim());
  if (!/^QGC WPL \d+/.test(lines[0] || '')) throw new Error('This is not a waypoint file. The first line should read "QGC WPL 110".');
  const items = []; let home = null; const skipped = [];
  for (const l of lines.slice(1)) {
    const c = l.trim().split(/\s+/).map(Number);
    if (c.length < 11 || c.some((v) => !Number.isFinite(v))) throw new Error(`Line ${items.length + 2} of the file is damaged.`);
    const m = item(c[3], { p1: c[4], p2: c[5], p3: c[6], p4: c[7], lat: c[8], lon: c[9], alt: c[10] });
    if (c[0] === 0) { home = { lat: m.lat, lon: m.lon, alt: m.alt }; continue; }
    if (!CMD_NAME[m.command]) { skipped.push(m.command); continue; }
    if (c[2] === 0 && home && HAS_ALT.has(m.command)) m.alt -= home.alt; // absolute altitude to above-home
    items.push(m);
  }
  return { items, home, skipped };
}

/** Ready-made missions around a site. */
export function template(name, home, kind = 'plane', terrain = null) {
  const f = new LocalFrame(home.lat, home.lon), at = (n, e) => { const [lat, lon] = f.toLL(n, e); return { lat, lon }; };
  const lift = (items) => { // raise each leg clear of the ground beneath it
    if (terrain) for (let k = 0; k < 4; k++) { const { samples, homeAlt } = profile(items, home, terrain, 25); for (const s of samples) { const m = items[s.index]; if (m && HAS_POSITION.has(m.command) && s.ground !== null && distance(s, home) > 200 && s.path - s.ground < 40) { const up = Math.ceil((s.ground - homeAlt + 45) / 5) * 5; for (const q of [m, items[s.index - 1]]) if (q && HAS_POSITION.has(q.command)) q.alt = Math.max(q.alt, up); } } }
    return items;
  };
  if (name === 'circuit') return lift([item(22, { alt: 50 }), item(16, { ...at(280, 0), alt: 60 }), item(16, { ...at(280, -420), alt: 70 }), item(16, { ...at(-280, -420), alt: 70 }), item(16, { ...at(-280, 160), alt: 60 }), item(20)]);
  return [item(22, { alt: 50 }), item(16, { ...at(150, 100), alt: 60 }), item(20)];
}
export { clamp };
