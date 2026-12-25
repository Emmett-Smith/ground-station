// Live data from the server, plus small DOM helpers used everywhere.
import { wrap360 } from '/shared/geo.js';
import { Terrain } from '/shared/terrain.js';

export const S = { snap: null, track: [], log: [], vehicleMission: [], limits: {}, settings: {}, sites: [], connected: false, terrain: null, site: null };
const subs = new Map();
export const on = (e, f) => { if (!subs.has(e)) subs.set(e, new Set()); subs.get(e).add(f); return () => subs.get(e).delete(f); };
export const emit = (e, d) => subs.get(e)?.forEach((f) => { try { f(d); } catch (x) { console.error(x); } });

export async function post(path, data = {}) {
  let r; try { r = await fetch(`/api/${path}`, { method: 'POST', headers: { 'content-type': 'application/json' }, body: JSON.stringify(data) }); } catch { throw new Error('The ground station server is not running. Start it again, then reload.'); }
  const j = await r.json().catch(() => ({})); if (!r.ok) throw new Error(j.error ?? 'The request failed.'); return j;
}
export async function get(path) { const r = await fetch(`/api/${path}`), j = await r.json(); if (!r.ok) throw new Error(j.error ?? 'The request failed.'); return j; }
/** Run an action from a click: report failure in a toast instead of losing it. */
export const act = (f) => async (...a) => { try { return await f(...a); } catch (e) { toast(e.message, true); } };
export function toast(text, bad) { const d = h('div', { class: bad ? 'bad' : '' }, text); document.getElementById('toasts').append(d); setTimeout(() => d.remove(), bad ? 6000 : 3200); }

export function h(tag, props = {}, ...kids) {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(props ?? {})) { if (v === undefined || v === null || v === false) continue; if (k.startsWith('on')) e.addEventListener(k.slice(2), v); else if (k === 'class') e.className = v; else if (k === 'style') e.style.cssText = v; else if (k in e && k !== 'list') e[k] = v; else e.setAttribute(k, v); }
  e.append(...kids.flat(9).filter((c) => c !== null && c !== undefined && c !== false)); return e;
}
export const fmtTime = (s) => { s = Math.max(0, Math.round(s || 0)); const m = Math.floor(s / 60) % 60, hr = Math.floor(s / 3600); return `${hr ? hr + ':' + String(m).padStart(2, '0') : m}:${String(s % 60).padStart(2, '0')}`; };
export const fmtDist = (m) => (m === null || m === undefined ? '–' : m >= 1000 ? `${(m / 1000).toFixed(2)} km` : `${Math.round(m)} m`);
export const num = (v, d = 0, unit = '') => (v === null || v === undefined || Number.isNaN(v) ? '–' : `${(v.toFixed(d) * 1 === 0 ? (0).toFixed(d) : v.toFixed(d))}${unit}`);

/** Size a canvas to its box at device resolution (capped at 2x) and return a context in CSS pixels. */
export function fit(c) { const r = Math.min(2, devicePixelRatio || 1), w = c.clientWidth, ht = c.clientHeight; if (c.width !== Math.round(w * r) || c.height !== Math.round(ht * r)) { c.width = Math.round(w * r); c.height = Math.round(ht * r); } const g = c.getContext('2d'); g.setTransform(r, 0, 0, r, 0, 0); return [g, w, ht]; }

async function loadSite(id) {
  if (S.site?.id === id) return; const site = S.sites.find((s) => s.id === id); if (!site) return; S.site = site;
  const b = await (await fetch(`/sites/${id}/dem.bin`)).arrayBuffer(); if (S.site.id !== id) return; S.terrain = new Terrain(site, new Int16Array(b)); emit('site');
}

// Telemetry arrives in steps; draw slightly in the past and blend between the last two samples.
const samples = [];
const lerpA = (a, b, k) => wrap360(a + ((((b - a) % 360) + 540) % 360 - 180) * k);
export function pose() {
  const n = samples.length; if (!n) return null; const now = performance.now() - 90; let i = n - 1; while (i > 0 && samples[i].at > now) i--;
  const a = samples[i], b = samples[i + 1]; if (!b) return a.v; const k = Math.min(1, Math.max(0, (now - a.at) / Math.max(1, b.at - a.at))), A = a.v, B = b.v, o = { ...B }; if (A.lat === null || B.lat === null || Math.abs(A.lat - B.lat) > 0.01) return B;
  for (const f of ['lat', 'lon', 'alt', 'relAlt', 'pitch', 'airspeed', 'groundspeed', 'climb', 'navPitch', 'navRoll', 'vn', 've', 'vd']) if (A[f] !== null && B[f] !== null) o[f] = A[f] + (B[f] - A[f]) * k;
  o.yaw = lerpA(A.yaw, B.yaw, k); o.heading = lerpA(A.heading ?? 0, B.heading ?? 0, k); o.roll = ((lerpA(A.roll, B.roll, k) + 180) % 360) - 180; if (A.servo && B.servo) o.servo = A.servo.map((v, j) => v + (B.servo[j] - v) * k); return o;
}
let es, seen = 0;
export function connect() {
  es = new EventSource('/api/stream');
  es.addEventListener('sync', (e) => { const d = JSON.parse(e.data); Object.assign(S, { track: d.track, log: d.log, vehicleMission: d.mission, limits: d.limits, settings: d.settings, sites: d.sites }); samples.length = 0; emit('sync'); emit('mission'); emit('log'); });
  es.addEventListener('state', (e) => {
    const d = JSON.parse(e.data), was = S.snap; S.snap = d; seen = performance.now(); if (!S.connected) { S.connected = true; emit('connection'); }
    samples.push({ at: performance.now(), v: d.v }); if (samples.length > 6) samples.shift();
    if (d.pts.length) { S.track.push(...d.pts); if (S.track.length > 7000) S.track.splice(0, S.track.length - 6500); }
    if (d.log.length) { S.log.push(...d.log); if (S.log.length > 400) S.log.splice(0, S.log.length - 400); emit('log', d.log); }
    if (d.mission) { S.vehicleMission = d.mission; emit('mission'); }
    if (S.site?.id !== d.site) loadSite(d.site); if (was?.source.kind !== d.source.kind || was?.source.name !== d.source.name || was?.source.vehicle !== d.source.vehicle) emit('source'); emit('state', d);
  });
  setInterval(() => { if (S.connected && performance.now() - seen > 2500) { S.connected = false; emit('connection'); } }, 1000);
}
export const readOnly = () => S.snap?.source.kind !== 'sim';
