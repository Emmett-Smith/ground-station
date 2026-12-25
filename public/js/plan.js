// The mission being edited. Kept in this browser per site; the vehicle only gets it on upload.
import { S, on, emit, post } from './store.js';
import { item, CMD, HAS_POSITION, checkMission, estimate, template, surveyGrid } from '/shared/mission.js';
import { distance } from '/shared/geo.js';

export const P = { items: [], sel: -1, tool: null, survey: null, undo: [] };
let siteId = null;
const key = () => `mission:${siteId}`;
export const kind = () => (S.snap?.source.kind === 'sim' ? S.snap.source.vehicle : S.snap?.v.kind) ?? 'plane';
export const cruise = () => (kind() === 'plane' ? 15 : 8);
export function changed() { try { localStorage.setItem(key(), JSON.stringify(P.items)); } catch { /* private window: the plan just is not remembered */ } emit('plan'); }
export function edit(f) { P.undo.push(JSON.stringify(P.items)); if (P.undo.length > 60) P.undo.shift(); f(P.items); P.sel = Math.min(P.sel, P.items.length - 1); changed(); }
export function undo() { const u = P.undo.pop(); if (u) { P.items = JSON.parse(u); P.sel = -1; changed(); } }
on('site', () => { if (siteId === S.site.id) return; siteId = S.site.id; let a = null; try { a = JSON.parse(localStorage.getItem(key())); } catch { /* unreadable: start from the example */ } P.items = Array.isArray(a) && a.length ? a : template('circuit', S.site.home, kind(), S.terrain); P.sel = -1; P.survey = null; P.tool = null; P.undo = []; emit('plan'); });

const lastAlt = () => { for (let i = P.items.length - 1; i >= 0; i--) if (HAS_POSITION.has(P.items[i].command) && P.items[i].command !== CMD.LAND) return P.items[i].alt; return P.items.find((m) => m.command === CMD.TAKEOFF)?.alt ?? 60; };
/** Add a waypoint, before a closing return or landing, with room above the ground there. */
export function addWaypoint(lat, lon) {
  edit((a) => { if (!a.length) a.push(item(CMD.TAKEOFF, { alt: 50 })); const g = S.terrain?.at(lat, lon), need = g === null || g === undefined ? 0 : Math.ceil((g - S.terrain.homeAlt + 40) / 5) * 5, m = item(CMD.WAYPOINT, { lat, lon, alt: Math.max(lastAlt(), need) }); let i = a.length; const l = a[i - 1]; if (l && (l.command === CMD.RTL || l.command === CMD.LAND)) i--; a.splice(i, 0, m); P.sel = i; });
}
export const checks = () => checkMission(P.items, { home: S.site?.home, terrain: S.terrain, kind: kind(), fence: S.limits.fenceRadius ? { radius: S.limits.fenceRadius, maxAlt: S.limits.fenceAlt } : null });
export const estimateNow = () => estimate(P.items, S.site.home, { speed: cruise() });
const near = (a, b, e) => Math.abs((a ?? 0) - (b ?? 0)) < e;
/** True when the vehicle holds exactly this plan. */
export function uploaded() { const v = S.vehicleMission; return P.items.length > 0 && v.length === P.items.length && P.items.every((m, i) => { const w = v[i]; return w.command === m.command && (!HAS_POSITION.has(m.command) || (near(m.lat, w.lat, 2e-7) && near(m.lon, w.lon, 2e-7))) && near(m.alt, w.alt, 0.01) && near(m.p1, w.p1, 0.01) && near(m.p2, w.p2, 0.01) && near(m.p3, w.p3, 0.01); }); }
export const upload = () => post('mission', { items: P.items });

export function surveyResult() { const s = P.survey; return s && s.polygon.length > 2 ? surveyGrid(s.polygon, { ...s, turnout: kind() === 'plane' ? 60 : 5, turnDiameter: kind() === 'plane' ? 62 : 0 }) : null; }
/** Turn the survey area into waypoints, each kept at the chosen height above the ground beneath it. */
export function applySurvey() {
  const r = surveyResult(); if (!r?.points.length) return; const s = P.survey;
  if (r.points.length > 480) throw new Error('This area needs more than 480 waypoints. Fly higher, lower the overlap, or draw a smaller area.');
  edit((a) => { a.length = 0; a.push(item(CMD.TAKEOFF, { alt: 50 })); const pts = r.points.map((p) => ({ ...p, alt: Math.round((S.terrain?.at(p.lat, p.lon) ?? S.terrain?.homeAlt ?? 0) - (S.terrain?.homeAlt ?? 0) + s.alt) })); // height above home
    // between the ends of a pass, clear whatever is higher
    for (let i = 0; i + 1 < pts.length; i += 2) { const [p, q] = [pts[i], pts[i + 1]], n = Math.ceil(distance(p, q) / 40); let up = 0; for (let k = 1; k < n; k++) { const t = k / n, g = S.terrain?.at(p.lat + (q.lat - p.lat) * t, p.lon + (q.lon - p.lon) * t); if (g !== null && g !== undefined) up = Math.max(up, g - S.terrain.homeAlt + s.alt * 0.7 - (p.alt + (q.alt - p.alt) * t)); } p.alt = Math.max(20, Math.round(p.alt + up)); q.alt = Math.max(20, Math.round(q.alt + up)); }
    a.push(...pts.map((p) => item(CMD.WAYPOINT, p)), item(CMD.RTL)); });
  P.survey = null; P.tool = null; P.sel = -1; emit('plan');
}
