// Alert rules. Each condition must hold for `hold` seconds to raise and be clear for `clear` seconds to lower.
import { LocalFrame, distance, D2R } from '../../shared/geo.js';

export const DEFAULT_LIMITS = { batteryLow: 30, batteryCritical: 18, maxAgl: 122, fenceRadius: 2000, fenceAlt: 250, stallSpeed: 9.5, bank: 55, minClearance: 15, lookahead: 14 };
export const LEVELS = ['warning', 'caution', 'advisory'];

/** Seconds until the current flight path meets rising ground (within 5 m), or null. */
export function terrainAhead(s, terrain, horizon) {
  if (!terrain || s.lat === null || s.alt === null) return null;
  const f = new LocalFrame(s.lat, s.lon);
  for (let t = 0; t <= horizon; t += 0.5) {
    const [la, lo] = f.toLL(s.vn * t, s.ve * t), g = terrain.at(la, lo);
    if (g !== null && s.alt - s.vd * t < g + 5) return t;
  }
  return null;
}

export class AlertEngine {
  constructor() { this.limits = { ...DEFAULT_LIMITS }; this.reset(); }
  reset() { this.active = new Map(); this.pending = new Map(); this.log = []; this.nextId = 1; }
  note(level, text, t, key = null) { const e = { id: this.nextId++, level, text, t, key }; this.log.push(e); if (this.log.length > 400) this.log.shift(); return e; }
  event(ev, t) {
    if (ev.type === 'text') this.note(ev.severity <= 2 ? 'warning' : ev.severity <= 4 ? 'caution' : 'advisory', ev.text, t);
    if (ev.type === 'mode') this.note('advisory', `Mode changed to ${ev.mode}`, t);
  }
  rules(s, t, terrain, live) {
    const L = this.limits, air = s.armed && (s.relAlt ?? 0) > 3, agl = this.agl = terrain && s.lat !== null ? (() => { const g = terrain.at(s.lat, s.lon); return g === null ? null : s.alt - g; })() : null;
    const quiet = s.lastHeartbeat !== null && t - s.lastHeartbeat, linkLost = live && s.lastHeartbeat !== null && quiet > 3.5;
    const nearHome = s.home && s.lat !== null && distance(s, s.home) < 350, landing = ['Return', 'Land'].includes(s.mode) || nearHome;
    // the climb and approach near the field are meant to be low, so terrain alerts there need a real descent into it
    const tti = air && !linkLost ? terrainAhead(s, terrain, landing ? 3 : L.lookahead) : null; this.tti = tti;
    const vulnerable = air && !linkLost;
    return [
      ['link', 'warning', linkLost, `No telemetry for ${Math.floor(quiet || 0)} s`, 0, 0.5],
      ['terrain', 'warning', tti !== null && !(landing && s.vd < 3.5) && (s.vd > -1.5 || tti < 5), `Terrain ahead, ${Math.max(0, Math.round(tti ?? 0))} s. Climb`, 0.4, 2],
      ['battery-critical', 'warning', s.battery !== null && s.battery <= L.batteryCritical, `Battery critical, ${s.battery}%. Land now`, 2, 3],
      ['stall', 'warning', vulnerable && s.kind === 'plane' && s.airspeed !== null && s.airspeed < L.stallSpeed && (agl ?? s.relAlt) > 4, `Airspeed low, ${s.airspeed?.toFixed(1)} m/s`, 0.8, 1.5],
      ['fence', 'warning', vulnerable && s.home && (distance(s, s.home) > L.fenceRadius || s.relAlt > L.fenceAlt), s.relAlt > L.fenceAlt ? `Above the ${L.fenceAlt} m fence ceiling` : `Outside the ${L.fenceRadius} m fence`, 0.5, 2],
      ['gps', 'warning', s.fix !== null && s.fix < 3 && !linkLost, 'GPS position lost', 1, 2],
      ['battery-low', 'caution', s.battery !== null && s.battery <= L.batteryLow && s.battery > L.batteryCritical, `Battery low, ${s.battery}%`, 2, 3],
      ['agl', 'caution', vulnerable && agl !== null && agl > L.maxAgl, `${Math.round(agl ?? 0)} m above ground, over the ${L.maxAgl} m limit`, 1.5, 2],
      ['clearance', 'caution', vulnerable && !landing && agl !== null && agl < L.minClearance && s.vd > -1.5, `Only ${Math.round(agl ?? 0)} m above ground`, 1, 2],
      ['bank', 'caution', vulnerable && Math.abs(s.roll ?? 0) > L.bank, `Bank angle ${Math.round(Math.abs(s.roll ?? 0))}°`, 0.7, 1],
      ['nav', 'caution', vulnerable && s.hacc !== null && s.hacc > 12, `Position uncertain, ±${Math.round(s.hacc ?? 0)} m`, 1, 3],
      ['airspeed-sensor', 'caution', !!s.sensors && !linkLost && !!(s.sensors.enabled & 0x10) && !(s.sensors.health & 0x10), 'Airspeed sensor unhealthy', 1, 2],
      ['sats', 'caution', s.fix >= 3 && s.sats !== null && s.sats < 7 && !linkLost, `Only ${s.sats} satellites`, 3, 3],
      ['wind', 'advisory', vulnerable && s.wind && s.wind.speed > 9, `Strong wind, ${s.wind?.speed.toFixed(0)} m/s`, 4, 10],
    ];
  }
  update(s, t, terrain, live = true) {
    const fired = [];
    for (const [key, level, on, text, hold, clear] of this.rules(s, t, terrain, live)) {
      const a = this.active.get(key), p = this.pending.get(key);
      if (!!on === !!a) { this.pending.delete(key); if (a) a.text = text; continue; }
      if (!p) { this.pending.set(key, t); if ((on ? hold : clear) > 0) continue; }
      if (t - (p ?? t) < (on ? hold : clear)) continue;
      this.pending.delete(key);
      if (on) { const e = this.note(level, text, t, key); this.active.set(key, { key, level, text, t, id: e.id, seen: false }); fired.push(e); }
      else { this.active.delete(key); }
    }
    return fired;
  }
  acknowledge(key) { if (key) { const a = this.active.get(key); if (a) a.seen = true; } else for (const a of this.active.values()) a.seen = true; }
  list() { return [...this.active.values()].sort((a, b) => LEVELS.indexOf(a.level) - LEVELS.indexOf(b.level) || a.t - b.t); }
}
export { D2R };
