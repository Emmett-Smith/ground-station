// .tlog files: each MAVLink frame preceded by an 8-byte big-endian timestamp in microseconds.
// The same format Mission Planner, QGroundControl and MAVProxy use.
import { createWriteStream, readFileSync, statSync } from 'node:fs';
import { frameLength, decodeFrame } from '../mavlink/codec.js';
import { VehicleState } from './vehicle-state.js';
import { AlertEngine } from './alerts.js';

export class Recorder {
  constructor(path) { this.path = path; this.stream = createWriteStream(path, { flags: 'wx' }); this.stream.on('error', (e) => { this.error = e.message; }); this.bytes = 0; this.frames = 0; }
  write(frame, epochMs) { if (this.error) return; const h = Buffer.alloc(8); h.writeBigUInt64BE(BigInt(Math.round(epochMs * 1000))); this.stream.write(h); this.stream.write(frame); this.bytes += frame.length + 8; this.frames++; }
  close() { return new Promise((r) => this.stream.end(r)); }
}

/** Index a log: valid frames with their times. Skips damaged stretches. */
export function readTlog(buf) {
  const frames = []; let i = 0, skipped = 0, last = -Infinity;
  while (i + 8 < buf.length) {
    const n = frameLength(buf, i + 8);
    if (n > 0 && i + 8 + n <= buf.length) {
      const us = buf.readBigUInt64BE(i), t = Number(us) / 1e6, m = t > 0 && t < 1e11 ? decodeFrame(buf, i + 8, n) : null;
      if (m?.known) { if (t < last) { if (last - t > 5) frames.reordered = true; } else last = t; frames.push({ t, m }); i += 8 + n; continue; }
      if (m && i + 8 + n + 8 < buf.length && frameLength(buf, i + 16 + n) !== 0) { i += 8 + n; continue; } // message type not in our dialect
    }
    i++; skipped++;
  }
  if (frames.reordered) frames.sort((a, b) => a.t - b.t);
  frames.skipped = skipped; return frames;
}
export function loadTlog(path) {
  const { size } = statSync(path); if (size > 400e6) throw new Error('This log is over 400 MB, more than this app will load.');
  const frames = readTlog(readFileSync(path)); if (!frames.length) throw new Error('No MAVLink messages found in this file. It should be a .tlog.');
  return frames;
}

/** Whole-flight statistics, a plottable series and the event list. */
export function analyse(frames, terrainFor, limits) {
  const st = new VehicleState(), al = new AlertEngine(); if (limits) al.limits = { ...al.limits, ...limits };
  const t0 = frames[0].t, dur = frames[frames.length - 1].t - t0, dt = Math.max(0.5, dur / 700), series = []; let next = 0, nextAl = 0, terrain, minAgl = Infinity, armedAt = null, airTime = 0, lastT = null, maxAgl = 0, maxAlt = 0, maxV = 0, dist = 0, mah0 = null, b0 = null, prev = null, modes = [];
  for (const { t: abs, m } of frames) {
    const t = abs - t0; for (const e of st.apply(m, t)) { al.event(e, t); if (e.type === 'mode') modes.push({ t, mode: e.mode }); } const s = st.s;
    if (t >= nextAl) {
      nextAl = t + 0.25; if (terrain === undefined && s.lat !== null) terrain = terrainFor(s.lat, s.lon) ?? null; al.update(s, t, terrain ?? null, true);
      const flying = s.armed && (s.relAlt ?? 0) > 2; if (flying && lastT !== null) airTime += Math.min(1, t - lastT); lastT = t;
      if (s.armed) { maxAlt = Math.max(maxAlt, s.relAlt ?? 0); maxV = Math.max(maxV, s.groundspeed ?? 0); if (al.agl !== null) { maxAgl = Math.max(maxAgl, al.agl); if (flying) minAgl = Math.min(minAgl, al.agl); } if (prev && prev.lat !== s.lat) dist = s.distance; prev = { lat: s.lat }; }
      mah0 ??= s.mah; b0 ??= s.battery;
    }
    if (t >= next && s.lat !== null) { next = t + dt; series.push({ t: +t.toFixed(2), alt: s.relAlt, ground: terrain && s.home ? +((terrain.at(s.lat, s.lon) ?? NaN) - s.home.alt).toFixed(1) || null : null, v: s.airspeed ?? s.groundspeed, gs: s.groundspeed, batt: s.battery, volts: s.volts, climb: s.climb, amps: s.amps, lat: s.lat, lon: s.lon }); }
  }
  const s = st.s;
  return { start: t0 * 1000, duration: dur, messages: frames.length, skipped: frames.skipped ?? 0, kind: s.kind, airTime, distance: dist, maxAlt, maxAgl: terrain ? maxAgl : null, maxSpeed: maxV, mah: s.mah !== null && mah0 !== null ? s.mah - mah0 : null, batteryUsed: b0 !== null && s.battery !== null ? b0 - s.battery : null, warnings: al.log.filter((e) => e.level === 'warning').length, events: al.log.slice(-300), modes, series };
}
export function toCsv(a) { const k = ['t', 'lat', 'lon', 'alt', 'ground', 'v', 'gs', 'climb', 'volts', 'amps', 'batt'], h = ['time_s', 'lat', 'lon', 'alt_above_home_m', 'ground_above_home_m', 'airspeed_mps', 'groundspeed_mps', 'climb_mps', 'volts', 'amps', 'battery_pct']; return [h.join(','), ...a.series.map((r) => k.map((x) => r[x] ?? '').join(','))].join('\n') + '\n'; }
export function toKml(a, name) { const esc = (s) => s.replace(/[<>&]/g, (c) => ({ '<': '&lt;', '>': '&gt;', '&': '&amp;' }[c])); return `<?xml version="1.0" encoding="UTF-8"?>\n<kml xmlns="http://www.opengis.net/kml/2.2"><Document><name>${esc(name)}</name><Placemark><name>${esc(name)}</name><Style><LineStyle><color>ff7a1fb5</color><width>3</width></LineStyle></Style><LineString><altitudeMode>relativeToGround</altitudeMode><coordinates>${a.series.map((r) => `${r.lon},${r.lat},${Math.max(0, (r.alt ?? 0) - (r.ground ?? 0)).toFixed(1)}`).join(' ')}</coordinates></LineString></Placemark></Document></kml>\n`; }
