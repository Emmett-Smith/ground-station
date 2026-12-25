// The ground station: routes one telemetry source through parser, vehicle state, alerts and recorder.
import { mkdirSync, readdirSync, statSync, existsSync, readFileSync, writeFileSync, unlinkSync } from 'node:fs';
import { join, basename } from 'node:path';
import { Parser, encode, enums } from '../mavlink/codec.js';
import { VehicleState } from './vehicle-state.js';
import { AlertEngine, DEFAULT_LIMITS } from './alerts.js';
import { Recorder, loadTlog, analyse, toCsv, toKml } from './tlog.js';
import { SimSource, ReplaySource, ListenSource } from './sources.js';
import { loadTerrain, listSites } from '../site.js';
import { CMD_NAME, HAS_POSITION, checkMission } from '../../shared/mission.js';

export class UserError extends Error {}
const pad = (n) => String(n).padStart(2, '0');
const RESULT = { 0: 'accepted', 1: 'temporarily rejected', 2: 'refused', 3: 'not supported', 4: 'failed' };
const SIM_MODES = { plane: { FBWA: 5, AUTO: 10, RTL: 11, LOITER: 12, GUIDED: 15 }, quad: { AUTO: 3, GUIDED: 4, LOITER: 5, RTL: 6, LAND: 9 } };

export class Station {
  constructor({ flightsDir, samplesDir = null, settingsPath = null, clock = () => performance.now() / 1000 }) {
    this.flightsDir = flightsDir; this.samplesDir = samplesDir; this.settingsPath = settingsPath; this.clock = clock; mkdirSync(flightsDir, { recursive: true });
    this.settings = { site: 'stanford', vehicle: 'plane', wind: { speed: 3, from: 290, gust: 0.8 }, limits: {}, autoRecord: true, onlineImagery: false };
    if (settingsPath && existsSync(settingsPath)) try { Object.assign(this.settings, JSON.parse(readFileSync(settingsPath, 'utf8'))); } catch { /* a damaged settings file falls back to defaults */ }
    if (!listSites().some((s) => s.id === this.settings.site)) this.settings.site = 'stanford';
    this.state = new VehicleState(); this.alerts = new AlertEngine(); this.alerts.limits = { ...DEFAULT_LIMITS, ...this.settings.limits };
    this.parser = new Parser(); this.txSeq = 0; this.waiting = []; this.recorder = null; this.stopAt = null; this.epochId = 0; this.analysis = new Map(); this.lastAlert = -9; this.lastBeat = -9;
    this.useSim();
  }
  saveSettings() { if (this.settingsPath) try { writeFileSync(this.settingsPath, JSON.stringify(this.settings, null, 2)); } catch { /* not worth failing a command over */ } }

  // ---- sources ----
  swap(make) { this.stopRecording(); this.source?.close(); for (const w of this.waiting.splice(0)) w.fail(new UserError('The telemetry source changed.')); this.upload = null; this.clear(); this.source = null; this.source = make(); }
  clear() { this.parser = new Parser(); this.state.reset(); this.alerts.reset(); this.lastAlert = -9; this.lastBeat = -9; this.epochId++; }
  useSim({ vehicle, site } = {}) {
    if (vehicle && !SIM_MODES[vehicle]) throw new UserError('Choose a plane or a quad.');
    if (site && !listSites().some((s) => s.id === site)) throw new UserError('That site is not installed.');
    if (vehicle) this.settings.vehicle = vehicle; if (site) this.settings.site = site;
    this.terrain = loadTerrain(this.settings.site); this.swap(() => new SimSource({ vehicle: this.settings.vehicle, terrain: this.terrain, wind: this.settings.wind, onBytes: (b, t) => this.ingest(b, t) })); this.source.tick(0.1); this.saveSettings();
  }
  useReplay(name) {
    const frames = loadTlog(this.flightPath(name)); this.terrain = this.terrainFor(frames) ?? this.terrain;
    this.swap(() => new ReplaySource({ name, frames, feed: (m, t) => { this.apply(m, t); if (t - this.lastAlert >= 0.2) this.runAlerts(t); }, onSeek: () => this.clear() })); this.source.seek(0.5);
  }
  useListen(port = 14550) {
    port = +port; if (!(Number.isInteger(port) && port > 1023 && port < 65536)) throw new UserError('Use a port from 1024 to 65535.');
    this.swap(() => new ListenSource({ port, onBytes: (b, t) => this.ingest(b, t) }));
  }
  terrainAt(lat, lon) { for (const s of listSites()) { const t = loadTerrain(s.id); if (t.contains(lat, lon)) return t; } return null; }
  terrainFor(frames) { const m = frames.find((f) => f.m.name === 'GLOBAL_POSITION_INT' && f.m.fields.lat); return m ? this.terrainAt(m.m.fields.lat / 1e7, m.m.fields.lon / 1e7) : null; }

  // ---- telemetry in ----
  ingest(bytes, t) { for (const m of this.parser.push(bytes)) {
    const had = this.recorder, at = this.source ? this.source.epochMs(t) : Date.now(); had?.write(m.raw, at); this.apply(m, t);
    if (!had && this.recorder) this.recorder.write(m.raw, at); // the heartbeat that started the recording belongs in it
  } }
  apply(m, t) {
    for (const e of this.state.apply(m, t)) {
      this.alerts.event(e, t);
      if (e.type === 'armed' && this.source?.kind !== 'replay') { this.stopAt = null; if (this.settings.autoRecord) this.startRecording(true); }
      if (e.type === 'disarmed' && this.recorder?.auto) this.stopAt = t + 3;
      if (e.type === 'ack') this.settle((w) => w.command === e.command, e);
      if (e.type === 'MISSION_REQUEST_INT' || e.type === 'MISSION_REQUEST') this.sendItem(e.f.seq);
      if (e.type === 'MISSION_ACK') this.settle((w) => w.command === 'mission', { result: e.f.type });
    }
  }
  settle(match, e) { const i = this.waiting.findIndex(match); if (i >= 0) this.waiting.splice(i, 1)[0].ok(e); }
  runAlerts(t) { this.lastAlert = t; this.alerts.update(this.state.s, t, this.terrain, this.source.kind !== 'replay'); }
  /** Call often with elapsed wall seconds. */
  tick(dt) {
    const s = this.source; s.tick(dt); const t = s.t;
    if (s.kind === 'sim' && t - this.lastBeat >= 1) { this.lastBeat = t; this.transmit('HEARTBEAT', { type: 6, autopilot: 8, base_mode: 0, custom_mode: 0, system_status: 4, mavlink_version: 3 }); }
    if (s.kind !== 'replay' && t - this.lastAlert >= 0.1) this.runAlerts(t);
    if (this.stopAt !== null && t >= this.stopAt) this.stopRecording();
    const now = this.clock(); for (const w of [...this.waiting]) if (now > w.deadline) { this.waiting.splice(this.waiting.indexOf(w), 1); w.fail(new UserError('The vehicle did not reply. Check the telemetry link.')); }
  }

  // ---- telemetry out: simulator only ----
  transmit(name, fields) {
    if (!(this.source instanceof SimSource)) throw new UserError('Commands only work with the built-in simulator. This view is read-only.');
    const b = encode(name, fields, { seq: this.txSeq, sysid: 255, compid: 190 }); this.txSeq = (this.txSeq + 1) & 255;
    if (this.recorder) this.recorder.write(b, this.source.epochMs()); if (name.startsWith('MISSION_ITEM_INT') || name === 'MISSION_COUNT') this.state.apply({ name, sysid: 255, compid: 190, id: 73, fields }, this.source.t);
    this.source.transmit(b);
  }
  expect(command, seconds = 1.5) { return new Promise((ok, fail) => this.waiting.push({ command, ok, fail, deadline: this.clock() + seconds })); }
  async commandLong(command, params = []) {
    if (!(this.source instanceof SimSource)) this.transmit(); // throws with the reason
    const p = this.expect(command), f = { target_system: 1, target_component: 1, command, confirmation: 0 }; for (let i = 0; i < 7; i++) f[`param${i + 1}`] = params[i] ?? 0;
    this.transmit('COMMAND_LONG', f); const r = await p; if (r.result !== 0) { const why = this.alerts.log.slice(-3).reverse().find((e) => /cannot|refused|no mission/i.test(e.text)); throw new UserError(why?.text ?? `The vehicle ${r.result === 3 ? 'does not support that' : RESULT[r.result] + ' the command'}.`); }
  }
  async command(c) {
    const kind = this.settings.vehicle, sim = this.source.kind === 'sim';
    switch (c.type) {
      case 'arm': return this.commandLong(400, [1]);
      case 'disarm': return this.commandLong(400, [0]);
      case 'mode': { const n = SIM_MODES[kind]?.[c.mode]; if (n === undefined) throw new UserError(`This vehicle has no ${c.mode} mode.`); return this.commandLong(176, [1, n]); }
      case 'start-mission': return this.commandLong(300);
      case 'takeoff': return this.commandLong(22, [0, 0, 0, 0, 0, 0, +c.alt || 30]);
      case 'speed': return this.commandLong(178, [0, +c.speed]);
      case 'goto': {
        if (!Number.isFinite(c.lat) || !Number.isFinite(c.lon) || !Number.isFinite(c.alt)) throw new UserError('That position is not valid.');
        if (sim && !this.source.vehicle.flying) throw new UserError('Take off before sending the vehicle somewhere.');
        await this.commandLong(176, [1, SIM_MODES[kind].GUIDED]);
        return this.transmit('SET_POSITION_TARGET_GLOBAL_INT', { target_system: 1, target_component: 1, coordinate_frame: 6, type_mask: 0x0ff8, lat_int: c.lat * 1e7, lon_int: c.lon * 1e7, alt: c.alt });
      }
      case 'set-item': return this.transmit('MISSION_SET_CURRENT', { target_system: 1, target_component: 1, seq: +c.seq });
      case 'stick': { const k = (v) => Math.round(Math.max(-1, Math.min(1, +v || 0)) * 1000); return this.transmit('MANUAL_CONTROL', { target: 1, x: k(c.x), y: k(c.y), z: Math.max(0, k(c.z)), r: k(c.r), buttons: 0 }); }
      default: throw new UserError('Unknown command.');
    }
  }
  async uploadMission(items) {
    if (!Array.isArray(items) || items.length > 499) throw new UserError('A mission can have up to 499 items.');
    const num = (v) => { v = +v; if (!Number.isFinite(v)) throw new UserError('The mission contains a value that is not a number.'); return v; };
    const clean = items.map((m) => { if (!CMD_NAME[m.command]) throw new UserError(`Command ${m.command} is not supported.`); return { command: m.command, lat: HAS_POSITION.has(m.command) ? num(m.lat) : 0, lon: HAS_POSITION.has(m.command) ? num(m.lon) : 0, alt: num(m.alt ?? 0), p1: num(m.p1 ?? 0), p2: num(m.p2 ?? 0), p3: num(m.p3 ?? 0), p4: num(m.p4 ?? 0) }; });
    if (!(this.source instanceof SimSource)) this.transmit();
    const home = this.terrain.site.home, stop = checkMission(clean, { home, terrain: this.terrain, kind: this.settings.vehicle, fence: { radius: this.alerts.limits.fenceRadius, maxAlt: this.alerts.limits.fenceAlt } }).find((c) => c.level === 'stop'); if (stop) throw new UserError(stop.text);
    this.upload = [{ command: 16, lat: home.lat, lon: home.lon, alt: this.terrain.homeAlt, p1: 0, p2: 0, p3: 0, p4: 0 }, ...clean];
    const done = this.expect('mission', 3); this.transmit('MISSION_COUNT', { target_system: 1, target_component: 1, count: this.upload.length, mission_type: 0 });
    const r = await done; this.upload = null; if (r.result !== 0) throw new UserError(`The vehicle rejected the mission (${(enums.MAV_MISSION_RESULT?.[r.result] ?? r.result)}).`);
  }
  sendItem(seq) { const m = this.upload?.[seq]; if (!m || this.source?.kind !== 'sim') return; this.transmit('MISSION_ITEM_INT', { target_system: 1, target_component: 1, seq, frame: seq ? 6 : 0, command: m.command, current: seq === 1 ? 1 : 0, autocontinue: 1, param1: m.p1, param2: m.p2, param3: m.p3, param4: m.p4, x: Math.round(m.lat * 1e7), y: Math.round(m.lon * 1e7), z: m.alt, mission_type: 0 }); }

  /** Simulator controls: things only a simulator can do. */
  sim(a) {
    const s = this.source; if (s.kind !== 'sim') throw new UserError('Switch to the simulator first.');
    if (a.rate !== undefined) { if (![1, 2, 4, 8].includes(+a.rate)) throw new UserError('Pick 1, 2, 4 or 8 times speed.'); s.rate = +a.rate; }
    if (a.paused !== undefined) s.paused = !!a.paused;
    if (a.wind) { s.vehicle.setWind({ ...s.vehicle.wind, ...a.wind }); this.settings.wind = s.vehicle.wind; this.saveSettings(); }
    if (a.fail) { if (!(a.fail in s.vehicle.fail)) throw new UserError('Unknown failure.'); s.vehicle.setFailure(a.fail, a.on); }
    if (a.battery !== undefined) s.vehicle.setBattery(+a.battery);
    if (a.reset) { this.stopRecording(); const m = s.vehicle.mission; s.vehicle.reset(); s.vehicle.mission = m; s.paused = false; const keep = new Map(this.state.mission); this.clear(); this.state.mission = keep; this.state.missionVersion = 1; s.tick(0.1); }
  }
  setLimits(l) { for (const [k, v] of Object.entries(l)) if (k in DEFAULT_LIMITS && Number.isFinite(+v) && +v >= 0) this.alerts.limits[k] = +v; this.settings.limits = { ...this.alerts.limits }; this.analysis.clear(); this.saveSettings(); }

  // ---- flights ----
  startRecording(auto = false) {
    if (this.recorder) return; if (this.source?.kind === 'replay') throw new UserError('A replay is already a recording.');
    const d = new Date(), base = `${d.getFullYear()}-${pad(d.getMonth() + 1)}-${pad(d.getDate())}_${pad(d.getHours())}-${pad(d.getMinutes())}-${pad(d.getSeconds())}_${this.source?.kind === 'listen' ? 'live' : 'sim-' + this.settings.vehicle}`; let name = `${base}.tlog`;
    for (let i = 2; existsSync(join(this.flightsDir, name)); i++) name = `${base}_${i}.tlog`;
    this.recorder = new Recorder(join(this.flightsDir, name)); this.recorder.auto = auto; this.recorder.name = name; this.stopAt = null;
    // write the plan first so the replay can draw it
    if (this.source?.kind === 'sim') for (const [seq, m] of this.state.mission) this.recorder.write(encode('MISSION_ITEM_INT', { target_system: 1, target_component: 1, seq, frame: seq ? 6 : 0, command: m.command, autocontinue: 1, param1: m.p1, param2: m.p2, param3: m.p3, param4: m.p4, x: m.lat * 1e7, y: m.lon * 1e7, z: m.alt }, { sysid: 255, compid: 190 }), this.source.epochMs());
  }
  stopRecording() { const r = this.recorder; this.recorder = null; this.stopAt = null; if (r) this.closing = r.close(); return this.closing ?? Promise.resolve(); }
  flightPath(name) {
    const b = basename(String(name)); if (b !== name || !/^[\w .()-]+\.tlog$/i.test(b)) throw new UserError('That is not a flight log name.');
    for (const d of [this.flightsDir, this.samplesDir]) if (d && existsSync(join(d, b))) return join(d, b);
    throw new UserError('That flight log no longer exists.');
  }
  flights() { const out = []; for (const [dir, sample] of [[this.flightsDir, false], [this.samplesDir, true]]) if (dir && existsSync(dir)) for (const n of readdirSync(dir)) if (/\.tlog$/i.test(n)) { const s = statSync(join(dir, n)); out.push({ name: n, size: s.size, time: s.mtimeMs, sample, recording: this.recorder?.name === n }); } return out.sort((a, b) => a.sample - b.sample || b.time - a.time); }
  flight(name) { const p = this.flightPath(name), k = `${p}:${statSync(p).mtimeMs}`; if (!this.analysis.has(k)) { if (this.analysis.size > 8) this.analysis.delete(this.analysis.keys().next().value); this.analysis.set(k, analyse(loadTlog(p), (la, lo) => this.terrainAt(la, lo), this.alerts.limits)); } return this.analysis.get(k); }
  export(name, format) { return format === 'csv' ? toCsv(this.flight(name)) : toKml(this.flight(name), name.replace(/\.tlog$/i, '')); }
  deleteFlight(name) { const p = this.flightPath(name); if (!p.startsWith(this.flightsDir)) throw new UserError('The sample flight cannot be deleted.'); if (this.recorder?.name === name || this.source.name === name) throw new UserError('That flight is in use. Close it first.'); unlinkSync(p); }

  // ---- to the browser ----
  snapshot() {
    const s = this.source, st = this.state;
    return { t: s.t, epoch: this.epochId, source: s.info(), v: st.s, agl: this.alerts.agl ?? null, tti: this.alerts.tti ?? null, alerts: this.alerts.list(), logId: this.alerts.nextId - 1, missionVersion: st.missionVersion, trackVersion: st.trackVersion, link: this.parser.stats, rec: this.recorder ? { name: this.recorder.name, bytes: this.recorder.bytes, error: this.recorder.error ?? null } : null, site: this.terrain.site.id };
  }
}
