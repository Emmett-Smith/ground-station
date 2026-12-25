// A complete simulated vehicle: physics, weather, sensors, battery, autopilot, and a MAVLink 2 link.
// Everything the ground station learns about it comes through encoded MAVLink bytes, as from a real one.
import { LocalFrame, G, D2R, R2D, clamp, wrap360, wrapPi, airDensity } from '../../shared/geo.js';
import { encode, Parser } from '../mavlink/codec.js';
import { Plane, Quad, rng, rot, mul, euler } from './body.js';
import { NavFilter } from './estimator.js';
import { PlanePilot, CopterPilot } from './autopilot.js';

const PLANE_MODES = { FBWA: 5, AUTO: 10, RTL: 11, LOITER: 12, TAKEOFF: 13, GUIDED: 15 };
const COPTER_MODES = { AUTO: 3, GUIDED: 4, LOITER: 5, RTL: 6, LAND: 9 };
const OCV = [[0, 3.2], [0.05, 3.45], [0.1, 3.58], [0.2, 3.68], [0.5, 3.82], [0.8, 4.0], [1, 4.19]]; // LiPo cell, open circuit
const ocv = (s) => { for (let i = 1; i < OCV.length; i++) if (s <= OCV[i][0]) { const [a, va] = OCV[i - 1], [b, vb] = OCV[i]; return va + (vb - va) * (s - a) / (b - a); } return 4.19; };
const DT = 1 / 400;

export class SimVehicle {
  /** onBytes(buffer): called with every frame the vehicle transmits. */
  constructor({ kind = 'plane', terrain, seed = 7, onBytes = () => {}, epoch = Date.now() } = {}) {
    this.kind = kind; this.terrain = terrain; this.onBytes = onBytes; this.epoch = epoch; this.seed = seed;
    this.frame = new LocalFrame(terrain.site.home.lat, terrain.site.home.lon); this.homeAlt = terrain.homeAlt;
    this.body = kind === 'plane' ? new Plane() : new Quad();
    this.pilot = kind === 'plane' ? new PlanePilot(this) : new CopterPilot(this);
    this.modes = kind === 'plane' ? PLANE_MODES : COPTER_MODES;
    this.wind = { speed: 3, from: 290, gust: 0.8 }; this.fail = { gps: false, link: false, motor: false, airspeed: false };
    this.t = 0; this.seqOut = 0; this.mission = [this.homeItem()]; this.rx = new Parser();
    this.reset();
  }
  homeItem() { return { command: 16, lat: this.terrain.site.home.lat, lon: this.terrain.site.home.lon, alt: this.homeAlt, p1: 0, p2: 0, p3: 0, p4: 0 }; }

  /** Put the vehicle back on the field with a full battery. Keeps mission and weather. */
  reset() {
    this.r = rng(this.seed); this.crashed = false; this.lostFor = 0; this.armed = false; this.flying = false; this.mode = this.kind === 'plane' ? 'FBWA' : 'LOITER'; this.missionCurrent = 1; this.acc = 0; this.k = 0;
    this.used = 0; this.current = 0.4; this.volts = 16.7; this.fail = { gps: false, link: false, motor: false, airspeed: false }; this.battLow = 0; this.lastGcs = this.t; this.gcsSeen = false; this.distFlown = 0;
    this.stick = { x: 0, y: 0, z: this.kind === 'plane' ? 0 : 0.5, r: 0 }; this.stickAt = -9; this.stickLive = false;
    this.gust = [0, 0, 0]; this.windNow = this.meanWind(); this.windEst = { speed: 0, from: this.wind.from, n: 0, e: 0 };
    this.fieldHeading = this.wind.from * D2R; this.body.reset(this.fieldHeading);
    this.body.pos[2] = -this.body.p.restHeight; this.lean = [0, 0, 0]; this.gpsErr = [0, 0, 0]; this.nav = new NavFilter(); this.nav.reset(this.body.pos);
    this.accSum = [0, 0, 0]; this.accN = 0; this.accBias = [this.r.n() * 0.03, this.r.n() * 0.03, this.r.n() * 0.03]; this.upload = null; this.sats = 14; this.notified = {};
    this.rho = airDensity(this.homeAlt); this.pilot.reset(); this.sense(0); this.pilot.enter(this.mode); this.due = {};
  }
  meanWind() { const a = this.wind.from * D2R; return [-this.wind.speed * Math.cos(a), -this.wind.speed * Math.sin(a), 0]; }
  setWind(w) {
    this.wind = { speed: clamp(+w.speed || 0, 0, 14), from: wrap360(+w.from || 0), gust: clamp(+w.gust || 0, 0, 4) };
    if (!this.armed) { this.fieldHeading = this.wind.from * D2R; this.body.reset(this.fieldHeading); this.windNow = this.meanWind(); this.nav.reset(this.body.pos); this.sense(0); }
  }
  setFailure(name, on) { if (!(name in this.fail)) throw new Error(`Unknown failure ${name}`); this.fail[name] = !!on; if (name === 'motor') { if (this.kind === 'plane') this.body.motorOk = !on; else this.body.motorFailed = on ? 1 : -1; } }
  setBattery(pct) { this.used = this.body.p.capacity * (1 - clamp(pct, 0, 100) / 100); }
  get soc() { return clamp(1 - this.used / this.body.p.capacity, 0, 1); }

  /** Ground height above home (m) at local north, east. Off the edge of the data, use home level. */
  groundUp(n, e) { const [la, lo] = this.frame.toLL(n, e); return (this.terrain.at(la, lo) ?? this.homeAlt) - this.homeAlt; }

  advance(seconds) { this.acc += seconds; let n = 0; while (this.acc >= DT && n < 40000) { this.acc -= DT; this.tick(); n++; } }

  tick() {
    const dt = DT, b = this.body; this.t += dt; this.k++;
    if (this.k % 8 === 0) this.weather(dt * 8);
    b.step(dt, this.windNow, this.rho, this.gd ??= (n, e) => -this.groundUp(n, e));
    if (b.crash && !this.crashed) { this.crashed = true; this.armed = false; this.flying = false; this.text(0, `Crash: hit the ground at ${b.crash.speed.toFixed(1)} m/s`); this.pilot.stage = 'idle'; }
    if (!b.crash) this.crashed = false;
    if (!b.onGround && !b.held && b.agl > 1) { if (!this.flying && this.armed) this.flying = true; }
    for (let i = 0; i < 3; i++) this.accSum[i] += b.acc[i] + (i === 2 ? G : 0); this.accN++;
    this.est.w = b.w; const [ro, pi, ya] = euler(b.q); this.est.roll = ro + this.lean[0]; this.est.pitch = pi + this.lean[1]; this.est.yaw = wrapPi(ya + this.lean[2]);
    if (this.k % 8 === 0) { this.sense(dt * 8); this.failsafes(dt * 8); if (this.armed) this.pilot.guide(dt * 8); }
    this.pilot.control(dt);
    // battery
    const P = (b.crash ? 0 : b.power) + b.p.idlePower, E = ocv(this.soc) * b.p.cells, R = b.p.resistance;
    this.current = Math.min(80, (E - Math.sqrt(Math.max(0, E * E - 4 * R * P))) / (2 * R)); this.volts = E - this.current * R; this.used += this.current * dt / 3600;
    if (this.soc <= 0 && this.kind === 'plane') b.motorOk = false;
    if (this.soc <= 0 && this.kind === 'quad') b.u = [0, 0, 0, 0];
    this.telemetry();
  }

  weather(dt) {
    const agl = Math.max(5, this.body.agl), V = Math.max(4, this.body.va || 0), mean = this.meanWind();
    this.rho = airDensity(this.homeAlt - this.body.pos[2]);
    // gusts: first-order noise with length scales that grow with height, as in the Dryden model
    const L = clamp(agl * 3, 40, 200), sg = this.wind.gust;
    for (let i = 0; i < 3; i++) { const tau = (i === 2 ? Math.max(12, agl / 2) : L) / V, a = Math.exp(-dt / tau), s = i === 2 ? sg * 0.5 : sg; this.gust[i] = a * this.gust[i] + s * Math.sqrt(1 - a * a) * this.r.n(); }
    const shear = clamp(Math.log((this.body.agl + 0.3) / 0.05) / Math.log(30 / 0.05), 0.25, 1.15); // slower near the ground
    this.windNow = [mean[0] * shear + this.gust[0], mean[1] * shear + this.gust[1], this.gust[2] * Math.min(1, agl / 20)];
  }

  sense(dt) {
    const b = this.body, r = this.r;
    if (dt > 0) {
      for (let i = 0; i < 3; i++) this.lean[i] += (-this.lean[i] / 40 + r.n() * 0.0016 * Math.sqrt(1 / dt) * (i === 2 ? 2 : 1)) * dt; // slow attitude error
      const n = Math.max(1, this.accN), a = this.accSum.map((v, i) => v / n + this.accBias[i] + r.n() * 0.12); this.accSum = [0, 0, 0]; this.accN = 0;
      // attitude error leaks gravity into the horizontal acceleration
      const R = rot(b.q); a[0] += -G * (this.lean[1] * R[0] / 1 - this.lean[0] * R[1]); a[1] += -G * (this.lean[1] * R[3] - this.lean[0] * R[4]);
      this.nav.predict(a, dt); this.sk = (this.sk ?? 0) + 1;
      if (this.sk % 10 === 0 && !this.fail.gps) {
        for (let i = 0; i < 3; i++) this.gpsErr[i] += (-this.gpsErr[i] / 30) * 0.2 + r.n() * 0.12; // wandering error, 5 Hz
        this.nav.gps(b.pos.map((v, i) => v + this.gpsErr[i] * (i === 2 ? 1.6 : 1) + r.n() * 0.25), b.vel.map((v) => v + r.n() * 0.08), 1.0, 0.15);
      }
      // Without GPS the errors are slow biases (wind estimate, tilt), not noise, so uncertainty has to grow with time.
      this.lostFor = this.fail.gps && this.flying ? this.lostFor + dt : 0;
      if (this.lostFor) this.nav.unaided(this.lostFor, dt, this.kind === 'plane' ? 0.9 : 0, 0.07);
      if (this.sk % 2 === 0) this.nav.baro(b.pos[2] + r.n() * 0.2, 0.4);
    }
    const vel = this.nav.vel, old = this.est, va = this.fail.airspeed ? (old?.va ?? 0) * 0.98 : Math.max(0, b.va + r.n() * 0.12), yaw = old?.yaw ?? 0;
    this.est = { ...(old ?? {}), pos: this.nav.pos, vel, va, agl: Math.max(0, b.agl), w: b.w, roll: old?.roll ?? 0, pitch: old?.pitch ?? 0, yaw: old ? yaw : this.fieldHeading };
    // without a pitot tube the autopilot falls back on ground speed plus its wind estimate
    if (this.fail.airspeed) this.est.va = Math.hypot(vel[0] - this.windEst.n, vel[1] - this.windEst.e, vel[2]);
    if (dt > 0 && this.kind === 'plane' && this.flying) {
      const cth = Math.cos(this.est.pitch - 0.04), an = this.est.va * Math.cos(yaw) * cth, ae = this.est.va * Math.sin(yaw) * cth;
      if (!this.fail.gps && !this.fail.airspeed) { const f = dt / 8; this.windEst.n += (vel[0] - an - this.windEst.n) * f; this.windEst.e += (vel[1] - ae - this.windEst.e) * f; }
      if (this.fail.gps && this.sk % 10 === 0) this.nav.velocity(an + this.windEst.n, ae + this.windEst.e, 1.5); // dead reckoning
    } else if (dt > 0 && this.kind === 'quad' && this.flying) { // drag tilts a hovering quad into the wind; read the wind from truth plus noise
      this.windEst.n += (this.windNow[0] + r.n() * 0.5 - this.windEst.n) * dt / 6; this.windEst.e += (this.windNow[1] + r.n() * 0.5 - this.windEst.e) * dt / 6;
    }
    this.windEst.speed = Math.hypot(this.windEst.n, this.windEst.e); if (this.windEst.speed > 0.2) this.windEst.from = wrap360(Math.atan2(-this.windEst.e, -this.windEst.n) * R2D);
    if (dt > 0 && this.flying) this.distFlown += Math.hypot(vel[0], vel[1]) * dt;
  }

  failsafes(dt) {
    if (this.stickAt >= 0 && this.t - this.stickAt > 1 && this.stickLive) { this.stickLive = false; this.stick = { ...this.stick, x: 0, y: 0, r: 0, z: this.kind === 'quad' ? 0.5 : this.stick.z }; }
    if (!this.armed || !this.flying) return;
    const once = (k, on, f) => { if (on && !this.notified[k]) { this.notified[k] = true; f(); } if (!on) this.notified[k] = false; };
    this.battLow = this.soc < 0.2 ? this.battLow + dt : 0;
    once('batt', this.battLow > 3, () => { this.text(3, 'Battery failsafe, returning home'); if (!['RTL', 'LAND'].includes(this.mode)) this.setMode('RTL', 'battery'); });
    once('gcs', this.gcsSeen && this.t - this.lastGcs > 8, () => { this.text(4, 'Ground station lost, returning home'); if (!['RTL', 'LAND'].includes(this.mode)) this.setMode('RTL', 'link loss'); });
    once('gps', this.fail.gps, () => { if (this.kind === 'plane') this.text(3, 'GPS lost, dead reckoning on airspeed'); else { this.text(3, 'GPS lost, landing here'); this.setMode('LAND', 'GPS lost'); } });
  }

  // ---- commands ----
  setMode(name, why) {
    if (!(name in this.modes)) return 'unsupported';
    if ((name === 'AUTO') && this.mission.length < 2) { this.text(4, 'No mission loaded'); return 'denied'; }
    this.mode = name; this.pilot.enter(name); if (why) this.text(6, `${name} (${why})`); this.send('HEARTBEAT', this.heartbeat()); return 'ok';
  }
  arm(on, force) {
    if (on) {
      if (this.crashed) { this.text(3, 'Cannot arm: reset the vehicle after a crash'); return 'denied'; }
      if (this.fail.gps) { this.text(3, 'Cannot arm: no GPS position'); return 'denied'; }
      if (this.soc < 0.2) { this.text(3, 'Cannot arm: battery below 20%'); return 'denied'; }
      if (this.armed) return 'ok';
      if (['RTL', 'LAND'].includes(this.mode)) this.mode = this.kind === 'plane' ? 'FBWA' : 'LOITER';
      this.armed = true; this.pilot.reset(); this.missionCurrent = 1; this.notified = {}; this.body.held = true; this.stick.z = this.kind === 'plane' ? 0 : 0.5;
      this.text(6, 'Armed'); this.pilot.enter(this.mode); this.send('HEARTBEAT', this.heartbeat()); return 'ok';
    }
    if (this.flying && !force) { this.text(4, 'Disarm refused in flight'); return 'denied'; }
    this.armed = false; this.pilot.stage = 'idle'; this.text(6, 'Disarmed'); this.send('HEARTBEAT', this.heartbeat()); return 'ok';
  }
  landed() { this.flying = false; this.armed = false; this.body.held = true; this.pilot.stage = 'idle'; this.text(6, 'Landed, disarmed'); this.send('HEARTBEAT', this.heartbeat()); this.missionCurrent = 1; }
  reached(seq) { this.send('MISSION_ITEM_REACHED', { seq }); this.text(6, `Reached item ${seq}`); }
  text(severity, text) { this.send('STATUSTEXT', { severity, text: text.slice(0, 50) }); }

  /** Bytes from the ground station. */
  receive(bytes) {
    if (this.fail.link) return;
    for (const m of this.rx.push(bytes)) this.handle(m);
  }
  handle({ name, fields: f, sysid }) {
    if (f.target_system && f.target_system !== 1) return;
    const ack = (command, r) => this.send('COMMAND_ACK', { command, result: { ok: 0, temporarily: 1, denied: 2, unsupported: 3, failed: 4 }[r] ?? 4, target_system: sysid });
    const missionAck = (type) => this.send('MISSION_ACK', { target_system: sysid, target_component: 190, type });
    switch (name) {
      case 'HEARTBEAT': this.lastGcs = this.t; this.gcsSeen = true; break;
      case 'SET_MODE': { const n = Object.keys(this.modes).find((k) => this.modes[k] === f.custom_mode); ack(11, n ? this.setMode(n) : 'unsupported'); break; }
      case 'COMMAND_LONG': ack(f.command, this.command(f)); break;
      case 'MANUAL_CONTROL': this.stick = { x: clamp(f.x / 1000, -1, 1), y: clamp(f.y / 1000, -1, 1), z: clamp(f.z / 1000, 0, 1), r: clamp(f.r / 1000, -1, 1) }; this.stickAt = this.t; this.stickLive = true; break;
      case 'SET_POSITION_TARGET_GLOBAL_INT': if (this.mode === 'GUIDED' && this.flying) { const [n, e] = this.frame.toNE(f.lat_int / 1e7, f.lon_int / 1e7); this.pilot.goto({ n, e, alt: clamp(f.alt, 10, 1000) }); } break;
      case 'MISSION_COUNT':
        if (f.count > 500) { missionAck(4); break; }
        this.upload = { count: f.count, items: [] }; if (f.count) this.send('MISSION_REQUEST_INT', { target_system: sysid, target_component: 190, seq: 0 }); else { this.mission = [this.homeItem()]; missionAck(0); } break;
      case 'MISSION_ITEM_INT': {
        const u = this.upload; if (!u) { missionAck(1); break; }
        if (f.seq !== u.items.length) { this.send('MISSION_REQUEST_INT', { target_system: sysid, target_component: 190, seq: u.items.length }); break; }
        u.items.push({ command: f.command, lat: f.x / 1e7, lon: f.y / 1e7, alt: f.z, p1: f.param1, p2: f.param2, p3: f.param3, p4: f.param4 });
        if (u.items.length < u.count) this.send('MISSION_REQUEST_INT', { target_system: sysid, target_component: 190, seq: u.items.length });
        else { this.mission = u.items; this.mission[0] = this.homeItem(); this.upload = null; this.missionCurrent = 1; missionAck(0); this.text(6, `Mission received, ${this.mission.length - 1} items`); if (this.mode === 'AUTO' && this.flying) this.pilot.startMission(1); }
        break;
      }
      case 'MISSION_REQUEST_LIST': this.send('MISSION_COUNT', { target_system: sysid, target_component: 190, count: this.mission.length }); break;
      case 'MISSION_REQUEST_INT': { const m = this.mission[f.seq]; if (!m) { missionAck(13); break; } this.send('MISSION_ITEM_INT', { target_system: sysid, target_component: 190, seq: f.seq, frame: f.seq ? 6 : 0, command: m.command, current: f.seq === this.missionCurrent ? 1 : 0, autocontinue: 1, param1: m.p1, param2: m.p2, param3: m.p3, param4: m.p4, x: m.lat * 1e7, y: m.lon * 1e7, z: m.alt }); break; }
      case 'MISSION_CLEAR_ALL': this.mission = [this.homeItem()]; missionAck(0); break;
      case 'MISSION_SET_CURRENT': if (this.mission[f.seq] && f.seq > 0) { this.missionCurrent = f.seq; if (this.mode === 'AUTO' && this.flying) this.pilot.load(f.seq, this.pilot.here()); } break;
    }
  }
  command(f) {
    switch (f.command) {
      case 400: return this.arm(f.param1 === 1, f.param2 === 21196);
      case 300: { if (!this.armed) return 'denied'; this.missionCurrent = 1; return this.setMode('AUTO'); }
      case 176: { const n = Object.keys(this.modes).find((k) => this.modes[k] === f.param2); return n ? this.setMode(n) : 'unsupported'; }
      case 20: return this.setMode('RTL');
      case 22: if (!this.armed || this.flying) return 'denied'; if (this.kind === 'plane') return this.setMode('TAKEOFF'); this.setMode('GUIDED'); this.pilot.beginTakeoff(clamp(f.param7 || 20, 3, 120), () => { this.pilot.stage = 'hold'; }); return 'ok';
      case 178: this.pilot.targetSpeed = clamp(f.param2, this.pilot.minSpeed, this.pilot.maxSpeed); return 'ok';
      default: return 'unsupported';
    }
  }

  // ---- telemetry ----
  send(name, fields) {
    const b = encode(name, fields, { seq: this.seqOut, sysid: 1, compid: 1 }); this.seqOut = (this.seqOut + 1) & 255; // the vehicle keeps counting while the link is down
    if (!this.fail.link) this.onBytes(b, this.t);
  }
  every(name, hz) { const n = Math.floor(this.t * hz); if (this.due[name] === n) return false; this.due[name] = n; return true; }
  heartbeat() { return { type: this.kind === 'plane' ? 1 : 2, autopilot: 3, base_mode: 1 | (this.armed ? 128 : 0) | (['AUTO', 'RTL', 'GUIDED', 'LOITER', 'TAKEOFF', 'LAND'].includes(this.mode) ? 8 : 0) | (this.stickLive ? 64 : 0), custom_mode: this.modes[this.mode], system_status: this.crashed ? 6 : this.flying ? 4 : 3, mavlink_version: 3 }; }
  telemetry() {
    if (this.k % 8) return;
    const e = this.est, b = this.body, ms = this.t * 1000, [lat, lon] = this.frame.toLL(e.pos[0], e.pos[1]), alt = -e.pos[2] - b.p.restHeight, gs = Math.hypot(e.vel[0], e.vel[1]), gpsOk = !this.fail.gps, pl = this.pilot;
    if (this.every('hb', 1)) { this.send('HEARTBEAT', this.heartbeat()); this.send('MISSION_CURRENT', { seq: this.missionCurrent, total: this.mission.length }); }
    if (this.every('att', 20)) this.send('ATTITUDE', { time_boot_ms: ms, roll: e.roll, pitch: e.pitch, yaw: e.yaw, rollspeed: e.w[0], pitchspeed: e.w[1], yawspeed: e.w[2] });
    if (this.every('pos', 10)) this.send('GLOBAL_POSITION_INT', { time_boot_ms: ms, lat: lat * 1e7, lon: lon * 1e7, alt: (this.homeAlt + alt) * 1000, relative_alt: alt * 1000, vx: e.vel[0] * 100, vy: e.vel[1] * 100, vz: e.vel[2] * 100, hdg: wrap360(e.yaw * R2D) * 100 });
    if (this.every('hud', 10)) this.send('VFR_HUD', { airspeed: this.kind === 'plane' ? e.va : gs, groundspeed: gs, heading: wrap360(e.yaw * R2D), throttle: clamp(this.armed ? (pl.thr ?? 0) * 100 : 0, 0, 100), alt: this.homeAlt + alt, climb: -e.vel[2] });
    if (this.every('srv', 10)) { const us = (v) => 1500 + clamp(v, -1, 1) * 500, s = b.s; this.send('SERVO_OUTPUT_RAW', this.kind === 'plane' ? { time_usec: ms * 1000, port: 0, servo1_raw: us(s[0] / b.p.throw), servo2_raw: us(s[1] / b.p.throw), servo3_raw: 1000 + s[3] * 1000, servo4_raw: us(s[2] / b.p.throw) } : { time_usec: ms * 1000, port: 0, servo1_raw: 1000 + s[0] * 1000, servo2_raw: 1000 + s[1] * 1000, servo3_raw: 1000 + s[2] * 1000, servo4_raw: 1000 + s[3] * 1000 }); }
    if (this.every('nav', 4)) this.send('NAV_CONTROLLER_OUTPUT', { nav_roll: (pl.phiC ?? 0) * R2D, nav_pitch: (pl.thC ?? 0) * R2D, nav_bearing: wrapPi(pl.navBearing) * R2D, target_bearing: wrapPi(pl.navBearing) * R2D, wp_dist: pl.dist, alt_error: this.armed ? pl.targetAlt - alt : 0, aspd_error: this.kind === 'plane' && this.flying ? pl.targetSpeed - e.va : 0, xtrack_error: pl.xtrack });
    if (this.every('gps', 2)) {
      const sats = gpsOk ? 14 : 0, h = gpsOk ? this.body.pos.map((v, i) => v + this.gpsErr[i]) : e.pos, [la, lo] = this.frame.toLL(h[0], h[1]);
      this.send('GPS_RAW_INT', { time_usec: ms * 1000, fix_type: gpsOk ? 3 : 1, lat: gpsOk ? la * 1e7 : 0, lon: gpsOk ? lo * 1e7 : 0, alt: gpsOk ? (this.homeAlt - h[2]) * 1000 : 0, eph: gpsOk ? 75 : 9999, epv: gpsOk ? 120 : 9999, vel: gs * 100, cog: wrap360(Math.atan2(e.vel[1], e.vel[0]) * R2D) * 100, satellites_visible: sats, h_acc: this.nav.sigmaH * 1000, v_acc: this.nav.sigmaV * 1000 });
      const sensors = 0x20 | 0x01 | 0x02 | 0x04 | 0x08 | 0x10; // gps, gyro, accel, mag, baro, airspeed
      let ok = sensors; if (!gpsOk) ok &= ~0x20; if (this.fail.airspeed) ok &= ~0x10;
      this.send('SYS_STATUS', { onboard_control_sensors_present: sensors, onboard_control_sensors_enabled: sensors, onboard_control_sensors_health: ok, load: 210, voltage_battery: this.volts * 1000, current_battery: this.current * 100, battery_remaining: this.soc * 100 });
      const s = this.nav.sigmaH; this.send('EKF_STATUS_REPORT', { flags: gpsOk ? 0x1f | 0x20 : 0x07 | 0x80, velocity_variance: Math.min(3, (this.nav.n.ratio + this.nav.e.ratio) / 50), pos_horiz_variance: Math.min(9, (s / 10) ** 2), pos_vert_variance: Math.min(9, this.nav.sigmaV / 10), compass_variance: 0.03, terrain_alt_variance: 0 });
    }
    if (this.every('bat', 1)) {
      const v = Array(10).fill(65535); for (let i = 0; i < b.p.cells; i++) v[i] = this.volts / b.p.cells * 1000;
      this.send('BATTERY_STATUS', { id: 0, battery_function: 1, type: 1, temperature: 2800, voltages: v, current_battery: this.current * 100, current_consumed: this.used * 1000, energy_consumed: -1, battery_remaining: this.soc * 100 });
      this.send('WIND', { direction: this.windEst.from, speed: this.windEst.speed, speed_z: 0 });
      const d = Math.hypot(b.pos[0], b.pos[1], b.pos[2]), rssi = clamp(210 - 38 * Math.log10(1 + d / 40), 20, 254);
      this.send('RADIO_STATUS', { rssi, remrssi: rssi - 6, txbuf: 98, noise: 42, remnoise: 45, rxerrors: 0, fixed: 0 });
    }
    if (this.every('home', 0.2)) this.send('HOME_POSITION', { latitude: this.terrain.site.home.lat * 1e7, longitude: this.terrain.site.home.lon * 1e7, altitude: this.homeAlt * 1000, x: 0, y: 0, z: 0, q: [1, 0, 0, 0] });
  }
  /** Simulator truth, for display beside the vehicle's own estimate. Not part of the MAVLink stream. */
  truth() { const p = this.body.pos, [lat, lon] = this.frame.toLL(p[0], p[1]); return { lat, lon, alt: this.homeAlt - p[2] - this.body.p.restHeight, wind: { speed: Math.hypot(this.windNow[0], this.windNow[1]), from: wrap360(Math.atan2(-this.windNow[1], -this.windNow[0]) * R2D) }, sigma: this.nav.sigmaH, alpha: (this.body.alpha ?? 0) * R2D, beta: (this.body.beta ?? 0) * R2D, stalled: !!this.body.stalled && this.flying }; }
}
