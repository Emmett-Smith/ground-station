// What the ground station believes about the vehicle, built only from decoded MAVLink messages.
import { R2D, distance, wrap360 } from '../../shared/geo.js';
import { enums } from '../mavlink/codec.js';

const nice = (s) => s.replace(/_/g, ' ').toLowerCase().replace(/^./, (c) => c.toUpperCase());
const PLANE = { 0: 'Manual', 1: 'Circle', 2: 'Stabilize', 5: 'FBWA', 6: 'FBWB', 7: 'Cruise', 10: 'Auto', 11: 'Return', 12: 'Loiter', 13: 'Takeoff', 15: 'Guided' };
const COPTER = { 0: 'Stabilize', 2: 'Alt hold', 3: 'Auto', 4: 'Guided', 5: 'Loiter', 6: 'Return', 9: 'Land', 16: 'Pos hold', 17: 'Brake' };
const PLANE_TYPES = new Set([1, 19, 20, 21, 22, 23, 24, 25, 28]), QUAD_TYPES = new Set([2, 3, 4, 13, 14, 15, 29]);
export const kindOf = (type) => (PLANE_TYPES.has(type) ? 'plane' : QUAD_TYPES.has(type) ? 'quad' : 'other');
export function modeName(type, autopilot, custom, base) {
  if (autopilot === 3) { const k = kindOf(type), t = k === 'plane' ? PLANE : k === 'quad' ? COPTER : {}, e = enums[k === 'plane' ? 'PLANE_MODE' : 'COPTER_MODE']?.[custom]; return t[custom] ?? (e && k !== 'other' ? nice(e.replace(/^(PLANE|COPTER)_MODE_/, '')) : `Mode ${custom}`); }
  if (autopilot === 12) { const main = (custom >> 16) & 255, sub = (custom >>> 24) & 255; return main === 4 ? ['', 'Ready', 'Takeoff', 'Loiter', 'Mission', 'Return', 'Land'][sub] ?? 'Auto' : ['', 'Manual', 'Altitude', 'Position', 'Auto', 'Acro', 'Offboard', 'Stabilized'][main] ?? `Mode ${main}`; }
  return base & 1 ? `Mode ${custom}` : 'Unknown';
}
const IGNORED_SYSTEMS = new Set([255, 254]); // other ground stations
export const MAX_TRACK = 6000;

export class VehicleState {
  constructor() { this.reset(); }
  reset() {
    this.s = { sysid: null, type: null, kind: null, armed: false, mode: null, customMode: null, lastHeartbeat: null, lastAny: null, roll: null, pitch: null, yaw: null, p: 0, q: 0, r: 0, lat: null, lon: null, alt: null, relAlt: null, vn: 0, ve: 0, vd: 0, airspeed: null, groundspeed: null, heading: null, throttle: null, climb: null,
      fix: null, sats: null, hdop: null, hacc: null, gpsLat: null, gpsLon: null, volts: null, amps: null, battery: null, mah: null, cells: null, wind: null, home: null, missionSeq: null, missionTotal: null, wpDist: null, altError: null, xtrack: null, navRoll: null, navPitch: null, navBearing: null, ekf: null, sensors: null, rssi: null, servo: null, armedAt: null, flightTime: 0, distance: 0, maxAlt: 0, maxSpeed: 0 };
    this.track = []; this.trackVersion = (this.trackVersion ?? 0) + 1; this.fresh = []; this.inspector = new Map(); this.mission = new Map(); this.missionVersion = 0; this.lastPos = null;
  }
  /** m: decoded message, t: receive time in seconds. Returns events worth telling the alert engine about. */
  apply(m, t) {
    const f = m.fields, s = this.s, ev = [];
    const key = `${m.sysid}:${m.compid}:${m.name}`, i = this.inspector.get(key);
    if (i) { i.count++; i.t = t; i.fields = f; if (t - i.w0 >= 1) { i.rate = i.wn / (t - i.w0); i.w0 = t; i.wn = 0; } i.wn++; } else this.inspector.set(key, { name: m.name, id: m.id, sysid: m.sysid, count: 1, wn: 1, w0: t, rate: 0, t, fields: f });
    if (m.name === 'MISSION_ITEM_INT') { // seen in either direction, so replays show the plan too
      if ((f.mission_type ?? 0) === 0) { this.mission.set(f.seq, { command: f.command, lat: f.x / 1e7, lon: f.y / 1e7, alt: f.z, p1: f.param1, p2: f.param2, p3: f.param3, p4: f.param4 }); this.missionVersion++; } return ev;
    }
    if (m.name === 'MISSION_COUNT') { this.mission.clear(); this.missionVersion++; this.missionCount = f.count; return ev; }
    if (IGNORED_SYSTEMS.has(m.sysid)) return ev;
    if (s.sysid === null && m.name === 'HEARTBEAT' && f.type !== 6 && kindOf(f.type) !== undefined && ![18, 26, 27, 30].includes(f.type)) s.sysid = m.sysid;
    if (s.sysid !== null && m.sysid !== s.sysid && m.name !== 'RADIO_STATUS') return ev; // one vehicle at a time
    s.lastAny = t;
    switch (m.name) {
      case 'HEARTBEAT': {
        if (m.compid !== 1 && s.type !== null && f.type !== s.type) break; // gimbals, companions
        const armed = !!(f.base_mode & 128), mode = modeName(f.type, f.autopilot, f.custom_mode, f.base_mode);
        if (s.lastHeartbeat !== null && armed !== s.armed) ev.push({ type: armed ? 'armed' : 'disarmed', t });
        if (s.mode !== null && mode !== s.mode) ev.push({ type: 'mode', mode, t });
        if (armed && !s.armed) { s.armedAt = t; s.distance = 0; s.maxAlt = 0; s.maxSpeed = 0; }
        if (!armed && s.armed && s.armedAt !== null) s.flightTime = t - s.armedAt;
        s.type = f.type; s.kind = kindOf(f.type); s.armed = armed; s.mode = mode; s.customMode = f.custom_mode; s.lastHeartbeat = t; s.status = f.system_status; break;
      }
      case 'ATTITUDE': s.roll = f.roll * R2D; s.pitch = f.pitch * R2D; s.yaw = wrap360(f.yaw * R2D); s.p = f.rollspeed * R2D; s.q = f.pitchspeed * R2D; s.r = f.yawspeed * R2D; s.boot = f.time_boot_ms; break;
      case 'GLOBAL_POSITION_INT': {
        if (!f.lat && !f.lon) break;
        s.lat = f.lat / 1e7; s.lon = f.lon / 1e7; s.alt = f.alt / 1000; s.relAlt = f.relative_alt / 1000; s.vn = f.vx / 100; s.ve = f.vy / 100; s.vd = f.vz / 100; if (f.hdg !== 65535) s.heading = f.hdg / 100;
        if (s.armed) { s.maxAlt = Math.max(s.maxAlt, s.relAlt); if (this.lastPos) { const d = distance(this.lastPos, s); if (d < 200) s.distance += d; } }
        this.lastPos = { lat: s.lat, lon: s.lon };
        const l = this.track[this.track.length - 1];
        if (!l || distance({ lat: l[0], lon: l[1] }, s) > 3 || (Math.abs(l[2] - s.alt) > 2)) { const p = [+s.lat.toFixed(7), +s.lon.toFixed(7), +s.alt.toFixed(1), +t.toFixed(2)]; this.track.push(p); this.fresh.push(p); if (this.track.length > MAX_TRACK) { this.track = this.track.filter((_, k) => k % 2 === 0 || k > MAX_TRACK * 0.75); this.trackVersion++; this.fresh = []; } }
        break;
      }
      case 'VFR_HUD': s.airspeed = f.airspeed; s.groundspeed = f.groundspeed; s.throttle = f.throttle; s.climb = f.climb; if (s.armed) s.maxSpeed = Math.max(s.maxSpeed, f.groundspeed); break;
      case 'GPS_RAW_INT': s.fix = f.fix_type; s.sats = f.satellites_visible === 255 ? null : f.satellites_visible; s.hdop = f.eph === 65535 ? null : f.eph / 100; s.hacc = f.h_acc ? f.h_acc / 1000 : null; s.gpsLat = f.lat ? f.lat / 1e7 : null; s.gpsLon = f.lat ? f.lon / 1e7 : null; break;
      case 'SYS_STATUS': s.volts = f.voltage_battery === 65535 ? null : f.voltage_battery / 1000; s.amps = f.current_battery === -1 ? null : f.current_battery / 100; s.battery = f.battery_remaining === -1 ? null : f.battery_remaining; s.sensors = { present: f.onboard_control_sensors_present, enabled: f.onboard_control_sensors_enabled, health: f.onboard_control_sensors_health }; break;
      case 'BATTERY_STATUS': if (f.id === 0) { s.mah = f.current_consumed === -1 ? null : f.current_consumed; s.cells = f.voltages.filter((v) => v !== 65535).length || null; } break;
      case 'WIND': s.wind = { from: wrap360(f.direction), speed: f.speed }; break;
      case 'HOME_POSITION': s.home = { lat: f.latitude / 1e7, lon: f.longitude / 1e7, alt: f.altitude / 1000 }; break;
      case 'MISSION_CURRENT': s.missionSeq = f.seq; if (f.total) s.missionTotal = f.total; break;
      case 'MISSION_ITEM_REACHED': ev.push({ type: 'reached', seq: f.seq, t }); break;
      case 'NAV_CONTROLLER_OUTPUT': s.wpDist = f.wp_dist; s.altError = f.alt_error; s.xtrack = f.xtrack_error; s.navRoll = f.nav_roll; s.navPitch = f.nav_pitch; s.navBearing = wrap360(f.target_bearing); break;
      case 'EKF_STATUS_REPORT': s.ekf = { flags: f.flags, vel: f.velocity_variance, pos: f.pos_horiz_variance, alt: f.pos_vert_variance, compass: f.compass_variance }; break;
      case 'RADIO_STATUS': s.rssi = Math.round(f.rssi / 254 * 100); break;
      case 'SERVO_OUTPUT_RAW': if (f.port === 0) s.servo = [f.servo1_raw, f.servo2_raw, f.servo3_raw, f.servo4_raw]; break;
      case 'STATUSTEXT': ev.push({ type: 'text', severity: f.severity, text: f.text, t }); break;
      case 'COMMAND_ACK': ev.push({ type: 'ack', command: f.command, result: f.result, t }); break;
      case 'MISSION_ACK': case 'MISSION_REQUEST_INT': case 'MISSION_REQUEST': ev.push({ type: m.name, f, t }); break;
    }
    return ev;
  }
  missionItems() { const out = []; for (let i = 1; this.mission.has(i); i++) out.push(this.mission.get(i)); return out; }
}
