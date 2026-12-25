// Flight control laws. Both autopilots fly on the estimator's output, never on the simulator's truth.
import { G, clamp, wrapPi, D2R } from '../../shared/geo.js';
import { CMD } from '../../shared/mission.js';

const hyp = Math.hypot;
const lerp = (a, b, t) => a + (b - a) * t;

/** What the two autopilots share: stepping through a mission and deciding when an item is done. */
class Navigator {
  constructor(v) { this.v = v; this.reset(); }
  reset() { this.stage = 'idle'; this.target = null; this.from = null; this.seq = 0; this.orbitAngle = 0; this.timer = 0; this.dist = 0; this.xtrack = 0; this.targetAlt = 0; this.targetSpeed = this.cruise; this.navBearing = 0; }
  here() { const e = this.v.est; return { n: e.pos[0], e: e.pos[1], alt: -e.pos[2] }; }
  point(m) { const [n, e] = this.v.frame.toNE(m.lat, m.lon); return { n, e, alt: m.alt }; }
  startMission(seq = 1) { this.targetSpeed = this.cruise; this.load(seq, this.here()); }
  /** Begin mission item `seq` (item 0 is home, as in ArduPilot). */
  load(seq, from) {
    const m = this.v.mission[seq]; this.seq = seq; this.timer = 0; this.orbitAngle = 0; this.lastRad = null;
    if (!m) { this.v.text(6, 'Mission complete'); this.v.setMode(this.v.kind === 'plane' ? 'RTL' : 'RTL', 'mission complete'); return; }
    this.v.missionCurrent = seq; this.item = m;
    if (m.command === CMD.SPEED) { this.targetSpeed = clamp(m.p2, this.minSpeed, this.maxSpeed); this.v.reached(seq); this.load(seq + 1, from); return; }
    if (m.command === CMD.RTL) { this.v.setMode('RTL', 'mission'); return; }
    if (m.command === CMD.TAKEOFF) {
      if (this.v.flying && -this.v.est.pos[2] > m.alt * 0.7) { this.v.reached(seq); this.load(seq + 1, from); return; }
      this.beginTakeoff(m.alt, () => { this.v.reached(seq); const h = this.here(); this.load(seq + 1, { ...h, alt: m.alt }); }); return;
    }
    this.from = from; this.target = this.point(m); if (m.command === CMD.LAND) this.target.alt = 0;
    this.stage = m.command === CMD.LAND ? 'land' : 'wp';
  }
  next() { const m = this.target; this.v.reached(this.seq); this.load(this.seq + 1, { ...m }); }
  /** Track geometry from `from` to `target`. */
  leg() {
    const p = this.here(), a = this.from, b = this.target, dn = b.n - a.n, de = b.e - a.e, len = hyp(dn, de);
    this.dist = hyp(b.n - p.n, b.e - p.e);
    this.navBearing = Math.atan2(b.e - p.e, b.n - p.n);
    if (len < 1) { this.xtrack = 0; return { un: Math.cos(this.navBearing), ue: Math.sin(this.navBearing), along: 0, len: 0, frac: 1, past: this.dist < 5 }; }
    const un = dn / len, ue = de / len, along = (p.n - a.n) * un + (p.e - a.e) * ue;
    this.xtrack = -(p.n - a.n) * ue + (p.e - a.e) * un;
    return { un, ue, along, len, frac: clamp(along / len, 0, 1), past: along >= len };
  }
  /** Accumulate angle flown round a centre, in turns. */
  countTurns(c) {
    const p = this.here(), a = Math.atan2(p.e - c.e, p.n - c.n);
    if (this.lastRad !== null && this.lastRad !== undefined) this.orbitAngle += wrapPi(a - this.lastRad);
    this.lastRad = a; return Math.abs(this.orbitAngle) / (2 * Math.PI);
  }
}

export class PlanePilot extends Navigator {
  cruise = 15; minSpeed = 11; maxSpeed = 24;
  reset() { super.reset(); this.iE = 0; this.iL = 0; this.iTheta = 0; this.vF = 0; this.vdot = 0; this.phiC = 0; this.thC = 0; this.thr = 0; this.engineOut = false; this.engT = 0; this.loiter = null; }

  beginTakeoff(alt, done) { this.stage = 'takeoff'; this.takeoffAlt = alt; this.takeoffDone = done; this.heading = this.v.est.yaw; this.v.body.held = false; this.v.body.brake = 0; }
  enter(mode) {
    const p = this.here();
    if (mode === 'AUTO') return this.startMission(Math.max(1, this.v.missionCurrent));
    if (mode === 'RTL') { this.stage = this.v.flying ? 'return' : 'idle'; this.plan = null; this.targetSpeed = this.cruise; }
    if (mode === 'LOITER') { this.stage = 'orbit'; this.loiter = { n: p.n, e: p.e, alt: Math.max(p.alt, 30), r: 60 }; }
    if (mode === 'GUIDED') { this.stage = 'orbit'; this.loiter = { n: p.n, e: p.e, alt: Math.max(p.alt, 30), r: 70 }; }
    if (mode === 'FBWA') this.stage = 'manual';
    if (mode === 'TAKEOFF' && !this.v.flying) this.beginTakeoff(50, () => { this.stage = 'orbit'; this.loiter = { n: 0, e: 0, alt: 50, r: 80 }; });
    else if (mode === 'TAKEOFF') { this.stage = 'orbit'; this.loiter = { n: 0, e: 0, alt: 50, r: 80 }; }
  }
  goto(p) { this.stage = 'orbit'; this.loiter = { ...p, r: 70 }; }

  /** Bank angle to join and hold a straight track (L1 guidance). */
  followLine(l) {
    const { vel } = this.v.est, gs = Math.max(6, hyp(vel[0], vel[1])), L1 = clamp(gs * 2.2, 22, 60);
    const x = clamp(this.xtrack, -L1 * 0.95, L1 * 0.95), course = Math.atan2(l.ue, l.un) - Math.asin(x / L1);
    const eta = clamp(wrapPi(course - Math.atan2(vel[1], vel[0])), -1.5, 1.5);
    return Math.atan(2 * gs * gs / L1 * Math.sin(eta) / G);
  }
  followOrbit(c, r, dir = 1) {
    const p = this.here(), { vel } = this.v.est, gs = Math.max(6, hyp(vel[0], vel[1])), d = hyp(p.n - c.n, p.e - c.e);
    this.dist = Math.max(0, d - r); this.xtrack = d - r; this.navBearing = Math.atan2(c.e - p.e, c.n - p.n);
    const course = Math.atan2(p.e - c.e, p.n - c.n) + dir * (Math.PI / 2 + Math.atan(2.2 * (d - r) / r));
    const ff = d < r * 1.7 ? dir * Math.atan(gs * gs / (G * r)) : 0;
    return ff + 1.3 * wrapPi(course - Math.atan2(vel[1], vel[0]));
  }

  /** Plan the approach once: into wind, to a fix downwind of the field that clears the terrain. */
  planReturn() {
    // The glide slope is fixed, so a heading either clears the terrain or it does not. Prefer into wind among those that do.
    const v = this.v, W = v.windEst.speed, into = W > 1 ? v.windEst.from * D2R : v.fieldHeading; let best = null;
    for (let k = 0; k < 24; k++) {
      const off = k * Math.PI / 12, hdg = into + off, un = Math.cos(hdg), ue = Math.sin(hdg), slope = 0.085 + 0.006 * W * Math.cos(off); let alt = 32, d = alt / slope;
      for (let i = 0; i < 4; i++) { alt = clamp(v.groundUp(-un * d, -ue * d) + 28, 32, 80); d = alt / slope; }
      let short = Math.max(0, v.groundUp(-un * d, -ue * d) + 28 - alt); // metres of clearance missing at the worst point
      for (let x = 140; x < d; x += 15) for (const side of [-15, 0, 15]) short = Math.max(short, v.groundUp(-un * x - ue * side, -ue * x + un * side) + Math.min(14, x * 0.045) - x * slope);
      const cost = alt * 0.3 + short * 40 + W * (1 - Math.cos(off)) * 12; if (!best || cost < best.cost - 1) best = { cost, hdg, un, ue, alt, d };
    }
    const { hdg, un, ue, alt, d } = best;
    const r = 65, fix = { n: -un * d, e: -ue * d, alt }, c = { n: fix.n - ue * r, e: fix.e + un * r, alt, r };
    let high = 0; const p = this.here();
    for (let i = 0; i <= 40; i++) high = Math.max(high, v.groundUp(lerp(p.n, c.n, i / 40), lerp(p.e, c.e, i / 40)));
    for (let i = 0; i < 12; i++) high = Math.max(high, v.groundUp(c.n + 110 * Math.cos(i), c.e + 110 * Math.sin(i)) );
    this.plan = { hdg, un, ue, fix, c, alt: Math.max(p.alt, 60, high + 40) };
    if (this.engineOut) this.plan.alt = p.alt;
  }

  /** 50 Hz: guidance. Sets bank, pitch and throttle demands. */
  guide(dt) {
    const v = this.v, est = v.est, p = this.here(), agl = est.agl; let phi = 0, h = p.alt, spd = this.targetSpeed, override = null;
    // an engine that draws no current at high throttle has quit
    this.engT = v.flying && this.thr > 0.5 && v.current < 1.5 ? this.engT + dt : 0;
    if (this.engT > 1.2 && !this.engineOut) { this.engineOut = true; v.text(2, 'Engine failure, gliding'); if (v.mode !== 'FBWA' && v.mode !== 'RTL') v.setMode('RTL', 'engine failure'); }

    // stopped on the ground anywhere means the flight is over
    if (v.flying && v.body.onGround && this.stage !== 'takeoff' && this.stage !== 'manual' && hyp(est.vel[0], est.vel[1]) < 1.2) { v.landed(); return; }
    if (this.stage === 'manual') {
      const s = v.stick; this.phiC = s.y * 50 * D2R; this.thC = s.x * (s.x > 0 ? 20 : 18) * D2R + 2 * D2R; this.thr = s.z;
      if (v.body.held && s.z > 0.15 && v.armed) { v.body.held = false; v.body.brake = 0; }
      v.body.steer = s.r + s.y; this.targetAlt = p.alt; this.targetSpeed = this.cruise; this.dist = 0; this.xtrack = 0;
      if (est.va < 9.5 && v.flying && agl > 3) this.thC = Math.min(this.thC, 0); // stall prevention
      if (v.flying && agl < 0.4 && s.z < 0.05) { this.phiC = 0; }
      return;
    }
    if (this.stage === 'takeoff') {
      const roll = est.va < 10.5 && agl < 1.2;
      v.body.steer = clamp(2.5 * wrapPi(this.heading - est.yaw) - 0.6 * est.w[2], -1, 1);
      phi = agl > 12 ? clamp(1.2 * wrapPi(this.heading - Math.atan2(est.vel[1], est.vel[0])), -0.3, 0.3) : 0;
      this.phiC = phi; this.thr = 1; this.thC = roll ? 0 : clamp(12 * D2R + (est.va - 13) * 0.03, 0.03, 0.27);
      this.targetAlt = this.takeoffAlt; this.dist = Math.max(0, this.takeoffAlt - p.alt); this.iL = 0; this.iE = 0; this.navBearing = this.heading; this.xtrack = 0;
      if (p.alt > this.takeoffAlt - 3) this.takeoffDone();
      return;
    }
    if (this.stage === 'idle') { this.thr = 0; this.phiC = 0; this.thC = 0; return; }
    if (this.stage === 'return') {
      if (!this.plan) this.planReturn();
      const a = this.plan, d = hyp(p.n - a.c.n, p.e - a.c.e);
      phi = this.followOrbit(a.c, a.c.r, 1); h = d > 180 ? a.alt : a.fix.alt;
      if (this.engineOut) { // glide: go for the final as soon as height says so
        const need = (hyp(p.n, p.e)) / 7; if (p.alt < need + 14) this.stage = 'final';
      }
      const course = Math.atan2(est.vel[1], est.vel[0]);
      if (d < a.c.r + 25 && p.alt < a.fix.alt + 7 && Math.abs(wrapPi(course - a.hdg)) < 0.3) { this.stage = 'final'; this.from = { ...a.fix, alt: p.alt }; v.text(6, 'On final approach'); }
      if (this.stage === 'final') { this.from ??= { ...p }; if (this.engineOut) this.from = { ...p }; this.target = { n: -a.un * 30, e: -a.ue * 30, alt: 0 }; }
    }
    if (this.stage === 'wp') {
      const l = this.leg(), m = this.item, r = Math.abs(m.p3) || 60, circling = m.command === CMD.LOITER_TURNS || m.command === CMD.LOITER_TIME || m.command === CMD.LOITER_UNLIM;
      h = lerp(this.from.alt, this.target.alt, l.frac);
      if (circling && this.dist < r * 1.4 + 20) this.circling = true;
      if (circling && this.circling) {
        phi = this.followOrbit(this.target, r, m.p3 < 0 ? -1 : 1); h = this.target.alt;
        if (Math.abs(this.xtrack) < 25) { this.timer += dt; const turns = this.countTurns(this.target); if ((m.command === CMD.LOITER_TURNS && turns >= (m.p1 || 1)) || (m.command === CMD.LOITER_TIME && this.timer >= m.p1)) { this.circling = false; this.next(); return this.guide(0); } }
      } else {
        phi = this.followLine(l);
        // start the turn early so the plane rolls out on the next leg
        const n = v.mission[this.seq + 1]; let lead = 12;
        if (n && (n.lat || n.lon) && n.command !== CMD.RTL) { const q = this.point(n), dc = Math.abs(wrapPi(Math.atan2(q.e - this.target.e, q.n - this.target.n) - Math.atan2(l.ue, l.un))); lead = clamp(28 * Math.tan(Math.min(dc, 2) / 2), 10, 45); }
        if (this.dist < Math.max(lead, m.p2 || 0) || l.past) { this.next(); return this.guide(0); }
      }
    }
    if (this.stage === 'orbit') { const c = this.loiter; phi = this.followOrbit(c, c.r, 1); h = c.alt; }
    if (this.stage === 'land' || this.stage === 'final') {
      const l = this.leg(); phi = this.followLine(l); spd = this.engineOut ? 12.5 : 12;
      const rem = Math.max(0, l.len - l.along); h = Math.min(this.from.alt, this.from.alt * rem / Math.max(1, l.len)); if (l.past) h = 0;
      if (this.stage === 'land' && this.dist > 380 && this.from.alt > 34) { h = Math.max(h, Math.min(this.from.alt, this.dist * 0.09)); spd = this.targetSpeed; }
      if (agl < 3.2 && (l.past || rem < 130 || this.engineOut || h < 6)) this.stage = 'flare', this.flareCourse = Math.atan2(l.ue, l.un);
    }
    if (this.stage === 'flare') {
      const sink = est.vel[2], want = clamp(0.35 + agl * 0.42, 0.35, 1.8);
      this.phiC = clamp(0.8 * wrapPi(this.flareCourse - Math.atan2(est.vel[1], est.vel[0])), -0.12, 0.12); this.thr = 0;
      this.thC = clamp(this.thC + (0.10 * (sink - want) ) * dt * 4, -0.03, 0.16);
      if (est.va < 10.5 && agl > 0.8 && !this.engineOut) { this.thr = 0.75; this.thC = Math.min(this.thC, 0.09); } // a lull left it slow and high: add power
      v.body.steer = clamp(2 * wrapPi(this.flareCourse - est.yaw) - 0.6 * est.w[2], -1, 1); this.targetAlt = 0;
      if (v.body.onGround) { this.thC = -0.08; v.body.brake = clamp((10 - hyp(est.vel[0], est.vel[1])) / 6, 0.2, 1); // hold the nose down so a gust cannot lift it
        if (hyp(est.vel[0], est.vel[1]) < 1.2) v.landed(); }
      return;
    }
    // keep making headway in strong wind; carry half the wind speed on approach, as pilots do
    spd = Math.min(this.maxSpeed, Math.max(this.stage === 'final' || this.stage === 'land' ? spd + 0.5 * v.windEst.speed : spd, v.windEst.speed + 6));
    if (v.fail.airspeed) spd += 2.5; // speed inferred from GPS is wrong by the wind change with height, so carry more
    const lim = agl < 8 ? 0.26 : 45 * D2R; this.phiC = clamp(phi, -lim, lim);
    this.targetAlt = h; this.airspeedCmd = spd; this.energy(dt, h, spd);
  }

  /** Total-energy control: throttle holds the sum of height and speed energy, pitch trades one for the other. */
  energy(dt, h, spd) {
    if (dt <= 0) return;
    const est = this.v.est, V = Math.max(8, est.va), alt = -est.pos[2], hd = -est.vel[2];
    const f = Math.min(1, dt / 0.5), prev = this.vF || est.va; this.vF = prev + (est.va - prev) * f; this.vdot += ((this.vF - prev) / dt - this.vdot) * f;
    const hdC = clamp(0.32 * (h - alt), -3.2, 3.2), vdC = clamp(0.7 * (spd - this.vF), -2, 2);
    const slow = this.vF < this.minSpeed - 0.8 || this.engineOut, ws = slow ? 2 : 1;
    const eE = hdC / V + vdC / G - (hd / V + this.vdot / G);
    const eL = (2 - ws) * (hdC - hd) / V - ws * (vdC - this.vdot) / G;
    this.iE = clamp(this.iE + eE * 0.5 * dt, -0.2, 0.3); this.iL = clamp(this.iL + eL * 0.3 * dt, -0.3, 0.3);
    const load = 1 / Math.max(0.5, Math.cos(est.roll)), m = this.v.body.p.mass, pr = this.v.body.p.prop;
    const T = m * G * (0.1 * load * load + hdC / V + vdC / G + 0.8 * eE + this.iE);
    this.thr = clamp(Math.sqrt(Math.max(0, V * V + T / (0.5 * this.v.rho * pr.area * pr.C))) / pr.k, 0, 1);
    if (T < 0.02 * m * G) this.thr = Math.min(this.thr, 0.25);
    this.thC = clamp((slow ? -0.07 : hdC / V) + 0.045 * load + 0.4 * eL + this.iL, -0.32, 0.36);
  }

  /** Every physics step: attitude loops to control surfaces. */
  control(dt) {
    const est = this.v.est, b = this.v.body, k = clamp((15 / Math.max(8, est.va)) ** 2, 0.4, 2.5), [p, q, r] = est.w;
    if (!this.v.armed) { b.u = [0, 0, 0, 0]; return; }
    const eT = this.thC - est.pitch; if (this.v.flying) this.iTheta = clamp(this.iTheta + eT * 5 * dt, -0.4, 0.4); else this.iTheta = 0;
    const da = k * (0.45 * wrapPi(this.phiC - est.roll) - 0.025 * p), de = -k * (1.1 * eT + this.iTheta - 0.04 * q);
    const rc = G / Math.max(8, est.va) * Math.sin(est.roll) * Math.cos(est.pitch), dr = k * 0.22 * (r - rc);
    // point down the runway just before the wheels touch
    const straighten = this.stage === 'flare' && est.agl < 1 ? clamp(-1.1 * wrapPi(this.flareCourse - est.yaw), -0.35, 0.35) : 0;
    b.u = [da, de, dr + straighten + (this.stage === 'manual' ? -0.25 * this.v.stick.r : 0), this.thr];
  }
}

export class CopterPilot extends Navigator {
  cruise = 8; minSpeed = 1; maxSpeed = 15;
  reset() { super.reset(); this.iV = [0, 0, 0]; this.iW = [0, 0, 0]; this.velC = [0, 0, 0]; this.yawC = 0; this.spin = false; this.hold = null; }
  beginTakeoff(alt, done) { const p = this.here(); this.stage = 'takeoff'; this.takeoffAlt = alt; this.takeoffDone = done; this.hold = { n: p.n, e: p.e, alt }; this.yawC = this.v.est.yaw; this.v.body.held = false; }
  enter(mode) {
    const p = this.here(); this.hold = { ...p }; if (!this.v.flying) this.hold.alt = 0;
    if (mode === 'AUTO') return this.startMission(Math.max(1, this.v.missionCurrent));
    if (mode === 'RTL') { this.stage = this.v.flying ? 'rtl-climb' : 'idle'; let hi = 0; for (let i = 0; i <= 30; i++) hi = Math.max(hi, this.v.groundUp(p.n * i / 30, p.e * i / 30)); this.hold.alt = Math.max(p.alt, 25, hi + 25); if (hyp(p.n, p.e) < 4) this.stage = 'descend', this.hold = { n: 0, e: 0, alt: 0 }; }
    if (mode === 'LAND') this.stage = this.v.flying ? 'descend' : 'idle';
    if (mode === 'LOITER') this.stage = 'manual'; if (mode === 'GUIDED') this.stage = this.v.flying ? 'hold' : 'idle';
  }
  goto(p) { this.stage = 'hold'; this.hold = { ...p }; const h = this.here(); if (hyp(p.n - h.n, p.e - h.e) > 5) this.yawC = Math.atan2(p.e - h.e, p.n - h.n); }
  toHold(speed = this.targetSpeed, up = 3, down = 2.2) {
    const p = this.here(), h = this.hold, dn = h.n - p.n, de = h.e - p.e, d = hyp(dn, de), s = Math.min(speed, 0.9 * d, Math.sqrt(2 * 1.6 * d));
    this.dist = d; this.xtrack = 0; this.navBearing = Math.atan2(de, dn); this.targetAlt = h.alt;
    this.velC = [d > 0.01 ? dn / d * s : 0, d > 0.01 ? de / d * s : 0, -clamp(1.1 * (h.alt - p.alt), -down, up)];
  }
  guide(dt) {
    const v = this.v, est = v.est, p = this.here(), agl = est.agl;
    if (this.stage === 'idle') { this.velC = [0, 0, 0]; return; }
    if (this.stage === 'takeoff') { this.toHold(2, 2.5); if (p.alt > this.takeoffAlt - 0.8) this.takeoffDone(); return; }
    if (this.stage === 'hold') return this.toHold();
    if (this.stage === 'rtl-climb') { this.hold.n ??= p.n; this.toHold(); if (p.alt > this.hold.alt - 1.5) { this.stage = 'rtl-go'; const a = this.hold.alt; this.yawC = Math.atan2(-p.e, -p.n); this.hold = { n: 0, e: 0, alt: a }; } return; }
    if (this.stage === 'rtl-go') { this.targetSpeed = this.cruise; this.toHold(); if (this.dist < 1.5) { this.stage = 'descend'; this.hold.alt = 0; v.text(6, 'Over home, descending'); } return; }
    if (this.stage === 'land') { this.hold = { ...this.target, alt: this.from.alt }; this.toHold(); if (this.dist < 1.5) { this.stage = 'descend'; this.hold.alt = 0; } return; }
    if (this.stage === 'descend') { this.toHold(); this.velC[2] = agl > 10 ? 2 : agl > 3 ? 1 : 0.5; this.targetAlt = 0; if (v.body.onGround) { this.timer += dt; if (this.timer > 0.8) { this.timer = 0; v.landed(); } } else this.timer = 0; return; }
    if (this.stage === 'manual') {
      const s = v.stick, c = Math.cos(est.yaw), sn = Math.sin(est.yaw), f = s.x * -8, r = s.y * 8, up = Math.abs(s.z - 0.5) < 0.06 ? 0 : (s.z - 0.5) * 6;
      if (v.body.held) { if (v.stickLive && s.z > 0.6 && v.armed) v.body.held = false; else { this.velC = [0, 0, 0]; return; } }
      this.yawC = wrapPi(this.yawC + s.r * 1.4 * dt); this.dist = 0;
      if (!f && !r && !up) { if (this.moving) { this.moving = false; this.hold = { ...p }; } return this.toHold(); }
      this.moving = true; this.targetAlt = p.alt; this.velC = [f * c - r * sn, f * sn + r * c, -up];
      if (up < 0 && agl < 3) this.velC[2] = Math.min(this.velC[2], 0.5);
      if (up < 0 && v.body.onGround) { this.timer += dt; if (this.timer > 1) { this.timer = 0; v.landed(); } } else this.timer = 0;
      return;
    }
    if (this.stage === 'wp') {
      const m = this.item, circ = m.command === CMD.LOITER_TURNS, r = Math.max(5, Math.abs(m.p3) || 20), l = this.leg();
      if (circ && this.dist < r + 4) this.circling = true;
      if (circ && this.circling) {
        const dn = p.n - this.target.n, de = p.e - this.target.e, d = Math.max(0.5, hyp(dn, de)), dir = m.p3 < 0 ? -1 : 1, s = Math.min(this.targetSpeed, Math.sqrt(2.5 * r)), k = 0.9 * (r - d);
        this.velC = [dn / d * k - de / d * s * dir - dn / d * s * s / r * 0.45, de / d * k + dn / d * s * dir - de / d * s * s / r * 0.45, -clamp(this.target.alt - p.alt, -2.2, 3)];
        this.yawC = Math.atan2(-de, -dn); this.xtrack = d - r; this.dist = 0; this.targetAlt = this.target.alt;
        if (this.countTurns(this.target) >= (m.p1 || 1)) { this.circling = false; this.next(); return this.guide(0); }
        return;
      }
      const rem = Math.max(0, l.len - l.along), s = Math.min(this.targetSpeed, Math.sqrt(2 * 1.6 * Math.max(0.2, this.dist)), 0.9 * this.dist + 0.3);
      const alt = lerp(this.from.alt, this.target.alt, l.len > 1 ? l.frac : 1); this.targetAlt = alt;
      if (l.len > 1 && rem > 3) this.velC = [l.un * s + l.ue * this.xtrack * 0.8, l.ue * s - l.un * this.xtrack * 0.8, 0];
      else { this.hold = { ...this.target }; this.toHold(); }
      this.velC[2] = -clamp(1.1 * (alt - p.alt), -2.2, 3); if (l.len > 6) this.yawC = Math.atan2(l.ue, l.un);
      if (this.dist < Math.max(2, m.p2 || 0) && Math.abs(p.alt - this.target.alt) < 2) {
        this.timer += dt;
        const wait = m.command === CMD.LOITER_TIME ? m.p1 : m.command === CMD.WAYPOINT ? m.p1 : m.command === CMD.LOITER_UNLIM ? Infinity : 0;
        if (this.timer >= wait) { this.next(); return this.guide(0); }
      }
    }
  }
  control(dt) {
    const v = this.v, est = v.est, b = v.body, P = b.p;
    if (!v.armed) { b.u = [0, 0, 0, 0]; return; }
    if (b.held) { b.u = [0.06, 0.06, 0.06, 0.06]; this.iV = [0, 0, 0]; this.iW = [0, 0, 0]; return; }
    const e = [0, 1, 2].map((i) => this.velC[i] - est.vel[i]);
    for (let i = 0; i < 3; i++) this.iV[i] = clamp(this.iV[i] + e[i] * (i < 2 ? 0.7 : 1.2) * dt, -4, 4);
    let aN = 2.1 * e[0] + this.iV[0], aE = 2.1 * e[1] + this.iV[1]; const aD = clamp(3.5 * e[2] + this.iV[2], -5, 5);
    if (v.fail.gps) { aN = 0; aE = 0; this.iV[0] = 0; this.iV[1] = 0; } // no trustworthy velocity: stay level and drift with the wind
    const h = hyp(aN, aE), lim = 5.2; if (h > lim) { aN *= lim / h; aE *= lim / h; }
    const c = Math.cos(est.yaw), s = Math.sin(est.yaw), up = G - aD, th = Math.atan2(-(aN * c + aE * s), up), ph = Math.atan2((-aN * s + aE * c) * Math.cos(th), up);
    this.phiC = ph; this.thC = th;
    const cp = Math.cos(est.roll) * Math.cos(est.pitch), T = P.mass * up / Math.max(0.5, cp);
    // body-rate demand from Euler errors, then rate loop to torque
    const dy = clamp(2.2 * wrapPi(this.yawC - est.yaw), -1.4, 1.4), dphi = 6.5 * (ph - est.roll), dth = 6.5 * (th - est.pitch), sr = Math.sin(est.roll), cr = Math.cos(est.roll), ct = Math.cos(est.pitch), st = Math.sin(est.pitch);
    const wC = [dphi - st * dy, cr * dth + sr * ct * dy, -sr * dth + cr * ct * dy], M = [0, 0, 0], k = [17, 17, 6];
    for (let i = 0; i < 3; i++) { const er = clamp(wC[i], -4, 4) - est.w[i]; this.iW[i] = clamp(this.iW[i] + er * 12 * dt, -6, 6); M[i] = P.J[i] * (k[i] * er + this.iW[i]); }
    const f = T / 4, a = 4 * P.arm, y = clamp(M[2] / (4 * P.torque), -0.9, 0.9), mx = M[0] / a, my = M[1] / a, d = 1.225 / v.rho / P.maxThrust;
    b.u = [(f - mx + my + y) * d, (f + mx - my + y) * d, (f + mx + my - y) * d, (f - mx - my - y) * d].map((u) => clamp(u, 0.04, 1));
    this.thr = clamp(T * d / 4, 0, 1);
  }
}
