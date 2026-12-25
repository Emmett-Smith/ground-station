// Rigid-body flight dynamics. World frame: north-east-down metres from home. Body frame: forward-right-down.
import { G, clamp } from '../../shared/geo.js';

export function rng(seed) { // mulberry32, so every simulated flight can be repeated exactly
  let a = seed >>> 0;
  const u = () => { a = (a + 0x6d2b79f5) | 0; let t = Math.imul(a ^ (a >>> 15), 1 | a); t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t; return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
  return { u, n: () => Math.sqrt(-2 * Math.log(1 - u())) * Math.cos(2 * Math.PI * u()) };
}
/** Rotation matrix body to world, row-major, from quaternion [w,x,y,z]. */
export function rot(q) {
  const [w, x, y, z] = q;
  return [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y), 2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x), 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)];
}
export const mul = (R, v) => [R[0] * v[0] + R[1] * v[1] + R[2] * v[2], R[3] * v[0] + R[4] * v[1] + R[5] * v[2], R[6] * v[0] + R[7] * v[1] + R[8] * v[2]];
export const mulT = (R, v) => [R[0] * v[0] + R[3] * v[1] + R[6] * v[2], R[1] * v[0] + R[4] * v[1] + R[7] * v[2], R[2] * v[0] + R[5] * v[1] + R[8] * v[2]];
export function euler(q) {
  const [w, x, y, z] = q;
  return [Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)), Math.asin(clamp(2 * (w * y - z * x), -1, 1)), Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))];
}
export function fromEuler(r, p, y) {
  const cr = Math.cos(r / 2), sr = Math.sin(r / 2), cp = Math.cos(p / 2), sp = Math.sin(p / 2), cy = Math.cos(y / 2), sy = Math.sin(y / 2);
  return [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy];
}

/**
 * Shared integrator and ground contact. Subclasses give force and moment in the body frame.
 * contacts: [x, y, z, isLandingGear]
 */
export class Body {
  constructor(p) { this.p = p; this.reset(0); }
  reset(heading) {
    this.pos = [0, 0, -this.p.restHeight]; this.vel = [0, 0, 0]; this.q = fromEuler(0, 0, heading); this.w = [0, 0, 0];
    this.acc = [0, 0, -G]; this.onGround = true; this.crash = null; this.held = true; this.brake = 1; this.power = 0; this.agl = 0;
  }
  /** groundD(n, e): world-frame down coordinate of the ground. */
  step(dt, wind, rho, groundD) {
    if (this.crash) { this.acc = [0, 0, -G]; this.power = 0; return; }
    const R = rot(this.q), va = mulT(R, [this.vel[0] - wind[0], this.vel[1] - wind[1], this.vel[2] - wind[2]]);
    const { F, M } = this.aero(dt, va, rho);
    this.agl = groundD(this.pos[0], this.pos[1]) - this.pos[2] - this.p.restHeight;
    if (this.held) { // parked: brakes on, no jitter
      this.acc = [0, 0, -G]; this.vel = [0, 0, 0]; this.w = [0, 0, 0]; this.pos[2] = groundD(this.pos[0], this.pos[1]) - this.p.restHeight; this.onGround = true; return;
    }
    let fw = mul(R, F), mx = M[0], my = M[1], mz = M[2]; this.onGround = false;
    if (this.agl < 1.5) for (const [cx, cy, cz, gear] of this.p.contacts) {
      const r = mul(R, [cx, cy, cz]), depth = this.pos[2] + r[2] - groundD(this.pos[0] + r[0], this.pos[1] + r[1]);
      if (depth <= 0) continue;
      const wb = this.w, rel = mul(R, [wb[1] * cz - wb[2] * cy, wb[2] * cx - wb[0] * cz, wb[0] * cy - wb[1] * cx]);
      const v = [this.vel[0] + rel[0], this.vel[1] + rel[1], this.vel[2] + rel[2]];
      if (gear ? v[2] > this.p.maxSink : Math.hypot(v[0], v[1], v[2]) > this.p.maxScrape) {
        this.crash = { speed: Math.hypot(...this.vel), sink: this.vel[2], gear }; this.vel = [0, 0, 0]; this.w = [0, 0, 0]; this.onGround = true; return;
      }
      this.onGround = true;
      const N = Math.max(0, this.p.kGround * depth + this.p.cGround * v[2]);
      // friction: rolling along the wheels, gripping across them
      const h = Math.hypot(R[0], R[3]) || 1, fx = R[0] / h, fy = R[3] / h, vl = v[0] * fx + v[1] * fy, vs = -v[0] * fy + v[1] * fx;
      const mu = gear ? this.p.rolling + (this.brake && (cx < 0 || this.kind === 'quad') ? 0.35 * this.brake : 0) : 0.6, muS = gear && this.kind !== 'quad' ? 0.45 : 0.7; // small wheels slide on grass
      const fl = -N * mu * Math.tanh(vl / 0.15), fs = -N * muS * Math.tanh(vs / 0.25);
      const f = [fl * fx - fs * fy, fl * fy + fs * fx, -N];
      fw = [fw[0] + f[0], fw[1] + f[1], fw[2] + f[2]];
      const b = mulT(R, f); mx += cy * b[2] - cz * b[1]; my += cz * b[0] - cx * b[2]; mz += cx * b[1] - cy * b[0];
    }
    const m = this.p.mass, [Jx, Jy, Jz] = this.p.J, w = this.w;
    this.acc = [fw[0] / m, fw[1] / m, fw[2] / m]; // specific force in the world frame
    this.vel = [this.vel[0] + this.acc[0] * dt, this.vel[1] + this.acc[1] * dt, this.vel[2] + (this.acc[2] + G) * dt];
    this.pos = [this.pos[0] + this.vel[0] * dt, this.pos[1] + this.vel[1] * dt, this.pos[2] + this.vel[2] * dt];
    this.w = [w[0] + (mx - (Jz - Jy) * w[1] * w[2]) / Jx * dt, w[1] + (my - (Jx - Jz) * w[2] * w[0]) / Jy * dt, w[2] + (mz - (Jy - Jx) * w[0] * w[1]) / Jz * dt];
    const [a, b, c, d] = this.q, [p, q, r] = this.w, k = dt / 2;
    let n = [a + k * (-b * p - c * q - d * r), b + k * (a * p + c * r - d * q), c + k * (a * q - b * r + d * p), d + k * (a * r + b * q - c * p)];
    const l = Math.hypot(...n); this.q = n.map((v) => v / l);
  }
}

/**
 * 1.5 m electric trainer. Non-dimensional derivatives follow the Aerosonde set in Beard & McLain,
 * "Small Unmanned Aircraft", with mass, geometry and stall angle changed to RC-trainer size.
 */
export const TRAINER = {
  name: '1.5 m trainer', mass: 1.8, J: [0.07, 0.09, 0.14], S: 0.32, b: 1.5, c: 0.215, e: 0.85,
  CL0: 0.23, CLa: 5.61, CLq: 7.95, CLde: 0.13, CD0: 0.038, stall: 0.24, stallM: 50,
  Cm0: 0.0135, Cma: -2.74, Cmq: -38.21, Cmde: -0.99,
  CYb: -0.83, CYdr: 0.19, Clb: -0.13, Clp: -0.51, Clr: 0.25, Clda: 0.17, Cldr: 0.0024, Cnb: 0.073, Cnp: -0.069, Cnr: -0.095, Cnda: -0.011, Cndr: -0.069,
  prop: { area: 0.0507, C: 0.6, k: 27, eff: 0.58 }, throw: 0.44, servoRate: 7,
  restHeight: 0.19, kGround: 900, cGround: 26, rolling: 0.035, maxSink: 4, maxScrape: 3,
  contacts: [[0.28, 0, 0.19, true], [-0.05, 0.2, 0.19, true], [-0.05, -0.2, 0.19, true], [0, 0.75, -0.02, false], [0, -0.75, -0.02, false], [0.42, 0, 0.02, false], [-0.65, 0, 0.0, false], [-0.6, 0, -0.25, false]],
  cells: 4, capacity: 2.2, resistance: 0.045, idlePower: 6,
};

export class Plane extends Body {
  constructor(p = TRAINER) { super(p); this.kind = 'plane'; }
  reset(h) { super.reset(h); this.u = [0, 0, 0, 0]; this.s = [0, 0, 0, 0]; this.motorOk = true; this.va = 0; this.alpha = 0; this.beta = 0; this.thrust = 0; }
  /** u: aileron, elevator, rudder in rad (positive aileron rolls right, positive elevator pitches down), throttle 0..1 */
  aero(dt, va, rho) {
    const P = this.p, s = this.s, u = this.u;
    for (let i = 0; i < 3; i++) s[i] += clamp(clamp(u[i], -P.throw, P.throw) - s[i], -P.servoRate * dt, P.servoRate * dt);
    s[3] += (clamp(this.motorOk ? u[3] : 0, 0, 1) - s[3]) * Math.min(1, dt / 0.12);
    const [da, de, dr, th] = s, V = Math.hypot(...va), Vs = Math.max(V, 1);
    const al = V > 0.5 ? Math.atan2(va[2], va[0]) : 0, be = V > 0.5 ? Math.asin(clamp(va[1] / V, -1, 1)) : 0;
    this.va = V; this.alpha = al; this.beta = be;
    const [p, q, r] = this.w, qS = 0.5 * rho * V * V * P.S, sa = Math.sin(al), ca = Math.cos(al);
    // attached flow blended into flat-plate flow past the stall
    const M = P.stallM, e1 = Math.exp(clamp(-M * (al - P.stall), -40, 40)), e2 = Math.exp(clamp(M * (al + P.stall), -40, 40));
    const sig = (1 + e1 + e2) / ((1 + e1) * (1 + e2)), AR = P.b * P.b / P.S, linear = P.CL0 + P.CLa * al;
    const CL = (1 - sig) * linear + sig * 2 * Math.sign(al) * sa * sa * ca + P.CLq * P.c / (2 * Vs) * q + P.CLde * de;
    const CD = P.CD0 + (1 - sig) * linear * linear / (Math.PI * P.e * AR) + sig * 1.8 * sa * sa;
    this.stalled = sig > 0.5;
    const bh = P.b / (2 * Vs), pr = P.prop;
    let T = 0.5 * rho * pr.area * pr.C * ((pr.k * th) ** 2 - va[0] * Math.abs(va[0]));
    T = Math.max(T, -0.12 * rho * pr.area * va[0] * va[0]); // a stopped or windmilling prop drags a little
    this.thrust = T;
    const vx = Math.max(0, va[0]), vi = T > 0 ? -vx / 2 + Math.sqrt(vx * vx / 4 + T / (2 * rho * pr.area)) : 0;
    this.power = th > 0.01 && this.motorOk ? Math.max(0, T * (vx + vi)) / pr.eff + 8 * th : 0;
    const F = [qS * (-CD * ca + CL * sa) + T, qS * (P.CYb * be + P.CYdr * dr), qS * (-CD * sa - CL * ca)];
    const Mo = [qS * P.b * (P.Clb * be + bh * (P.Clp * p + P.Clr * r) + P.Clda * da + P.Cldr * dr) - 0.02 * T * 0.1,
      qS * P.c * (P.Cm0 + P.Cma * (1 - sig) * al - sig * 0.5 * sa + P.Cmq * P.c / (2 * Vs) * q + P.Cmde * de),
      qS * P.b * (P.Cnb * be + bh * (P.Cnp * p + P.Cnr * r) + P.Cnda * da + P.Cndr * dr)];
    if (this.onGround && !this.held) Mo[2] += clamp((this.steer ?? 0), -1, 1) * Math.min(1, this.vel[0] ** 2 + this.vel[1] ** 2) * 0.8; // nosewheel
    return { F, M: Mo };
  }
  specificWeightDown() { return G; }
}

export const QUAD = {
  name: '450 quadcopter', mass: 1.4, J: [0.0125, 0.0125, 0.023], arm: 0.159, maxThrust: 8.6, torque: 0.016, propArea: 0.0507, eff: 0.6, lag: 0.045, drag: 0.022, dragLin: 0.12,
  restHeight: 0.16, kGround: 900, cGround: 28, rolling: 0.6, maxSink: 3.5, maxScrape: 2.5,
  contacts: [[0.14, 0.14, 0.16, true], [0.14, -0.14, 0.16, true], [-0.14, 0.14, 0.16, true], [-0.14, -0.14, 0.16, true], [0.23, 0.23, -0.03, false], [0.23, -0.23, -0.03, false], [-0.23, 0.23, -0.03, false], [-0.23, -0.23, -0.03, false]],
  cells: 4, capacity: 5, resistance: 0.02, idlePower: 6,
};

export class Quad extends Body {
  constructor(p = QUAD) { super(p); this.kind = 'quad'; }
  reset(h) { super.reset(h); this.u = [0, 0, 0, 0]; this.s = [0, 0, 0, 0]; this.motorFailed = -1; this.va = 0; this.thrust = 0; this.brake = 1; }
  /** u: motor commands 0..1, order front-right, rear-left, front-left, rear-right (ArduCopter X) */
  aero(dt, va, rho) {
    const P = this.p, T = [0, 0, 0, 0]; let sum = 0; this.power = 0;
    for (let i = 0; i < 4; i++) {
      this.s[i] += ((i === this.motorFailed ? 0 : clamp(this.u[i], 0, 1)) - this.s[i]) * Math.min(1, dt / P.lag);
      T[i] = P.maxThrust * this.s[i] * rho / 1.225; sum += T[i];
      this.power += T[i] * Math.sqrt(T[i] / (2 * rho * P.propArea)) / P.eff;
    }
    const V = Math.hypot(...va); this.va = V; this.thrust = sum;
    const k = P.drag * V + P.dragLin, a = P.arm, w = this.w;
    return {
      F: [-k * va[0], -k * va[1], -k * va[2] - sum],
      M: [a * (-T[0] + T[1] + T[2] - T[3]) - 0.012 * w[0], a * (T[0] - T[1] + T[2] - T[3]) - 0.012 * w[1], P.torque * (T[0] + T[1] - T[2] - T[3]) - 0.01 * w[2]],
    };
  }
}
