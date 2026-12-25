// Navigation filter: one Kalman filter per world axis with state [position, velocity, accelerometer bias].
import { clamp } from '../../shared/geo.js';

export class AxisKF {
  constructor(qAcc, qBias) { this.qA = qAcc * qAcc; this.qB = qBias * qBias; this.reset(0); }
  reset(p, v = 0) { this.x = [p, v, 0]; this.P = [[4, 0, 0], [0, 1, 0], [0, 0, 0.04]]; this.ratio = 0; }
  predict(a, dt) {
    const x = this.x, P = this.P, acc = a - x[2];
    x[0] += x[1] * dt + 0.5 * acc * dt * dt; x[1] += acc * dt;
    const F = [[1, dt, -0.5 * dt * dt], [0, 1, -dt], [0, 0, 1]], A = [[0, 0, 0], [0, 0, 0], [0, 0, 0]], N = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) for (let k = 0; k < 3; k++) A[i][j] += F[i][k] * P[k][j];
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) for (let k = 0; k < 3; k++) N[i][j] += A[i][k] * F[j][k];
    N[0][0] += this.qA * dt ** 4 / 4; N[0][1] += this.qA * dt ** 3 / 2; N[1][0] = N[0][1]; N[1][1] += this.qA * dt * dt; N[2][2] += this.qB * dt;
    this.P = N;
  }
  /** Measure state element h (0 position, 1 velocity). Rejects outliers past 5 sigma. */
  update(h, z, sigma) {
    const P = this.P, S = P[h][h] + sigma * sigma, y = z - this.x[h], ratio = y * y / S;
    this.ratio += (ratio - this.ratio) * 0.1;
    if (ratio > 25) { for (let i = 0; i < 2; i++) P[i][i] *= 1.02; return false; } // open up so a real jump is accepted in time
    const K = [P[0][h] / S, P[1][h] / S, P[2][h] / S], row = [...P[h]];
    for (let i = 0; i < 3; i++) { this.x[i] += K[i] * y; for (let j = 0; j < 3; j++) P[i][j] -= K[i] * row[j]; }
    this.x[2] = clamp(this.x[2], -0.6, 0.6);
    return true;
  }
}

export class NavFilter {
  constructor() { this.n = new AxisKF(0.35, 0.003); this.e = new AxisKF(0.35, 0.003); this.d = new AxisKF(0.35, 0.003); }
  reset(pos) { this.n.reset(pos[0]); this.e.reset(pos[1]); this.d.reset(pos[2]); }
  predict(acc, dt) { this.n.predict(acc[0], dt); this.e.predict(acc[1], dt); this.d.predict(acc[2], dt); }
  gps(pos, vel, sigP, sigV) { this.n.update(0, pos[0], sigP); this.e.update(0, pos[1], sigP); this.d.update(0, pos[2], sigP * 2.5); this.n.update(1, vel[0], sigV); this.e.update(1, vel[1], sigV); this.d.update(1, vel[2], sigV * 1.5); }
  baro(d, s) { this.d.update(0, d, s); }
  velocity(vn, ve, s) { this.n.update(1, vn, s); this.e.update(1, ve, s); }
  /** Grow the covariance for a constant velocity error sv (m/s) and a constant acceleration error sa (m/s2), t seconds in. */
  unaided(t, dt, sv, sa) { for (const k of [this.n, this.e]) { k.P[0][0] += 2 * sv * sv * t * dt; if (!sv) k.P[1][1] += 2 * sa * sa * Math.min(t, 60) * dt; } }
  get pos() { return [this.n.x[0], this.e.x[0], this.d.x[0]]; }
  get vel() { return [this.n.x[1], this.e.x[1], this.d.x[1]]; }
  /** One-sigma horizontal position uncertainty, metres. */
  get sigmaH() { return Math.sqrt(this.n.P[0][0] + this.e.P[0][0] + 2.4); } // plus GPS wander, which averaging cannot remove
  get sigmaV() { return Math.sqrt(this.d.P[0][0]); }
}
