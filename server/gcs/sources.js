// Where telemetry comes from. Only SimSource can carry anything back to a vehicle, and it is an
// in-process function call: there is no socket, serial port or other path to real hardware in this app.
import { createSocket } from 'node:dgram';
import { SimVehicle } from '../sim/vehicle.js';

export class SimSource {
  kind = 'sim';
  constructor({ vehicle = 'plane', terrain, wind, onBytes }) {
    this.vehicle = new SimVehicle({ kind: vehicle, terrain, onBytes, seed: (Date.now() / 1000) | 0 }); if (wind) this.vehicle.setWind(wind);
    this.rate = 1; this.paused = false; this.queue = []; this.busy = false; this.epoch = Date.now();
  }
  get t() { return this.vehicle.t; }
  epochMs(t = this.t) { return this.epoch + t * 1000; }
  tick(dt) { if (!this.paused) this.vehicle.advance(Math.min(dt, 0.25) * this.rate); }
  /** To the simulated vehicle, in memory. Queued so replies cannot nest. */
  transmit(bytes) { this.queue.push(bytes); if (this.busy) return; this.busy = true; try { while (this.queue.length) this.vehicle.receive(this.queue.shift()); } finally { this.busy = false; } }
  info() { const v = this.vehicle; return { kind: 'sim', vehicle: v.kind, name: v.body.p.name, rate: this.rate, paused: this.paused, wind: v.wind, fail: v.fail, truth: v.truth(), crashed: !!v.crashed, flying: v.flying }; }
  close() {}
}

export class ReplaySource {
  kind = 'replay';
  constructor({ name, frames, feed, onSeek }) { this.name = name; this.frames = frames; this.feed = feed; this.onSeek = onSeek; this.t0 = frames[0].t; this.duration = frames[frames.length - 1].t - this.t0; this.t = 0; this.i = 0; this.rate = 1; this.playing = true; }
  epochMs(t = this.t) { return (this.t0 + t) * 1000; }
  tick(dt) { if (!this.playing) return; this.t = Math.min(this.duration, this.t + dt * this.rate); this.run(); if (this.t >= this.duration) this.playing = false; }
  run() { while (this.i < this.frames.length && this.frames[this.i].t - this.t0 <= this.t) { const f = this.frames[this.i++]; this.feed(f.m, f.t - this.t0); } }
  seek(t) { t = Math.max(0, Math.min(this.duration, t)); if (t < this.t) { this.i = 0; this.onSeek(); } this.t = t; this.run(); }
  info() { return { kind: 'replay', name: this.name, t: this.t, duration: this.duration, rate: this.rate, playing: this.playing }; }
  close() {}
}

/** Receive-only UDP on this Mac's loopback address. Never writes to the socket. */
export class ListenSource {
  kind = 'listen';
  constructor({ port = 14550, onBytes, onError }) {
    this.port = port; this.start = Date.now(); this.packets = 0; this.ready = false;
    this.socket = createSocket('udp4'); this.socket.on('message', (b) => { this.packets++; onBytes(b, this.t); }); this.socket.on('error', (e) => { this.error = e.code === 'EADDRINUSE' ? `Port ${port} is in use by another program.` : e.message; onError?.(this.error); this.close(); });
    this.socket.bind(port, '127.0.0.1', () => { this.ready = true; });
  }
  get t() { return (Date.now() - this.start) / 1000; }
  epochMs(t = this.t) { return this.start + t * 1000; }
  tick() {}
  info() { return { kind: 'listen', port: this.port, packets: this.packets, error: this.error ?? null }; }
  close() { if (!this.closed) { this.closed = true; try { this.socket.close(); } catch { /* already closed */ } } }
}
