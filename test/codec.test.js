import test from 'node:test'; import assert from 'node:assert/strict'; import { readFileSync } from 'node:fs';
import { encode, Parser, byId } from '../server/mavlink/codec.js';
const frames = JSON.parse(readFileSync(new URL('./pymavlink-frames.json', import.meta.url)));
const close = (a, b) => (Array.isArray(b) ? b.every((v, i) => close(a[i], v)) : typeof b === 'number' ? Math.abs(a - b) <= Math.abs(b) * 1e-6 + 1e-9 : a === b);
const asChar = (n, v) => ([...byId.values()].find((d) => d.name === n[0]).layout.find((f) => f.name === n[1]), v);
test('every definition reproduces its official checksum seed', () => { assert.equal(byId.size, 301); assert.ok([...byId.values()].every((d) => d.crcVerified)); });
test('decodes and encodes every message exactly as pymavlink does', () => {
  for (const f of frames) {
    const raw = Buffer.from(f.v2, 'hex'), p = new Parser(), [m] = p.push(raw); assert.ok(m, f.name); assert.equal(m.name, f.name); assert.equal(m.sysid, 7);
    const fields = { ...f.fields }; for (const [k, v] of Object.entries(fields)) { const w = typeof v === 'string' && typeof m.fields[k] === 'number' ? v.charCodeAt(0) : v; fields[k] = asChar([f.name, k], w); assert.ok(close(m.fields[k], w), `${f.name}.${k}: ${m.fields[k]} vs ${w}`); }
    assert.equal(encode(f.name, fields, { seq: m.seq, sysid: 7, compid: 9 }).toString('hex'), f.v2, f.name);
  }
});
test('survives split chunks, noise and corruption', () => {
  const a = encode('ATTITUDE', { roll: 0.5 }, { seq: 1 }), b = encode('VFR_HUD', { airspeed: 15 }, { seq: 2, version: 1 }), bad = Buffer.from(encode('ATTITUDE', { roll: 9 }, { seq: 3 })); bad[15] ^= 0xff; const c = encode('STATUSTEXT', { severity: 2, text: 'hello' }, { seq: 5 });
  const stream = Buffer.concat([Buffer.from([0xfd, 3, 0x55]), a, Buffer.from('noise'), b, bad, c, a]), p = new Parser(), got = []; for (const x of stream) got.push(...p.push(Buffer.from([x])));
  assert.deepEqual(got.map((m) => m.name), ['ATTITUDE', 'VFR_HUD', 'STATUSTEXT', 'ATTITUDE']); assert.equal(got[2].fields.text, 'hello'); assert.ok(p.stats.badCrc >= 1); assert.ok(p.stats.lost >= 2);
});
test('random bytes never crash the parser', () => { const p = new Parser(); let s = 1; for (let i = 0; i < 300; i++) p.push(Buffer.from(Array.from({ length: 200 }, () => { s = (s * 16807) % 2147483647; return s % 7 === 0 ? 0xfd : s & 255; }))); assert.ok(p.buf.length < 400); });
