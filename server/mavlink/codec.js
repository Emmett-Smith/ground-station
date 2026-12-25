// MAVLink v1/v2 encoder and streaming parser over the full ardupilotmega dialect.
import { readFileSync } from 'node:fs';

const dialect = JSON.parse(readFileSync(new URL('./dialect.json', import.meta.url), 'utf8'));
export const enums = dialect.enums;

const SIZE = { char: 1, int8_t: 1, uint8_t: 1, uint8_t_mavlink_version: 1, int16_t: 2, uint16_t: 2, int32_t: 4, uint32_t: 4, float: 4, int64_t: 8, uint64_t: 8, double: 8 };

export function crc16(buf, start, end, crc = 0xffff) { // X.25 (CRC-16/MCRF4XX)
  for (let i = start; i < end; i++) {
    let t = buf[i] ^ (crc & 0xff);
    t = (t ^ (t << 4)) & 0xff;
    crc = ((crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)) & 0xffff;
  }
  return crc;
}

/** CRC_EXTRA from the message definition, as the MAVLink spec computes it. */
export function crcExtra(name, wireFields) {
  let s = Buffer.from(name + ' ', 'latin1');
  let crc = crc16(s, 0, s.length);
  for (const [fname, type, len] of wireFields) {
    s = Buffer.from(`${type.replace('_mavlink_version', '')} ${fname} `, 'latin1');
    crc = crc16(s, 0, s.length, crc);
    if (len) crc = crc16([len], 0, 1, crc);
  }
  return (crc & 0xff) ^ (crc >> 8);
}

export const byId = new Map();
export const byName = new Map();
for (const [idS, m] of Object.entries(dialect.messages)) {
  const id = +idS;
  const fmap = new Map(m.fields.map((f) => [f[0], f]));
  const wire = m.wire.map((n) => fmap.get(n));
  // Extension fields trail the wire order and are left out of CRC_EXTRA; the CRC tells us where they start.
  let base = 0;
  for (let k = wire.length; k > 0; k--) if (crcExtra(m.name, wire.slice(0, k)) === m.crc) { base = k; break; }
  let off = 0, baseSize = 0;
  const layout = wire.map(([name, type, len], i) => {
    const f = { name, type, len, off, size: SIZE[type] };
    off += SIZE[type] * (len || 1);
    if (i === base - 1) baseSize = off;
    return f;
  });
  const def = { id, name: m.name, crc: m.crc, layout, size: off, baseSize, crcVerified: base > 0 };
  byId.set(id, def); byName.set(m.name, def);
}

const read = (b, t, o) => {
  switch (t) {
    case 'uint8_t': case 'uint8_t_mavlink_version': case 'char': return b[o];
    case 'int8_t': return b.readInt8(o);
    case 'uint16_t': return b.readUInt16LE(o);
    case 'int16_t': return b.readInt16LE(o);
    case 'uint32_t': return b.readUInt32LE(o);
    case 'int32_t': return b.readInt32LE(o);
    case 'float': return b.readFloatLE(o);
    case 'double': return b.readDoubleLE(o);
    case 'uint64_t': return Number(b.readBigUInt64LE(o));
    case 'int64_t': return Number(b.readBigInt64LE(o));
  }
};
const RANGE = { uint8_t: [0, 255], int8_t: [-128, 127], uint16_t: [0, 65535], int16_t: [-32768, 32767], uint32_t: [0, 4294967295], int32_t: [-2147483648, 2147483647] };
const write = (b, t, o, v) => {
  const r = RANGE[t];
  if (r) v = Math.min(r[1], Math.max(r[0], Math.round(v) || 0)); // saturate, never wrap
  switch (t) {
    case 'uint8_t': case 'uint8_t_mavlink_version': case 'char': b[o] = v; break;
    case 'int8_t': b.writeInt8(v, o); break;
    case 'uint16_t': b.writeUInt16LE(v, o); break;
    case 'int16_t': b.writeInt16LE(v, o); break;
    case 'uint32_t': b.writeUInt32LE(v, o); break;
    case 'int32_t': b.writeInt32LE(v, o); break;
    case 'float': b.writeFloatLE(v, o); break;
    case 'double': b.writeDoubleLE(v, o); break;
    case 'uint64_t': b.writeBigUInt64LE(BigInt(Math.max(0, Math.round(v))), o); break;
    case 'int64_t': b.writeBigInt64LE(BigInt(Math.round(v)), o); break;
  }
};

export function encode(name, fields, { seq = 0, sysid = 1, compid = 1, version = 2 } = {}) {
  const d = byName.get(name);
  if (!d) throw new Error(`Unknown MAVLink message ${name}`);
  const p = Buffer.alloc(d.size);
  for (const f of d.layout) {
    const v = fields[f.name];
    if (v === undefined) continue;
    if (f.len) {
      if (f.type === 'char') p.write(String(v).slice(0, f.len), f.off, f.len, 'latin1');
      else for (let i = 0; i < f.len; i++) write(p, f.type, f.off + i * f.size, v[i] ?? 0);
    } else write(p, f.type, f.off, v);
  }
  let len, out, h;
  if (version === 1) {
    if (d.id > 255) throw new Error(`${name} needs MAVLink 2`);
    len = d.baseSize; h = 6; out = Buffer.alloc(h + len + 2);
    out[0] = 0xfe; out[1] = len; out[2] = seq; out[3] = sysid; out[4] = compid; out[5] = d.id;
  } else {
    len = d.size; while (len > 1 && p[len - 1] === 0) len--; // v2 trims trailing zeros
    h = 10; out = Buffer.alloc(h + len + 2);
    out[0] = 0xfd; out[1] = len; out[4] = seq; out[5] = sysid; out[6] = compid; out.writeUIntLE(d.id, 7, 3);
  }
  p.copy(out, h, 0, len);
  out.writeUInt16LE(crc16([d.crc], 0, 1, crc16(out, 1, h + len)), h + len);
  return out;
}

function decodePayload(d, buf, start, len) {
  let p = buf.subarray(start, start + Math.min(len, d.size));
  if (p.length < d.size) { const q = Buffer.alloc(d.size); p.copy(q); p = q; }
  const o = {};
  for (const f of d.layout) {
    if (!f.len) o[f.name] = read(p, f.type, f.off);
    else if (f.type === 'char') { const s = p.toString('latin1', f.off, f.off + f.len), z = s.indexOf('\0'); o[f.name] = z < 0 ? s : s.slice(0, z); }
    else { const a = new Array(f.len); for (let i = 0; i < f.len; i++) a[i] = read(p, f.type, f.off + i * f.size); o[f.name] = a; }
  }
  return o;
}

/** Bytes needed for the frame starting at buf[i], 0 if not a frame start, -1 if the header is incomplete. */
export function frameLength(buf, i) {
  if (buf[i] === 0xfe) return i + 1 < buf.length ? buf[i + 1] + 8 : -1;
  if (buf[i] === 0xfd) return i + 2 < buf.length ? buf[i + 1] + 12 + (buf[i + 2] & 1 ? 13 : 0) : -1;
  return 0;
}

/** Decode one complete frame. Returns null when the checksum fails. */
export function decodeFrame(buf, i, total) {
  const v2 = buf[i] === 0xfd, len = buf[i + 1], h = v2 ? 10 : 6;
  if (v2 && buf[i + 2] & ~1) return null; // unknown incompat flags: spec says discard
  const id = v2 ? buf.readUIntLE(i + 7, 3) : buf[i + 5];
  const d = byId.get(id);
  const msg = { id, name: d?.name ?? `UNKNOWN_${id}`, seq: buf[v2 ? i + 4 : i + 2], sysid: buf[v2 ? i + 5 : i + 3], compid: buf[v2 ? i + 6 : i + 4], version: v2 ? 2 : 1, known: !!d, fields: null };
  if (!d) return msg; // cannot check a CRC without the definition
  const crc = crc16([d.crc], 0, 1, crc16(buf, i + 1, i + h + len));
  if (crc !== buf.readUInt16LE(i + h + len)) return null;
  msg.fields = decodePayload(d, buf, i + h, len);
  msg.raw = buf.subarray(i, i + total);
  return msg;
}

/** Streaming parser: feed arbitrary chunks, get whole valid messages, resync after garbage. */
export class Parser {
  constructor() { this.buf = Buffer.alloc(0); this.stats = { ok: 0, badCrc: 0, garbage: 0, lost: 0, unknown: 0 }; this.lastSeq = new Map(); }
  push(chunk) {
    const buf = this.buf.length ? Buffer.concat([this.buf, chunk]) : chunk;
    const out = []; let i = 0;
    while (i < buf.length) {
      const n = frameLength(buf, i);
      if (n === 0) { i++; this.stats.garbage++; continue; }
      if (n < 0 || i + n > buf.length) break;
      const m = decodeFrame(buf, i, n);
      if (!m) { this.stats.badCrc++; i++; continue; }
      if (!m.known) { // could be a false start inside noise: only trust it if another frame follows
        this.stats.unknown++;
        if (i + n < buf.length && frameLength(buf, i + n) === 0) { i++; continue; }
        i += n; continue;
      }
      const key = m.sysid * 256 + m.compid, prev = this.lastSeq.get(key);
      if (prev !== undefined) this.stats.lost += (m.seq - prev - 1) & 0xff;
      this.lastSeq.set(key, m.seq);
      this.stats.ok++; out.push(m); i += n;
    }
    this.buf = i < buf.length ? Buffer.from(buf.subarray(i)) : Buffer.alloc(0);
    return out;
  }
}
