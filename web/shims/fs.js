// The part of node:fs the server uses, kept in memory. Flights recorded on the website disappear when the page closes.
import { Buffer } from 'buffer/';
export const files = new Map(); // path -> { b: Buffer, t: ms }
const P = (p) => String(p instanceof URL ? p.pathname : p).replace(/\/+/g, '/').replace(/(.)\/$/, '$1'), dirs = new Set();
export const put = (p, b) => files.set(P(p), { b: Buffer.from(b), t: Date.now() });
const need = (p) => { const f = files.get(P(p)); if (!f) { const e = new Error(`ENOENT: ${p}`); e.code = 'ENOENT'; throw e; } return f; };
const under = (p) => { const d = P(p) + '/'; return new Set([...files.keys()].filter((k) => k.startsWith(d)).map((k) => k.slice(d.length).split('/')[0])); };
export const existsSync = (p) => files.has(P(p)) || dirs.has(P(p)) || under(p).size > 0;
export const readdirSync = (p) => [...under(p)];
export const statSync = (p) => { const f = files.get(P(p)); if (!f && existsSync(p)) return { isFile: () => false, size: 0, mtimeMs: 0 }; const { b, t } = need(p); return { isFile: () => true, size: b.length, mtimeMs: t }; };
export const readFileSync = (p, enc) => { const { b } = need(p); return enc ? b.toString('utf8') : b; };
export const writeFileSync = (p, d) => { put(p, d); };
export const unlinkSync = (p) => { need(p); files.delete(P(p)); };
export const mkdirSync = (p) => { dirs.add(P(p)); };
export function createWriteStream(p) { const parts = []; put(p, ''); return { on() { return this; }, write(d) { parts.push(Buffer.from(d)); return true; }, end(done) { put(p, Buffer.concat(parts)); done?.(); } }; }
export function createReadStream(p) { return { pipe(res) { res.end(need(p).b); } }; }
