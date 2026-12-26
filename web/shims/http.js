// The part of node:http the server uses. Requests come from the page as messages instead of over a network.
import { Buffer } from 'buffer/';
let handler;
export function createServer(f) { handler = f; const s = { once() { return s; }, listen(port, host, ok) { ok(); return s; }, address: () => ({ port: 8420 }), close: (d) => d?.(), closeAllConnections() {} }; return s; }
export function request({ id, method, url, body }, post) {
  const on = {}, req = { method, url, headers: { host: '127.0.0.1:8420' }, on(e, f) { on[e] = f; if (e === 'end') queueMicrotask(() => { if (body !== undefined) on.data?.(Buffer.from(body)); f(); }); return req; }, destroy() {} };
  let status = 200, headers = {}; const parts = [];
  const res = { headersSent: false, writableLength: 0, writeHead(c, h) { status = c; headers = h ?? {}; res.headersSent = true; return res; }, write(s) { post({ id, chunk: s }); return true; }, end(d) { if (d !== undefined) parts.push(Buffer.from(d)); const b = Buffer.concat(parts), a = b.buffer.slice(b.byteOffset, b.byteOffset + b.length); post({ id, status, headers, body: a }, [a]); }, destroy() { post({ id, status: 500, headers: {}, body: new ArrayBuffer(0) }); } };
  handler(req, res); return () => on.close?.();
}
