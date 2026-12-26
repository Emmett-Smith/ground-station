// The whole ground station server, unchanged, running in this browser tab.
import { Buffer } from 'buffer/';
import { put } from './shims/fs.js';
import { request } from './shims/http.js';
globalThis.Buffer = Buffer; globalThis.process = { argv: [], env: {}, exit() {}, on() {} };
const root = new URL('../', self.location.href), open = new Map(), waiting = []; let ready = false;
const run = (m) => { if (m.close) { open.get(m.id)?.(); open.delete(m.id); } else open.set(m.id, request(m, (r, t) => self.postMessage(r, t ?? []))); };
self.onmessage = ({ data }) => (ready ? run(data) : waiting.push(data));
(async () => {
  await Promise.all(FILES.map(async (f) => { const r = await fetch(new URL(f, root)); if (!r.ok) throw new Error(`${f}: ${r.status}`); put('/app/' + f, new Uint8Array(await r.arrayBuffer())); }));
  put('/app/flights/.settings.json', JSON.stringify({ onlineImagery: false }));
  const { start } = await import('../server/main.js'); await start({ quiet: true }); ready = true; waiting.splice(0).forEach(run);
})().catch((e) => { console.error(e); self.postMessage({ failed: e.message }); });
