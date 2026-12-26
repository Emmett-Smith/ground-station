// Points the app's requests at the worker instead of a server on your computer.
(() => {
  const here = new URL('../', document.baseURI).href, w = new Worker('engine.js'), calls = new Map(), tiles = new Map(TILES), real = window.fetch.bind(window); let next = 1;
  w.onmessage = ({ data: d }) => { if (d.failed) { document.body.textContent = `The simulator could not load (${d.failed}). Reload to try again.`; return; } calls.get(d.id)?.(d); };
  const ask = (method, url, body, on) => { const id = next++; calls.set(id, on); w.postMessage({ id, method, url, body }); return id; };
  const call = (method, url, body) => new Promise((ok) => { const id = ask(method, url, body, (d) => { calls.delete(id); ok(new Response(d.body, { status: d.status, headers: d.headers })); }); });
  window.fetch = async (u, o = {}) => { if (typeof u !== 'string' || !u.startsWith('/')) return real(u, o); if (u.startsWith('/sites/')) return real(here + 'data' + u, o); if (!u.startsWith('/api/')) return real(u, o); let b = o.body; if (b instanceof Blob) b = await b.arrayBuffer(); return call(o.method ?? 'GET', u, b); };
  window.EventSource = class extends EventTarget { constructor(u) { super(); this.id = ask('GET', u, undefined, ({ chunk }) => { const m = chunk?.match(/^event: (\w+)\ndata: ([^]*)\n\n$/); if (m) this.dispatchEvent(new MessageEvent(m[1], { data: m[2] })); }); } close() { w.postMessage({ id: this.id, close: true }); calls.delete(this.id); } };
  const src = Object.getOwnPropertyDescriptor(HTMLImageElement.prototype, 'src');
  Object.defineProperty(HTMLImageElement.prototype, 'src', { ...src, set(v) { const m = String(v).match(/^\/tiles\/(\d+)\/(\d+)\/(\d+)$/); if (!m) return src.set.call(this, v); const s = tiles.get(m.slice(1).join('/')); if (s) src.set.call(this, `${here}data/sites/${s}/img/${m[1]}/${m[2]}-${m[3]}.jpg`); else setTimeout(() => this.dispatchEvent(new Event('error')), 0); } });
  // Download links ask the worker for the file, then save it.
  const save = async (a) => { const r = await call('GET', a.getAttribute('href')), b = await r.blob(), n = r.headers.get('content-disposition')?.match(/filename="(.+)"/)?.[1] ?? 'flight', x = document.createElement('a'); x.href = URL.createObjectURL(b); x.download = n; x.click(); setTimeout(() => URL.revokeObjectURL(x.href), 5000); };
  addEventListener('click', (e) => { const a = e.target.closest?.('a[href^="/api/"]'); if (a) { e.preventDefault(); save(a); } }, true);
})();
