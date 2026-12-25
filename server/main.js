// Local web server. Listens on 127.0.0.1 only.
import { createServer } from 'node:http';
import { createReadStream, existsSync, statSync, mkdirSync, writeFileSync, readdirSync } from 'node:fs';
import { join, normalize, extname } from 'node:path';
import { Station, UserError } from './gcs/station.js';
import { readTlog } from './gcs/tlog.js';
import { listSites } from './site.js';

const ROOT = new URL('..', import.meta.url).pathname;
const TYPES = { '.html': 'text/html; charset=utf-8', '.js': 'text/javascript; charset=utf-8', '.css': 'text/css; charset=utf-8', '.json': 'application/json', '.jpg': 'image/jpeg', '.ttf': 'font/ttf', '.bin': 'application/octet-stream', '.svg': 'image/svg+xml', '.txt': 'text/plain' };

export function start({ port = 8420, flightsDir = join(ROOT, 'flights'), samplesDir = join(ROOT, 'samples'), settingsPath = join(ROOT, 'flights/.settings.json'), quiet = false } = {}) {
  const station = new Station({ flightsDir, samplesDir, settingsPath }), clients = new Set(); let last = performance.now(), frame = 0;

  // ---- simulation and broadcast loop, 50 Hz in, 20 Hz out ----
  const beat = setInterval(() => {
    const now = performance.now(), dt = (now - last) / 1000; last = now; frame++;
    const parked = station.source.kind === 'sim' && !station.source.vehicle.armed && !clients.size;
    if (!parked) try { station.tick(dt); } catch (e) { console.error(e); }
    const busy = station.state.s.armed || station.source.kind !== 'sim';
    if (clients.size && (busy ? frame % 5 === 0 || frame % 5 === 2 : frame % 10 === 0)) broadcast(); // 20 Hz flying, 5 Hz parked
  }, 20);
  const packet = (event, data) => `event: ${event}\ndata: ${JSON.stringify(data)}\n\n`;
  function hello(c) { c.epoch = station.epochId; c.trackVersion = station.state.trackVersion; c.logId = station.alerts.nextId - 1; c.missionVersion = station.state.missionVersion; c.res.write(packet('sync', { track: station.state.track, log: station.alerts.log, mission: station.state.missionItems(), limits: station.alerts.limits, settings: station.settings, sites: listSites() })); }
  function broadcast() {
    const snap = station.snapshot(), pts = station.state.fresh; station.state.fresh = [];
    const same = new Map();
    for (const c of clients) {
      if (c.res.writableLength > 1e6) continue; // a stalled tab must not grow memory; it resyncs later
      if (c.epoch !== station.epochId || c.trackVersion !== station.state.trackVersion || c.stale) { c.stale = false; hello(c); }
      const mission = c.missionVersion !== station.state.missionVersion, k = `${c.logId}:${mission}`; if (!same.has(k)) same.set(k, packet('state', { ...snap, pts, log: station.alerts.log.filter((e) => e.id > c.logId), mission: mission ? station.state.missionItems() : undefined }));
      c.res.write(same.get(k)); c.logId = snap.logId; c.missionVersion = station.state.missionVersion;
    }
  }

  // ---- imagery ----
  const cacheDir = join(ROOT, 'data/tile-cache'); let cacheBytes = null;
  async function tile(res, z, x, y) {
    for (const s of listSites()) { const f = join(ROOT, `data/sites/${s.id}/img/${z}/${x}-${y}.jpg`); if (existsSync(f)) return file(res, f, 604800); }
    const f = join(cacheDir, `${z}-${x}-${y}.jpg`); if (existsSync(f)) return file(res, f, 604800);
    if (!station.settings.onlineImagery || z > 16) return send(res, 404, 'no tile', 'text/plain');
    try {
      const r = await fetch(`https://basemap.nationalmap.gov/arcgis/rest/services/USGSImageryOnly/MapServer/tile/${z}/${y}/${x}`, { signal: AbortSignal.timeout(8000) }); if (!r.ok) throw new Error(r.status);
      const b = Buffer.from(await r.arrayBuffer()); mkdirSync(cacheDir, { recursive: true }); cacheBytes ??= readdirSync(cacheDir).reduce((a, n) => a + statSync(join(cacheDir, n)).size, 0);
      if (cacheBytes < 200e6) { writeFileSync(f, b); cacheBytes += b.length; } send(res, 200, b, 'image/jpeg');
    } catch { send(res, 404, 'no tile', 'text/plain'); }
  }
  const send = (res, code, body, type = 'application/json', extra = {}) => { res.writeHead(code, { 'content-type': type, 'cache-control': 'no-store', 'x-content-type-options': 'nosniff', ...extra }); res.end(typeof body === 'object' && !Buffer.isBuffer(body) ? JSON.stringify(body) : body); };
  function file(res, path, maxAge = 0, extra = {}) { if (!existsSync(path) || !statSync(path).isFile()) return send(res, 404, 'Not found', 'text/plain'); res.writeHead(200, { 'content-type': TYPES[extname(path)] ?? 'application/octet-stream', 'content-length': statSync(path).size, 'cache-control': maxAge ? `max-age=${maxAge}` : 'no-cache', ...extra }); createReadStream(path).pipe(res); }
  const body = (req, max) => new Promise((ok, fail) => { const a = []; let n = 0; req.on('data', (c) => { n += c.length; if (n > max) { fail(new UserError('That file is too large.')); req.destroy(); } else a.push(c); }); req.on('end', () => ok(Buffer.concat(a))); req.on('error', fail); });

  const server = createServer(async (req, res) => {
    try {
      const own = [`127.0.0.1:${server.address().port}`, `localhost:${server.address().port}`];
      if (!own.includes(req.headers.host)) return send(res, 403, { error: 'This server only answers its own address.' }); // stops other sites reaching in through DNS tricks
      if (req.method !== 'GET' && req.headers.origin && !own.some((h) => req.headers.origin === `http://${h}`)) return send(res, 403, { error: 'Cross-site request refused.' });
      const url = new URL(req.url, 'http://x'), p = decodeURIComponent(url.pathname);
      if (p === '/api/stream') {
        res.writeHead(200, { 'content-type': 'text/event-stream', 'cache-control': 'no-store', connection: 'keep-alive' }); const c = { res, stale: true }; clients.add(c); last = performance.now(); req.on('close', () => clients.delete(c)); return;
      }
      if (p.startsWith('/api/')) return await api(req, res, p.slice(5), url.searchParams);
      const t = p.match(/^\/tiles\/(\d+)\/(\d+)\/(\d+)$/); if (t) return await tile(res, +t[1], +t[2], +t[3]);
      const base = p.startsWith('/shared/') ? ROOT : p.startsWith('/sites/') ? join(ROOT, 'data') : join(ROOT, 'public'), full = normalize(join(base, p === '/' ? 'index.html' : p));
      if (!full.startsWith(base)) return send(res, 404, 'Not found', 'text/plain');
      return file(res, full, /\/(vendor|fonts|sites)\//.test(p) ? 86400 : 0);
    } catch (e) { if (res.headersSent) return res.destroy(); const mine = e instanceof UserError; if (!mine) console.error(e); send(res, mine ? 400 : e instanceof SyntaxError || e instanceof URIError ? 400 : 500, { error: mine ? e.message : e.message?.startsWith('No MAVLink') || e.message?.startsWith('This log') ? e.message : 'Something went wrong in the server. See its window for details.' }); }
  });
  async function api(req, res, p, q) {
    if (!station.recorder && station.closing) await station.closing; // a flight that just ended must be fully on disk before it is read
    if (req.method === 'GET') {
      if (p === 'flights') return send(res, 200, station.flights());
      if (p === 'flight') return send(res, 200, station.flight(q.get('name')));
      if (p === 'inspector') return send(res, 200, { t: station.source.t, stats: station.parser.stats, messages: [...station.state.inspector.values()].map(({ name, id, sysid, count, rate, t, fields }) => ({ name, id, sysid, count, rate, t, fields })) });
      if (p === 'export') { const name = q.get('name'), f = q.get('format'), path = station.flightPath(name), as = (n) => ({ 'content-disposition': `attachment; filename="${n}"` }); if (f === 'tlog') return file(res, path, 0, as(name)); if (!['csv', 'kml'].includes(f)) throw new UserError('Choose tlog, csv or kml.'); return send(res, 200, station.export(name, f), 'text/plain; charset=utf-8', as(name.replace(/tlog$/i, f))); }
      if (p === 'state') return send(res, 200, station.snapshot());
    }
    if (req.method === 'POST') {
      if (p === 'import') { const b = await body(req, 400e6), name = String(q.get('name') ?? '').replace(/[^\w .()-]/g, '_').replace(/(\.tlog)?$/i, '.tlog'); if (!readTlog(b.subarray(0, 2e6)).length) throw new UserError('No MAVLink messages found in this file. It should be a .tlog.'); let n = name; for (let i = 2; existsSync(join(flightsDir, n)); i++) n = name.replace(/\.tlog$/i, ` (${i}).tlog`); writeFileSync(join(flightsDir, n), b, { flag: 'wx' }); return send(res, 200, { name: n }); }
      const b = JSON.parse((await body(req, 2e6)).toString() || '{}');
      switch (p) {
        case 'command': await station.command(b); break;
        case 'mission': await station.uploadMission(b.items); break;
        case 'sim': station.sim(b); break;
        case 'source': if (b.kind === 'sim') station.useSim(b); else if (b.kind === 'replay') station.useReplay(b.name); else if (b.kind === 'listen') station.useListen(b.port); else throw new UserError('Unknown source.'); break;
        case 'replay': { const s = station.source; if (s.kind !== 'replay') throw new UserError('No replay is open.'); if (b.rate) s.rate = Math.max(0.25, Math.min(16, +b.rate || 1)); if (Number.isFinite(b.seek)) s.seek(b.seek); if (b.playing !== undefined) { if (b.playing && s.t >= s.duration) s.seek(0); s.playing = !!b.playing; } break; }
        case 'record': if (b.on) station.startRecording(); else await station.stopRecording(); break;
        case 'limits': station.setLimits(b); break;
        case 'settings': for (const k of ['autoRecord', 'onlineImagery']) if (k in b) station.settings[k] = !!b[k]; station.saveSettings(); break;
        case 'acknowledge': station.alerts.acknowledge(b.key); break;
        case 'delete-flight': station.deleteFlight(b.name); break;
        default: return send(res, 404, { error: 'Unknown request.' });
      }
      return send(res, 200, { ok: true });
    }
    send(res, 404, { error: 'Unknown request.' });
  }
  const stop = async () => { clearInterval(beat); await station.stopRecording(); station.source.close(); for (const c of clients) c.res.end(); server.closeAllConnections?.(); await new Promise((r) => server.close(r)); };
  return new Promise((ok, fail) => { server.once('error', fail); server.listen(port, '127.0.0.1', () => { if (!quiet) console.log(`Ground station ready: http://127.0.0.1:${server.address().port}\nPress Control-C to stop.`); ok({ server, station, stop, port: server.address().port }); }); });
}

if (process.argv[1] && import.meta.url === new URL(`file://${process.argv[1]}`).href) {
  const port = +(process.env.PORT || 8420);
  start({ port }).then(({ stop }) => { for (const s of ['SIGINT', 'SIGTERM']) process.on(s, () => stop().then(() => process.exit(0))); }, (e) => { console.error(e.code === 'EADDRINUSE' ? `Port ${port} is already in use. The ground station may already be running at http://127.0.0.1:${port}` : e.message); process.exit(1); });
}
