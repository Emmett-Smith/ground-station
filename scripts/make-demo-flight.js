// Fly the sample flight headless, faster than real time, and save it as samples/demo-flight.tlog.
import { rmSync, mkdirSync, renameSync, readdirSync } from 'node:fs';
import { Station } from '../server/gcs/station.js';
import { CMD, item } from '../shared/mission.js';
import { LocalFrame } from '../shared/geo.js';
const tmp = new URL('../samples/.tmp/', import.meta.url).pathname; mkdirSync(tmp, { recursive: true });
const st = new Station({ flightsDir: tmp }); st.useSim({ vehicle: 'plane', site: 'stanford' }); st.sim({ wind: { speed: 4, from: 290, gust: 1 } });
const h = st.terrain.site.home, f = new LocalFrame(h.lat, h.lon), at = (n, e) => { const [lat, lon] = f.toLL(n, e); return { lat, lon }; };
await st.uploadMission([item(CMD.TAKEOFF, { alt: 50 }), item(16, { ...at(-250, -350), alt: 90 }), item(16, { ...at(-900, -500), alt: 150 }), item(CMD.LOITER_TURNS, { ...at(-1420, -330), alt: 180, p1: 2, p3: 90 }), item(16, { ...at(-900, 250), alt: 140 }), item(16, { ...at(-250, 350), alt: 80 }), item(CMD.RTL)]);
await st.command({ type: 'arm' }); await st.command({ type: 'start-mission' });
while (st.source.vehicle.armed && st.source.t < 900) st.tick(0.1);
for (let i = 0; i < 20; i++) st.tick(0.1);
const name = st.recorder?.name; console.log('landed', !st.source.vehicle.crashed, 'at', st.source.t.toFixed(0), 's', st.alerts.log.filter((e) => e.level === 'warning').map((e) => e.text));
for (let i = 0; i < 30; i++) st.tick(0.1); await new Promise((r) => setTimeout(r, 300));
renameSync(tmp + readdirSync(tmp).find((n) => n.endsWith('.tlog')), new URL('../samples/demo-flight.tlog', import.meta.url).pathname); rmSync(tmp, { recursive: true });
const a = st.flights; st.samplesDir = new URL('../samples/', import.meta.url).pathname; const r = st.flight('demo-flight.tlog'); delete r.series; console.log(JSON.stringify({ ...r, events: r.events.map((e) => `${e.t.toFixed(0)} ${e.level[0]} ${e.text}`) }, null, 1));
