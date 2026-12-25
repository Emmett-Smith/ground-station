// Download one flying site's terrain and imagery so the app works offline.
//   node scripts/fetch-site.js <id> "<name>" <homeLat> <homeLon> [radiusTilesZ14=2]
// Terrain: AWS Terrain Tiles (USGS 3DEP). Imagery: USGS The National Map, public domain.
import { inflateSync } from 'node:zlib';
import { mkdirSync, writeFileSync, existsSync } from 'node:fs';

const [id, name, latS, lonS, rS = '2'] = process.argv.slice(2);
if (!lonS) { console.error('usage: fetch-site.js <id> <name> <lat> <lon> [radius]'); process.exit(1); }
const lat = +latS, lon = +lonS, R = +rS, Z = 14;
const dir = new URL(`../data/sites/${id}/`, import.meta.url).pathname;
mkdirSync(dir, { recursive: true });
const tx = (z) => (lon + 180) / 360 * 2 ** z;
const ty = (z) => (1 - Math.asinh(Math.tan(lat * Math.PI / 180)) / Math.PI) / 2 * 2 ** z;
const x0 = Math.floor(tx(Z)) - R, y0 = Math.floor(ty(Z)) - R, n = 2 * R + 1;

async function get(url) {
  for (let i = 0; ; i++) {
    try {
      const r = await fetch(url, { signal: AbortSignal.timeout(20000) });
      if (!r.ok) throw new Error(`${r.status} ${url}`);
      return Buffer.from(await r.arrayBuffer());
    } catch (e) { if (i >= 3) throw e; await new Promise((f) => setTimeout(f, 800 * (i + 1))); }
  }
}
function decodePng(buf) { // 8-bit RGB(A), non-interlaced: all terrarium tiles
  let p = 8, w, h, ch; const idat = [];
  while (p < buf.length) {
    const len = buf.readUInt32BE(p), t = buf.toString('latin1', p + 4, p + 8), d = buf.subarray(p + 8, p + 8 + len);
    if (t === 'IHDR') { w = d.readUInt32BE(0); h = d.readUInt32BE(4); if (d[8] !== 8 || d[12]) throw new Error('unsupported png'); ch = d[9] === 6 ? 4 : d[9] === 2 ? 3 : 0; if (!ch) throw new Error('unsupported png colour'); }
    if (t === 'IDAT') idat.push(d);
    p += 12 + len;
  }
  const raw = inflateSync(Buffer.concat(idat)), st = w * ch, out = Buffer.alloc(st * h);
  for (let y = 0; y < h; y++) {
    const f = raw[y * (st + 1)];
    for (let i = 0; i < st; i++) {
      const a = i >= ch ? out[y * st + i - ch] : 0, b = y ? out[(y - 1) * st + i] : 0, c = y && i >= ch ? out[(y - 1) * st + i - ch] : 0;
      let v = raw[y * (st + 1) + 1 + i];
      if (f === 1) v += a; else if (f === 2) v += b; else if (f === 3) v += (a + b) >> 1;
      else if (f === 4) { const q = a + b - c, pa = Math.abs(q - a), pb = Math.abs(q - b), pc = Math.abs(q - c); v += pa <= pb && pa <= pc ? a : pb <= pc ? b : c; }
      out[y * st + i] = v & 255;
    }
  }
  return { w, h, ch, px: out };
}
const S = n * 256, dem = new Int16Array(S * S);
for (let j = 0; j < n; j++) for (let i = 0; i < n; i++) {
  const { px, ch } = decodePng(await get(`https://s3.amazonaws.com/elevation-tiles-prod/terrarium/${Z}/${x0 + i}/${y0 + j}.png`));
  for (let y = 0; y < 256; y++) for (let x = 0; x < 256; x++) {
    const k = (y * 256 + x) * ch;
    dem[(j * 256 + y) * S + i * 256 + x] = Math.round((px[k] * 256 + px[k + 1] + px[k + 2] / 256 - 32768) * 10);
  }
}
writeFileSync(dir + 'dem.bin', Buffer.from(dem.buffer));
const jobs = [];
for (let z = 12; z <= 16; z++) {
  const s = 2 ** (z - Z), xa = Math.floor(x0 * s), xb = Math.ceil((x0 + n) * s) - 1, ya = Math.floor(y0 * s), yb = Math.ceil((y0 + n) * s) - 1;
  for (let y = ya; y <= yb; y++) for (let x = xa; x <= xb; x++) jobs.push([z, x, y]);
}
let bytes = 0;
await Promise.all([0, 1, 2, 3].map(async () => {
  for (let j; (j = jobs.pop());) {
    const [z, x, y] = j, f = `${dir}img/${z}/${x}-${y}.jpg`;
    if (existsSync(f)) continue;
    mkdirSync(`${dir}img/${z}`, { recursive: true });
    const b = await get(`https://basemap.nationalmap.gov/arcgis/rest/services/USGSImageryOnly/MapServer/tile/${z}/${y}/${x}`);
    bytes += b.length; writeFileSync(f, b);
  }
}));
writeFileSync(dir + 'site.json', JSON.stringify({ id, name, home: { lat, lon }, padRadius: 130, padBlend: 120, dem: { z: Z, x0, y0, tiles: n, size: S, unit: 0.1 }, imagery: { minZoom: 12, maxZoom: 16 }, credit: 'Imagery: USGS The National Map. Terrain: USGS 3DEP via AWS Terrain Tiles.' }, null, 2) + '\n');
console.log(id, 'dem', S, 'imagery', (bytes / 1e6).toFixed(1), 'MB');
