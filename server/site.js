import { readFileSync, readdirSync, existsSync } from 'node:fs';
import { Terrain } from '../shared/terrain.js';
const root = new URL('../data/sites/', import.meta.url).pathname;
export const listSites = () => readdirSync(root).filter((d) => existsSync(`${root}${d}/site.json`)).map((d) => JSON.parse(readFileSync(`${root}${d}/site.json`, 'utf8')));
const cache = new Map();
export function loadTerrain(id) {
  if (!/^[a-z0-9-]+$/.test(id) || !existsSync(`${root}${id}/site.json`)) throw new Error(`Unknown site ${id}`);
  if (!cache.has(id)) { const b = readFileSync(`${root}${id}/dem.bin`); cache.set(id, new Terrain(JSON.parse(readFileSync(`${root}${id}/site.json`, 'utf8')), new Int16Array(b.buffer.slice(b.byteOffset, b.byteOffset + b.length)))); }
  return cache.get(id);
}
