// Terrain elevation from a bundled web-mercator height grid, with the launch pad levelled.
import { mercX, mercY, LocalFrame } from './geo.js';

export class Terrain {
  constructor(site, grid) {
    this.site = site; this.grid = grid; this.S = site.dem.size;
    this.scale = 2 ** site.dem.z * 256;
    this.ox = site.dem.x0 * 256; this.oy = site.dem.y0 * 256;
    this.frame = new LocalFrame(site.home.lat, site.home.lon);
    this.homeAlt = this.raw(site.home.lat, site.home.lon);
  }
  /** Height straight from the grid, or null outside it. */
  raw(lat, lon) {
    const x = mercX(lon) * this.scale - this.ox - 0.5, y = mercY(lat) * this.scale - this.oy - 0.5, S = this.S;
    if (!(x >= 0 && y >= 0 && x < S - 1 && y < S - 1)) return null;
    const i = x | 0, j = y | 0, u = x - i, v = y - j, g = this.grid, k = j * S + i;
    return ((g[k] * (1 - u) + g[k + 1] * u) * (1 - v) + (g[k + S] * (1 - u) + g[k + S + 1] * u) * v) * this.site.dem.unit;
  }
  /** Ground height above sea level (m). The field around home is graded flat, as a runway would be. */
  at(lat, lon) {
    const h = this.raw(lat, lon);
    if (h === null) return null;
    const [n, e] = this.frame.toNE(lat, lon), d = Math.hypot(n, e), r = this.site.padRadius, b = this.site.padBlend;
    if (d >= r + b) return h;
    if (d <= r) return this.homeAlt;
    const t = (d - r) / b, s = t * t * (3 - 2 * t);
    return this.homeAlt * (1 - s) + h * s;
  }
  contains(lat, lon) { return this.raw(lat, lon) !== null; }
}
