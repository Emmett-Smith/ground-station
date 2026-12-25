// Geodesy and web-mercator helpers shared by the server and the browser.
export const D2R = Math.PI / 180, R2D = 180 / Math.PI, G = 9.80665;
export const clamp = (v, a, b) => (v < a ? a : v > b ? b : v);
export const wrapPi = (a) => { a = (a + Math.PI) % (2 * Math.PI); return (a < 0 ? a + 2 * Math.PI : a) - Math.PI; };
export const wrap360 = (d) => ((d % 360) + 360) % 360;

/** Local tangent frame (north, east in metres) around an origin, using WGS-84 radii of curvature. */
export class LocalFrame {
  constructor(lat, lon) {
    this.lat = lat; this.lon = lon;
    const s = Math.sin(lat * D2R), w = 1 - 0.00669437999014 * s * s;
    this.mLat = (6378137 * (1 - 0.00669437999014) / w ** 1.5) * D2R;
    this.mLon = (6378137 / Math.sqrt(w)) * Math.cos(lat * D2R) * D2R;
  }
  toNE(lat, lon) { return [(lat - this.lat) * this.mLat, (lon - this.lon) * this.mLon]; }
  toLL(n, e) { return [this.lat + n / this.mLat, this.lon + e / this.mLon]; }
}
export function distance(a, b) { const f = new LocalFrame((a.lat + b.lat) / 2, a.lon), [n, e] = f.toNE(b.lat, b.lon), [n0] = f.toNE(a.lat, a.lon); return Math.hypot(n - n0, e); }
export function bearing(a, b) { const f = new LocalFrame((a.lat + b.lat) / 2, a.lon), [n, e] = f.toNE(b.lat, b.lon), [n0] = f.toNE(a.lat, a.lon); return wrap360(Math.atan2(e, n - n0) * R2D); }

// Web mercator in units of the whole world = 1
export const mercX = (lon) => (lon + 180) / 360;
export const mercY = (lat) => (1 - Math.asinh(Math.tan(lat * D2R)) / Math.PI) / 2;
export const unmercX = (x) => x * 360 - 180;
export const unmercY = (y) => Math.atan(Math.sinh(Math.PI * (1 - 2 * y))) * R2D;

/** ISA air density at an altitude above sea level (m), kg/m3. */
export const airDensity = (alt) => 1.225 * Math.pow(Math.max(0.1, 1 - 2.25577e-5 * alt), 4.2559);
