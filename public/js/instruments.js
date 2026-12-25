// Primary flight display and compass, drawn on canvas.
import { S, fit, num } from './store.js';
import { wrap360, D2R, distance, bearing, clamp } from '/shared/geo.js';
const F = (n, b) => `${b ? '700 ' : ''}${n}px B612`;
const MAG = '#ff7ccb', SKY = '#2f7fc0', EARTH = '#8a5a2c', WHITE = '#fff', YEL = '#ffd84a';

export function drawPfd(c, v) {
  const [g, W, H] = fit(c), cx = W / 2, cy = 142, px = 5.2, L = 62, R = W - 62, top = 0, bot = 284; g.clearRect(0, 0, W, H); g.textBaseline = 'middle';
  if (!v || v.roll === null) { g.fillStyle = '#0a1216'; g.fillRect(0, 0, W, H); g.fillStyle = '#b9cdd3'; g.font = F(14); g.textAlign = 'center'; g.fillText(S.connected ? 'Waiting for attitude data' : 'No connection to the server', cx, H / 2); return; }
  const roll = v.roll * D2R;
  // ---- horizon ----
  g.save(); g.beginPath(); g.rect(0, top, W, bot); g.clip(); g.translate(cx, cy); g.rotate(-roll);
  const yo = clamp(v.pitch, -60, 60) * px; g.fillStyle = SKY; g.fillRect(-500, -900, 1000, 900 + yo); g.fillStyle = EARTH; g.fillRect(-500, yo, 1000, 900); g.fillStyle = WHITE; g.fillRect(-500, yo - 1, 1000, 2);
  g.beginPath(); g.rect(-92, -104, 184, 212); g.clip(); g.strokeStyle = WHITE; g.lineWidth = 1.6; g.font = F(11); g.textAlign = 'center';
  for (let p = -90; p <= 90; p += 2.5) { if (!p || Math.abs(p - v.pitch) > 21) continue; const y = yo - p * px, w = p % 10 === 0 ? 36 : p % 5 === 0 ? 20 : 9; g.beginPath(); g.moveTo(-w, y); g.lineTo(w, y); g.stroke(); if (p % 10 === 0) { g.fillStyle = WHITE; g.fillText(Math.abs(p), -w - 13, y); g.fillText(Math.abs(p), w + 13, y); } }
  g.restore();
  // ---- bank scale ----
  g.save(); g.translate(cx, cy); g.strokeStyle = WHITE; g.fillStyle = WHITE; g.lineWidth = 1.8; const r = 122;
  for (const a of [-60, -45, -30, -20, -10, 10, 20, 30, 45, 60]) { g.save(); g.rotate(a * D2R); g.beginPath(); g.moveTo(0, -r); g.lineTo(0, -r - (a % 30 === 0 ? 12 : 7)); g.stroke(); g.restore(); }
  g.beginPath(); g.moveTo(0, -r); g.lineTo(-7, -r - 11); g.lineTo(7, -r - 11); g.fill(); g.rotate(-roll); g.fillStyle = YEL; g.beginPath(); g.moveTo(0, -r + 1); g.lineTo(-7, -r + 13); g.lineTo(7, -r + 13); g.fill(); g.restore();
  // ---- flight director, then flight path marker, then the aircraft symbol ----
  if (v.navRoll !== null && v.armed && S.snap?.v.mode !== 'FBWA') { const dy = clamp(v.pitch - v.navPitch, -14, 14) * px, dx = clamp((v.navRoll - v.roll) * 1.6, -56, 56); g.strokeStyle = MAG; g.lineWidth = 3; g.beginPath(); g.moveTo(cx - 44, cy + dy); g.lineTo(cx + 44, cy + dy); g.moveTo(cx + dx, cy - 44); g.lineTo(cx + dx, cy + 44); g.stroke(); }
  if (v.groundspeed > 3) {
    const gam = Math.atan2(-v.vd, Math.hypot(v.vn, v.ve)) / D2R, dr = ((Math.atan2(v.ve, v.vn) / D2R - v.yaw + 540) % 360) - 180, x = clamp(dr * px, -80, 80), y = clamp((v.pitch - gam) * px, -90, 90), X = cx + x * Math.cos(roll) + y * Math.sin(roll), Y = cy - x * Math.sin(roll) + y * Math.cos(roll);
    g.strokeStyle = '#b8ff9d'; g.lineWidth = 2; g.beginPath(); g.arc(X, Y, 6, 0, 7); g.moveTo(X - 15, Y); g.lineTo(X - 6, Y); g.moveTo(X + 6, Y); g.lineTo(X + 15, Y); g.moveTo(X, Y - 6); g.lineTo(X, Y - 12); g.stroke();
  }
  for (const [w, s] of [[6, '#10181c'], [3, YEL]]) { g.strokeStyle = s; g.lineWidth = w; g.beginPath(); g.moveTo(cx - 54, cy); g.lineTo(cx - 22, cy); g.lineTo(cx - 22, cy + 8); g.moveTo(cx + 54, cy); g.lineTo(cx + 22, cy); g.lineTo(cx + 22, cy + 8); g.stroke(); g.fillStyle = s; g.fillRect(cx - w / 2 - 1, cy - w / 2 - 1, w + 2, w + 2); }
  // ---- tapes ----
  const tape = (x0, w, val, step, big, pxu, right, bands, digits) => {
    g.save(); g.beginPath(); g.rect(x0, top, w, bot); g.clip(); g.fillStyle = 'rgba(8,16,20,.52)'; g.fillRect(x0, top, w, bot); g.strokeStyle = WHITE; g.fillStyle = WHITE; g.lineWidth = 1.4; g.font = F(12); g.textAlign = right ? 'left' : 'right';
    for (const [a, b, col] of bands) { g.fillStyle = col; const y1 = cy - (b - val) * pxu, y2 = cy - (a - val) * pxu; g.fillRect(right ? x0 : x0 + w - 5, y1, 5, y2 - y1); }
    g.fillStyle = WHITE; const n0 = Math.floor((val - cy / pxu) / step) * step; for (let n = n0; n < val + bot / pxu; n += step) { const y = cy - (n - val) * pxu, m = Math.abs(n % big) < 1e-6; if (!right && n < 0) continue; g.beginPath(); if (right) { g.moveTo(x0, y); g.lineTo(x0 + (m ? 11 : 6), y); } else { g.moveTo(x0 + w, y); g.lineTo(x0 + w - (m ? 11 : 6), y); } g.stroke(); if (m) g.fillText(n, right ? x0 + 16 : x0 + w - 16, y); }
    g.restore(); g.fillStyle = '#05090b'; g.strokeStyle = WHITE; g.lineWidth = 1.5; g.beginPath(); if (right) { g.moveTo(x0 - 1, cy); g.lineTo(x0 + 8, cy - 14); g.lineTo(x0 + w - 1, cy - 14); g.lineTo(x0 + w - 1, cy + 14); g.lineTo(x0 + 8, cy + 14); } else { g.moveTo(x0 + w + 1, cy); g.lineTo(x0 + w - 8, cy - 14); g.lineTo(x0 + 1, cy - 14); g.lineTo(x0 + 1, cy + 14); g.lineTo(x0 + w - 8, cy + 14); } g.closePath(); g.fill(); g.stroke(); g.fillStyle = WHITE; g.font = F(16, 1); g.textAlign = 'center'; g.fillText(num(val, digits), x0 + w / 2 + (right ? 3 : -3), cy + 1);
  };
  const st = S.limits.stallSpeed ?? 9.5, spd = v.airspeed ?? v.groundspeed ?? 0, plane = v.kind === 'plane';
  tape(0, L, spd, 1, 5, 9, false, plane ? [[-5, st, '#e8382f'], [st, st + 1.5, '#f2b52b']] : [], 1);
  const agl = S.snap?.agl, alt = v.relAlt ?? 0; tape(R, W - R, alt, 5, 20, 2.1, true, agl !== null && agl !== undefined ? [[alt - agl - 400, alt - agl, '#a4703c']] : [], 0);
  if (v.navPitch !== null && v.armed && S.snap.v.altError !== null) { const y = clamp(cy - S.snap.v.altError * 2.1, 8, bot - 8); g.fillStyle = MAG; g.fillRect(R - 1, y - 8, 6, 16); }
  g.font = F(11); g.textAlign = 'left'; g.fillStyle = WHITE; const lab = (t, x, y, a) => { g.textAlign = a; const w = g.measureText(t).width + 8; g.fillStyle = 'rgba(5,9,11,.8)'; g.fillRect(a === 'left' ? x : x - w, y - 9, w, 18); g.fillStyle = WHITE; g.fillText(t, a === 'left' ? x + 4 : x - 4, y + 1); };
  lab(plane ? 'Air m/s' : 'Gnd m/s', 0, 10, 'left'); lab('Alt m', W, 10, 'right'); if (plane) lab(`Gnd ${num(v.groundspeed, 1)}`, 0, bot - 10, 'left'); lab(`${v.climb >= 0 ? '+' : '−'}${Math.abs(v.climb ?? 0).toFixed(1)} m/s`, W, bot - 10, 'right');
  if (agl !== null && agl !== undefined && agl < 150) { g.font = F(13, 1); g.textAlign = 'center'; const t = `${Math.round(agl)} m above ground`, w = g.measureText(t).width + 14; g.fillStyle = 'rgba(5,9,11,.72)'; g.fillRect(cx - w / 2, bot - 26, w, 20); g.fillStyle = agl < 15 && v.armed ? YEL : WHITE; g.fillText(t, cx, bot - 15); }
  // ---- heading tape ----
  g.fillStyle = '#0a1216'; g.fillRect(0, bot, W, H - bot); const hd = v.heading ?? v.yaw; g.save(); g.beginPath(); g.rect(0, bot, W, H - bot); g.clip(); g.strokeStyle = '#9fb6bd'; g.lineWidth = 1.3; g.font = F(12); g.textAlign = 'center';
  for (let a = Math.floor(hd / 5) * 5 - 50; a <= hd + 50; a += 5) { const x = cx + (a - hd) * 4; g.beginPath(); g.moveTo(x, bot); g.lineTo(x, bot + (a % 10 ? 4 : 7)); g.stroke(); if (wrap360(a) % 30 === 0) { const q = wrap360(a); g.fillStyle = q % 90 ? '#c9d8dd' : WHITE; g.fillText({ 0: 'N', 90: 'E', 180: 'S', 270: 'W' }[q] ?? q, x, bot + 17); } }
  g.restore(); g.fillStyle = '#05090b'; g.strokeStyle = WHITE; g.fillRect(cx - 23, bot + 2, 46, 24); g.strokeRect(cx - 23, bot + 2, 46, 24); g.fillStyle = WHITE; g.font = F(15, 1); g.textAlign = 'center'; g.fillText(String(Math.round(hd) % 360).padStart(3, '0'), cx, bot + 15);
}

export function drawCompass(c, v) {
  const [g, W] = fit(c), r = W / 2; g.clearRect(0, 0, W, W); g.fillStyle = '#0a1216'; g.beginPath(); g.arc(r, r, r, 0, 7); g.fill(); if (!v || v.yaw === null) return; const hd = v.heading ?? v.yaw; g.textAlign = 'center'; g.textBaseline = 'middle';
  g.save(); g.translate(r, r); g.rotate(-hd * D2R); g.strokeStyle = '#a9bfc6';
  for (let a = 0; a < 360; a += 10) { g.save(); g.rotate(a * D2R); g.lineWidth = a % 30 ? 1 : 1.8; g.beginPath(); g.moveTo(0, -r + 5); g.lineTo(0, -r + (a % 30 ? 11 : 14)); g.stroke(); if (a % 30 === 0) { g.fillStyle = a % 90 ? '#c9d8dd' : WHITE; g.font = F(a % 90 ? 10 : 14, a % 90 === 0); g.fillText({ 0: 'N', 90: 'E', 180: 'S', 270: 'W' }[a] ?? a / 10, 0, -r + 24); } g.restore(); }
  const arrow = (deg, col, r0, r1, w) => { g.save(); g.rotate(deg * D2R); g.strokeStyle = g.fillStyle = col; g.lineWidth = w; g.beginPath(); g.moveTo(0, -r0); g.lineTo(0, -r1 + 6); g.stroke(); g.beginPath(); g.moveTo(0, -r1); g.lineTo(-5, -r1 + 9); g.lineTo(5, -r1 + 9); g.fill(); g.restore(); };
  if (v.navBearing !== null && v.armed && v.wpDist > 0) arrow(v.navBearing, MAG, -44, 50, 3);
  if (v.wind && v.wind.speed > 0.5) { g.save(); g.rotate(v.wind.from * D2R); g.strokeStyle = g.fillStyle = '#7fd0ff'; g.lineWidth = 2.5; g.beginPath(); g.moveTo(0, -50); g.lineTo(0, -34); g.stroke(); g.beginPath(); g.moveTo(0, -26); g.lineTo(-5, -36); g.lineTo(5, -36); g.fill(); g.restore(); } // points the way the wind blows
  const home = v.home ?? S.site?.home; if (home && v.lat !== null && distance(v, home) > 15) { g.save(); g.rotate(bearing(v, home) * D2R); g.fillStyle = YEL; g.beginPath(); g.moveTo(0, -r + 33); g.lineTo(6, -r + 40); g.lineTo(4, -r + 47); g.lineTo(-4, -r + 47); g.lineTo(-6, -r + 40); g.fill(); g.restore(); }
  g.restore(); g.fillStyle = YEL; g.beginPath(); g.moveTo(r, 3); g.lineTo(r - 5, -4); g.lineTo(r + 5, -4); g.fill(); g.strokeStyle = WHITE; g.lineWidth = 2.4; g.beginPath(); if (v.kind === 'plane') { g.moveTo(r, r - 12); g.lineTo(r, r + 11); g.moveTo(r - 13, r - 2); g.lineTo(r + 13, r - 2); g.moveTo(r - 5, r + 10); g.lineTo(r + 5, r + 10); } else { g.moveTo(r - 8, r - 8); g.lineTo(r + 8, r + 8); g.moveTo(r + 8, r - 8); g.lineTo(r - 8, r + 8); } g.stroke();
}
