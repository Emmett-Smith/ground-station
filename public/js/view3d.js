// 3D view: real terrain draped with aerial imagery, the vehicle with moving control surfaces, mission and trail.
import * as THREE from 'three';
import { S, on, pose } from './store.js';
import { P } from './plan.js';
import { D2R, unmercX, unmercY, clamp } from '/shared/geo.js';
import { route } from '/shared/mission.js';

let R, scene, cam, chunks = [], ground, craft = null, craftKind = null, routeObj, trail, trailN = 0, sun, site = null, size = [0, 0];
export const V = { cam: 'chase', yaw: 0, pitch: 0.28, dist: 9, ready: false, failed: null };
const loader = new THREE.TextureLoader(), look = new THREE.Vector3(), eye = new THREE.Vector3(); let snapCam = true, last = 0;
const xyz = (lat, lon, up) => { const [n, e] = S.terrain.frame.toNE(lat, lon); return [e, up, -n]; };

export function start(canvas) {
  if (R || V.failed) return; try { R = new THREE.WebGLRenderer({ canvas, antialias: true, powerPreference: 'low-power' }); } catch { V.failed = 'This browser could not start 3D graphics. The chart and satellite views still work.'; return; }
  R.setPixelRatio(Math.min(1.5, devicePixelRatio || 1)); scene = new THREE.Scene(); scene.background = new THREE.Color('#a9cbe2'); scene.fog = new THREE.Fog('#b9d3e2', 1500, 6500); cam = new THREE.PerspectiveCamera(58, 1, 0.3, 12000);
  scene.add(new THREE.HemisphereLight('#dcecff', '#7b7458', 2.1)); sun = new THREE.DirectionalLight('#fff4dc', 2.2); sun.position.set(-300, 600, 250); scene.add(sun); ground = new THREE.Group(); scene.add(ground); routeObj = new THREE.Group(); scene.add(routeObj);
  let drag = null; canvas.addEventListener('pointerdown', (e) => { drag = [e.clientX, e.clientY, V.yaw, V.pitch]; canvas.setPointerCapture(e.pointerId); }); canvas.addEventListener('pointermove', (e) => { if (!drag) return; V.yaw = drag[2] - (e.clientX - drag[0]) * 0.007; V.pitch = clamp(drag[3] + (e.clientY - drag[1]) * 0.005, -0.25, 1.45); }); canvas.addEventListener('pointerup', () => { drag = null; }); canvas.addEventListener('wheel', (e) => { e.preventDefault(); V.dist = clamp(V.dist * Math.exp(e.deltaY * 0.0015), 3.5, 900); }, { passive: false });
  V.ready = true; build();
}
on('site', () => { if (V.ready) build(); }); on('plan', () => { if (V.ready) buildRoute(); }); on('mission', () => { if (V.ready) buildRoute(); }); on('source', () => { if (V.ready) { snapCam = true; buildRoute(); } }); on('sync', () => { trailN = 0; snapCam = true; });

function build() {
  if (!S.terrain || site === S.site.id) return; site = S.site.id; for (const c of chunks) { c.mesh.geometry.dispose(); c.tex?.dispose(); c.fine?.dispose(); c.mesh.material.dispose(); } ground.clear(); chunks = []; const d = S.site.dem, N = 64;
  for (let j = 0; j < d.tiles; j++) for (let i = 0; i < d.tiles; i++) {
    const pos = new Float32Array((N + 1) ** 2 * 3), uv = new Float32Array((N + 1) ** 2 * 2), idx = []; let k = 0; const w = 2 ** d.z;
    for (let y = 0; y <= N; y++) for (let x = 0; x <= N; x++, k++) { const u = clamp((d.x0 + i + x / N) , d.x0 + 0.003, d.x0 + d.tiles - 0.006) / w, v = clamp((d.y0 + j + y / N), d.y0 + 0.003, d.y0 + d.tiles - 0.006) / w, la = unmercY(v), lo = unmercX(u); pos.set(xyz(la, lo, (S.terrain.at(la, lo) ?? S.terrain.homeAlt) - S.terrain.homeAlt), k * 3); uv.set([x / N, 1 - y / N], k * 2); if (x < N && y < N) idx.push(k, k + N + 1, k + 1, k + 1, k + N + 1, k + N + 2); }
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.BufferAttribute(pos, 3)); g.setAttribute('uv', new THREE.BufferAttribute(uv, 2)); g.setIndex(idx); g.computeBoundingSphere(); const m = new THREE.Mesh(g, new THREE.MeshBasicMaterial({ color: '#b9c2a4' })); ground.add(m);
    const c = { mesh: m, tx: d.x0 + i, ty: d.y0 + j, c: g.boundingSphere.center, tex: null, fine: null }; chunks.push(c); drape(c, 1, (t) => { c.tex = t; if (!c.fine) set(c, t); });
  }
  const f = new THREE.Mesh(new THREE.PlaneGeometry(9, 130), new THREE.MeshBasicMaterial({ color: '#4a5157' })); f.rotation.order = 'YXZ'; f.name = 'strip'; f.position.y = 0.08; ground.add(f); buildRoute(); snapCam = true;
}
const set = (c, t) => { c.mesh.material.map = t; c.mesh.material.color.set('#fff'); c.mesh.material.needsUpdate = true; };
/** Compose one terrain tile's texture from imagery `lv` zoom levels finer. */
function drape(c, lv, done) {
  const n = 2 ** lv, cv = document.createElement('canvas'); cv.width = cv.height = 256 * n; const g = cv.getContext('2d'); let left = n * n, any = false; const mark = S.site.id;
  for (let y = 0; y < n; y++) for (let x = 0; x < n; x++) { const im = new Image(), fin = () => { if (--left) return; if (!any || mark !== S.site.id) return; const t = new THREE.CanvasTexture(cv); t.colorSpace = THREE.SRGBColorSpace; t.anisotropy = 4; done(t); }; im.onload = () => { any = true; g.drawImage(im, x * 256, y * 256); fin(); }; im.onerror = fin; im.src = `/tiles/${S.site.dem.z + lv}/${c.tx * n + x}/${c.ty * n + y}`; }
}
/** Sharp imagery only near the vehicle, so memory stays small. */
function detail(p) { for (const c of chunks) { const d = Math.hypot(c.c.x - p[0], c.c.z - p[2]); if (d < 1750 && !c.fine && !c.busy) { c.busy = true; drape(c, 2, (t) => { c.fine = t; c.busy = false; set(c, t); }); return; } if (d > 2600 && c.fine) { if (c.tex) set(c, c.tex); c.fine.dispose(); c.fine = null; } } }

function buildRoute() {
  if (!S.terrain) return; routeObj.traverse((o) => { o.geometry?.dispose(); o.material?.dispose(); }); routeObj.clear(); const items = S.snap?.source.kind === 'sim' ? P.items : S.vehicleMission; if (!items.length) return;
  const pts = route(items, S.site.home).map((p) => new THREE.Vector3(...xyz(p.lat, p.lon, p.alt))); routeObj.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts), new THREE.LineBasicMaterial({ color: '#e0359f' }))); const post = [], ball = new THREE.SphereGeometry(3.2, 14, 10), mat = new THREE.MeshLambertMaterial({ color: '#d11f8e' });
  route(items, S.site.home).forEach((p, i) => { if (p.index < 0 || p.vertical) return; const g = (S.terrain.at(p.lat, p.lon) ?? S.terrain.homeAlt) - S.terrain.homeAlt; post.push(new THREE.Vector3(...xyz(p.lat, p.lon, g)), pts[i]); const b = new THREE.Mesh(ball, mat); b.position.copy(pts[i]); routeObj.add(b); }); if (post.length) routeObj.add(new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints(post), new THREE.LineBasicMaterial({ color: '#ffffff', transparent: true, opacity: 0.7 })));
}
function buildTrail() { // a curtain from the flown path down to the ground
  if (S.track.length < 2) { if (trail) trail.visible = false; return; } const st = Math.max(1, Math.ceil(S.track.length / 1500)), t = S.track.filter((_, i) => i % st === 0 || i === S.track.length - 1), pos = new Float32Array(t.length * 6), idx = [], h0 = S.terrain.homeAlt; t.forEach((p, i) => { pos.set(xyz(p[0], p[1], p[2] - h0), i * 6); pos.set(xyz(p[0], p[1], (S.terrain.at(p[0], p[1]) ?? h0) - h0), i * 6 + 3); if (i) { const k = i * 2; idx.push(k - 2, k - 1, k, k, k - 1, k + 1); } });
  if (!trail) { trail = new THREE.Group(); trail.add(new THREE.Mesh(new THREE.BufferGeometry(), new THREE.MeshBasicMaterial({ color: '#2b78c8', transparent: true, opacity: 0.2, side: THREE.DoubleSide, depthWrite: false })), new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: '#eaf4ff' }))); trail.traverse((o) => { o.frustumCulled = false; }); scene.add(trail); }
  const [m, l] = trail.children; m.geometry.dispose(); l.geometry.dispose(); m.geometry = new THREE.BufferGeometry(); m.geometry.setAttribute('position', new THREE.BufferAttribute(pos, 3)); m.geometry.setIndex(idx); const top = new Float32Array(t.length * 3); for (let i = 0; i < t.length; i++) top.set(pos.subarray(i * 6, i * 6 + 3), i * 3); l.geometry = new THREE.BufferGeometry(); l.geometry.setAttribute('position', new THREE.BufferAttribute(top, 3)); trail.visible = true;
}

// ---- models, built nose toward -Z in metres ----
const mat = (c, o = {}) => new THREE.MeshLambertMaterial({ color: c, ...o });
function wing(span, chord, thick, colour, tip) { const s = new THREE.Shape(); s.moveTo(0, -chord * 0.3); s.quadraticCurveTo(thick * 1.3, -chord * 0.25, thick, 0); s.lineTo(0.004, chord * 0.5); s.lineTo(0, chord * 0.5); s.quadraticCurveTo(-thick * 0.4, 0, 0, -chord * 0.3); const g = new THREE.ExtrudeGeometry(s, { depth: span, bevelEnabled: false }); g.translate(0, 0, -span / 2); g.applyMatrix4(new THREE.Matrix4().makeBasis(new THREE.Vector3(0, 1, 0), new THREE.Vector3(0, 0, 1), new THREE.Vector3(1, 0, 0))); const o = new THREE.Group(); o.add(new THREE.Mesh(g, mat(colour, { side: THREE.DoubleSide }))); if (tip) for (const x of [-1, 1]) { const t = new THREE.Mesh(new THREE.BoxGeometry(span * 0.11, thick * 1.5, chord * 0.8), mat(tip)); t.position.set(x * span * 0.447, thick * 0.35, chord * 0.08); o.add(t); } return o; }
function flap(w, c, colour) { const p = new THREE.Group(), m = new THREE.Mesh(new THREE.BoxGeometry(w, 0.009, c), mat(colour)); m.position.z = c / 2; p.add(m); return p; }
function makePlane() {
  const o = new THREE.Group(), white = '#f4f6f4', teal = '#2a7473', pink = '#c2188a', prof = [[0, -0.5], [0.035, -0.49], [0.062, -0.44], [0.075, -0.3], [0.08, -0.1], [0.072, 0.12], [0.045, 0.4], [0.02, 0.68], [0, 0.69]].map(([r, z]) => new THREE.Vector2(r, z)), body = new THREE.Mesh(new THREE.LatheGeometry(prof, 18), mat(white)); body.rotation.x = Math.PI / 2; o.add(body);
  const canopy = new THREE.Mesh(new THREE.SphereGeometry(0.07, 16, 10), mat('#1b2b36')); canopy.scale.set(0.72, 0.75, 2); canopy.position.set(0, 0.055, -0.14); o.add(canopy); const w = wing(1.5, 0.22, 0.026, white, pink); w.position.set(0, 0.055, 0); o.add(w); const band = new THREE.Mesh(new THREE.BoxGeometry(0.2, 0.034, 0.17), mat(teal)); band.position.set(0, 0.063, 0.02); o.add(band); const s = {};
  for (const [k, x] of [['ail', -0.5], ['air', 0.5]]) { s[k] = flap(0.42, 0.055, teal); s[k].position.set(x, 0.056, 0.108); o.add(s[k]); } const tail = wing(0.5, 0.13, 0.011, white); tail.position.set(0, 0.03, 0.6); o.add(tail); s.elev = flap(0.48, 0.055, teal); s.elev.position.set(0, 0.03, 0.665); o.add(s.elev);
  const fs = new THREE.Shape(); fs.moveTo(-0.02, 0); fs.lineTo(0.13, 0); fs.lineTo(0.13, 0.2); fs.lineTo(0.07, 0.2); fs.closePath(); const fin = new THREE.Mesh(new THREE.ExtrudeGeometry(fs, { depth: 0.009, bevelEnabled: false }), mat(white, { side: THREE.DoubleSide })); fin.rotation.y = -Math.PI / 2; fin.position.set(0.0045, 0.03, 0.53); o.add(fin); s.rud = new THREE.Group(); const rm = new THREE.Mesh(new THREE.BoxGeometry(0.009, 0.19, 0.055), mat(pink)); rm.position.set(0, 0.095, 0.0275); s.rud.add(rm); s.rud.position.set(0, 0.035, 0.66); o.add(s.rud);
  for (const [x, z] of [[0, -0.28], [-0.2, 0.05], [0.2, 0.05]]) { const leg = new THREE.Mesh(new THREE.CylinderGeometry(0.006, 0.006, 0.15), mat('#3a454c')); leg.position.set(x * 0.7, -0.1, z); leg.rotation.z = x ? Math.sign(x) * 0.55 : 0; o.add(leg); const wh = new THREE.Mesh(new THREE.CylinderGeometry(0.032, 0.032, 0.02, 14), mat('#20272b')); wh.rotation.z = Math.PI / 2; wh.position.set(x, -0.158, z); o.add(wh); }
  const nose = new THREE.Mesh(new THREE.ConeGeometry(0.032, 0.06, 14), mat(pink)); nose.rotation.x = -Math.PI / 2; nose.position.z = -0.52; o.add(nose); s.prop = new THREE.Group(); s.prop.add(new THREE.Mesh(new THREE.BoxGeometry(0.255, 0.018, 0.005), mat('#20272b'))); s.disc = new THREE.Mesh(new THREE.CircleGeometry(0.128, 26), new THREE.MeshBasicMaterial({ color: '#2a3338', transparent: true, opacity: 0.2, side: THREE.DoubleSide, depthWrite: false })); s.prop.position.z = s.disc.position.z = -0.505; o.add(s.prop, s.disc); o.userData = s; return o;
}
function makeQuad() {
  const o = new THREE.Group(), dark = mat('#28343b'), s = { props: [] }, hub = new THREE.Mesh(new THREE.BoxGeometry(0.13, 0.055, 0.19), mat('#f4f6f4')); o.add(hub); const batt = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.035, 0.13), mat('#2a7473')); batt.position.y = 0.045; o.add(batt); const cam2 = new THREE.Mesh(new THREE.SphereGeometry(0.028, 12, 10), dark); cam2.position.set(0, -0.035, -0.095); o.add(cam2);
  for (const [x, z] of [[1, -1], [-1, 1], [-1, -1], [1, 1]]) { const a = new THREE.Mesh(new THREE.BoxGeometry(0.022, 0.016, 0.24), z < 0 ? mat('#c2188a') : dark); a.position.set(x * 0.08, 0, z * 0.08); a.rotation.y = Math.atan2(x, z); o.add(a); const m = new THREE.Mesh(new THREE.CylinderGeometry(0.017, 0.017, 0.035, 12), dark); m.position.set(x * 0.159, 0.02, z * 0.159); o.add(m); const p = new THREE.Group(); p.add(new THREE.Mesh(new THREE.BoxGeometry(0.25, 0.004, 0.018), dark)); const d = new THREE.Mesh(new THREE.CircleGeometry(0.126, 24), new THREE.MeshBasicMaterial({ color: '#2a3338', transparent: true, opacity: 0.18, side: THREE.DoubleSide, depthWrite: false })); d.rotation.x = Math.PI / 2; p.add(d); p.position.set(x * 0.159, 0.042, z * 0.159); o.add(p); s.props.push(p); const l = new THREE.Mesh(new THREE.CylinderGeometry(0.006, 0.006, 0.14), dark); l.position.set(x * 0.13, -0.075, z * 0.13); o.add(l); } o.userData = s; return o;
}

export function render(canvas) {
  if (!V.ready || !S.terrain) return; const w = canvas.clientWidth, ht = canvas.clientHeight; if (!w || !ht) return; if (size[0] !== w || size[1] !== ht) { size = [w, ht]; R.setSize(w, ht, false); cam.aspect = w / ht; cam.updateProjectionMatrix(); }
  const now = performance.now(), dt = Math.min(0.1, (now - last) / 1000); last = now; const v = pose(); if (!v || v.lat === null || v.yaw === null) { cam.position.set(0, 60, 160); cam.lookAt(0, 0, 0); return R.render(scene, cam); }
  if (craftKind !== v.kind) { if (craft) scene.remove(craft); craft = v.kind === 'quad' ? makeQuad() : makePlane(); craftKind = v.kind; scene.add(craft); V.dist = craftKind === 'quad' ? 5 : 9; }
  const p = xyz(v.lat, v.lon, v.alt - S.terrain.homeAlt + (v.kind === 'quad' ? 0.16 : 0.19)); if (!v.armed) p[1] = Math.max(p[1], (S.terrain.at(v.lat, v.lon) ?? 0) - S.terrain.homeAlt + (v.kind === 'quad' ? 0.16 : 0.19)); if (v.lat && v.armed && v.relAlt < 0.6) p[1] = Math.max(p[1], 0.17);
  craft.position.set(...p); craft.rotation.set(v.pitch * D2R, -v.yaw * D2R, -v.roll * D2R, 'YXZ'); const u = craft.userData, sv = v.servo; const strip = ground.getObjectByName('strip'); if (strip) strip.rotation.set(-Math.PI / 2, -(S.snap.source.wind?.from ?? 0) * D2R, 0);
  if (sv && v.kind !== 'quad') { const d = (x) => clamp((x - 1500) / 500, -1, 1) * 0.44; u.air.rotation.x = -d(sv[0]); u.ail.rotation.x = d(sv[0]); u.elev.rotation.x = d(sv[1]); u.rud.rotation.y = -d(sv[3]); const th = (sv[2] - 1000) / 1000; u.prop.rotation.z += th * 55 * dt * 6; u.disc.visible = th > 0.08; u.prop.visible = th < 0.5; } if (sv && v.kind === 'quad') u.props.forEach((q, i) => { q.rotation.y += (i < 2 ? 1 : -1) * (sv[i] - 1000) / 1000 * 200 * dt; });
  detail(p); if (S.track.length !== trailN) { trailN = S.track.length; buildTrail(); }
  if (V.cam === 'cockpit') { craft.visible = false; cam.position.set(...p); cam.position.y += 0.08; cam.rotation.set(v.pitch * D2R, -v.yaw * D2R, -v.roll * D2R, 'YXZ'); cam.fov = 72; }
  else if (V.cam === 'field') { craft.visible = true; cam.position.set(14, 1.8, 14); look.set(...p); cam.lookAt(look); const d = cam.position.distanceTo(look); cam.fov = clamp(2 * Math.atan(3.2 / d) / D2R * 1.4, 1.6, 58); }
  else { craft.visible = true; const a = -v.yaw * D2R + V.yaw, c = Math.cos(V.pitch); eye.set(p[0] + Math.sin(a) * V.dist * c, p[1] + Math.sin(V.pitch) * V.dist, p[2] + Math.cos(a) * V.dist * c); const k = snapCam ? 1 : 1 - Math.exp(-dt * 7); const off = cam.position.clone().sub(look), want = eye.clone().sub(new THREE.Vector3(...p)); off.lerp(want, k); look.set(...p); cam.position.copy(look).add(off.setLength(V.dist)); const la = S.terrain.frame.toLL(-cam.position.z, cam.position.x), g = (S.terrain.at(...la) ?? S.terrain.homeAlt) - S.terrain.homeAlt; cam.position.y = Math.max(cam.position.y, g + 0.6); cam.lookAt(look); cam.fov = 58; snapCam = false; }
  cam.updateProjectionMatrix(); R.render(scene, cam);
}
export const resetCam = () => { V.yaw = 0; V.pitch = 0.28; V.dist = craftKind === 'quad' ? 5 : 9; snapCam = true; };
