import * as THREE from 'three/webgpu';
import { uniformArray } from 'three/tsl';
import { Line2 } from 'three/examples/jsm/lines/webgpu/Line2.js';
import { LineGeometry } from 'three/examples/jsm/lines/LineGeometry.js';
import { crearMotor } from './engine.js';
import { crearCamaras } from './cameras.js';
import { binary, json } from './data.js';
import { createTerrain } from './terrain.js';
import { MODES, createCloud } from './cloud.js';
import { createEDL } from './edl.js';
import { createMeasure, pick } from './measure.js';

const $ = (id) => document.getElementById(id);
const params = new URLSearchParams(location.search);
const MOBILE = matchMedia('(pointer: coarse)').matches || innerWidth < 760;
const BUDGET = Number(params.get('points')) || (MOBILE ? 400_000 : 1_500_000);
const nf = (d) => new Intl.NumberFormat('es-ES', { minimumFractionDigits: d, maximumFractionDigits: d });
const LABEL = { AmpleMax: ['Anchura máxima', 'm'], Ample95: ['Anchura p95', 'm'], AltMax: ['Altura máxima', 'm'], Alt95: ['Altura p95', 'm'],
  S_CHULL: ['Envolvente convexa', 'm²'], S_AmpleMax: ['Sección máx.', 'm²'], S_Ample90: ['Sección p95', 'm²'], S_reticula005: ['Sección ocupada', 'm²'] };

async function start() {
  const canvas = $('c'), scene = new THREE.Scene();
  scene.background = new THREE.Color(0xc3d3df);
  const fog = new THREE.Fog(0xc3d3df, 250, 900);
  scene.fog = fog;
  const engine = crearMotor(canvas, { forzarWebGL: params.has('webgl') });
  await engine.renderer.init();
  const cams = crearCamaras(canvas);
  scene.add(cams.ojo);

  const [site, T, light] = await Promise.all([json('site.json'), json('trees.json'), json('light.json')]);
  const bar = document.querySelector('#load progress');
  const [tb, cb, xb] = await Promise.all([binary('terrain.bin'), binary(site.cloud.file, (f) => { bar.value = f; }), binary(site.context.file)]);
  const ground = await createTerrain(scene, site, tb, engine.renderer);
  cams.alto = ground.at;

  const values = uniformArray(Array.from({ length: T.trees.length + 1 }, () => 0), 'float');
  const cloud = createCloud(site.cloud, cb, { groundAt: ground.at, treeValues: values });
  const context = createCloud(site.context, xb, { tint: [0.36, 0.42, 0.24], worldSize: 0.45, groundAt: ground.at });
  scene.add(cloud.group, context.group);
  let thesis = null;

  // ---- lines ---------------------------------------------------------------
  const line = (pts, color, width, dash) => {
    const g = new LineGeometry(); g.setPositions(pts.flat());
    const l = new Line2(g, new THREE.Line2NodeMaterial({ color, linewidth: width, transparent: true, opacity: 0.95, dashed: !!dash }));
    return l;
  };
  const drape = (ring) => {
    const out = [];
    for (let i = 0; i < ring.length - 1; i++) {
      const [a, b] = [ring[i], ring[i + 1]], n = Math.max(1, Math.ceil(Math.hypot(b[0] - a[0], b[1] - a[1]) / 2));
      for (let k = 0; k < n; k++) { const x = a[0] + ((b[0] - a[0]) * k) / n, z = a[1] + ((b[1] - a[1]) * k) / n; out.push([x, ground.at(x, z) + 0.15, z]); }
    }
    out.push(out[0]);
    return out;
  };
  const plots = new THREE.Group();
  for (const p of site.plots) if (p.this) plots.add(line(drape(p.ring), 0xffe27a, 2.5));
  const track = new THREE.Group();
  const tr = site.trajectory;
  track.add(line(tr.pos.filter((_, i) => i % 5 === 0), 0xffffff, 2));
  scene.add(plots, track);

  // ---- vehicle marker ------------------------------------------------------
  const vehicle = new THREE.Group();
  const flat = (c) => new THREE.MeshBasicNodeMaterial({ color: c });
  const body = new THREE.Mesh(new THREE.BoxGeometry(0.7, 0.35, 1.1), flat(0xe9ece6)); body.position.y = 0.45;
  const mast = new THREE.Mesh(new THREE.CylinderGeometry(0.03, 0.03, 0.8), flat(0x5a625c)); mast.position.y = 1;
  const sensor = new THREE.Mesh(new THREE.CylinderGeometry(0.06, 0.06, 0.1), flat(0xe4572e)); sensor.position.y = 1.42;
  vehicle.add(body, mast, sensor); scene.add(vehicle);

  // ---- reference positions and skeletons -----------------------------------
  const ref = new THREE.InstancedMesh(new THREE.CylinderGeometry(0.035, 0.035, 3.2), flat(0x4cc3ff), T.trees.length);
  T.trees.forEach((t, i) => { const p = t.reference_pos || t.pos; ref.setMatrixAt(i, new THREE.Matrix4().makeTranslation(p[0], p[1] + 1.6, p[2])); });
  ref.visible = false; scene.add(ref);
  const seg = [];
  for (const t of T.trees) for (const [a, b] of t.skeleton.edges) seg.push(...t.skeleton.nodes[a].slice(0, 3), ...t.skeleton.nodes[b].slice(0, 3));
  const sg = new THREE.BufferGeometry(); sg.setAttribute('position', new THREE.Float32BufferAttribute(seg, 3));
  const skel = new THREE.LineSegments(sg, new THREE.LineBasicNodeMaterial({ color: 0xffb35c, depthTest: false, transparent: true }));
  skel.visible = false; skel.renderOrder = 3; scene.add(skel);

  // ---- sun -----------------------------------------------------------------
  const sunLine = new THREE.Group(); scene.add(sunLine);
  const DAY = { '03-21': '21 mar', '04-21': '21 abr', '06-21': '21 jun', '09-21': '21 sep', '11-14': '14 nov', '12-21': '21 dic' };
  for (const d of Object.keys(light.days)) $('day').add(new Option(DAY[d] || d, d));
  $('day').value = '06-21';

  // ---- state and rendering on demand ---------------------------------------
  let dirty = 3, playing = false, time = 0, selected = 0, mode = 'natural', last = performance.now();
  const wake = () => { dirty = 3; };
  const first = tr.speed.findIndex((v) => v > 0.3), t0 = tr.t[first], t1 = tr.t.at(-1);
  const center = T.trees[Math.floor(T.trees.length / 2)].pos, a0 = T.trees[0].pos, a1 = T.trees.at(-1).pos;
  const dir = new THREE.Vector3(a1[0] - a0[0], 0, a1[2] - a0[2]).normalize();
  cams.encuadre = { cx: center[0], cz: center[2], w: Math.abs(a1[0] - a0[0]) + 8, l: Math.abs(a1[2] - a0[2]) + 8 };

  function setTime(t) {
    time = Math.min(t1, Math.max(t0, t));
    const i = Math.min(tr.t.length - 2, tr.t.findIndex((v) => v > time) - 1 >>> 0), k = (time - tr.t[i]) / (tr.t[i + 1] - tr.t[i]) || 0;
    const p = tr.pos[i].map((v, j) => v + (tr.pos[i + 1][j] - v) * k);
    vehicle.position.set(p[0], ground.at(p[0], p[2]), p[2]);
    vehicle.rotation.y = -THREE.MathUtils.degToRad(tr.heading[i]);
    cams.ojo.position.set(p[0], vehicle.position.y + 1.7, p[2]);
    if (cams.modo === 'cabina') cams.ojo.rotation.set(-0.05, vehicle.rotation.y - look, 0);
    $('time').value = (time - t0) / (t1 - t0); $('tout').textContent = `${Math.round(time - t0)} s`;
    if ($('reveal').checked) {
      const s = (p[0] - a0[0]) * dir.x + (p[2] - a0[2]) * dir.z;
      cloud.clip(a0, dir, s);
    } else cloud.clip(a0, dir, null);
    wake();
  }
  let look = -0.5;

  function setMode(m) {
    mode = m; cloud.U.mode.value = MODES[m];
    document.querySelectorAll('#mode button').forEach((b) => b.setAttribute('aria-pressed', b.dataset.m === m));
    $('legend').hidden = m === 'natural' || m === 'tree';
    setLight(); wake();
  }
  function setLight() {
    const d = light.days[$('day').value], h = $('hour');
    h.max = d.hours_utc.length - 1;
    const i = Math.min(Number(h.value), d.hours_utc.length - 1), mj = d.mj_day, lo = Math.min(...mj), hi = Math.max(...mj);
    const at = d.lit_area[i], amax = Math.max(...at), amin = Math.min(...at);
    at.forEach((v, k) => { values.array[k + 1] = (v - amin) / (amax - amin || 1); });
    const hh = Math.floor(d.hours_utc[i]), mm = Math.round((d.hours_utc[i] % 1) * 60);
    $('hout').textContent = `${String(hh).padStart(2, '0')}:${String(mm).padStart(2, '0')}`;
    $('sun').textContent = `Hora UTC. Sol a ${nf(0).format(d.elevation[i])}° de altura. La fila recibe ${nf(0).format(mj.reduce((a, b) => a + b, 0))} MJ de luz directa ese día (entre ${nf(1).format(lo)} y ${nf(1).format(hi)} por árbol), con cielo despejado y copa opaca.`;
    const [l0, l1] = { height: ['0 m', '3,2 m'], intensity: ['baja', 'alta'], light: [`${nf(2).format(amin)} m²`, `${nf(2).format(amax)} m² iluminados`] }[mode] || ['', ''];
    $('l0').textContent = l0; $('l1').textContent = l1;
    sunLine.clear();
    if (mode === 'light') {
      const a = THREE.MathUtils.degToRad(d.azimuth[i]), e = THREE.MathUtils.degToRad(d.elevation[i]);
      const v = new THREE.Vector3(Math.sin(a) * Math.cos(e), Math.sin(e), -Math.cos(a) * Math.cos(e)).multiplyScalar(30);
      const c = new THREE.Vector3(...center).add(new THREE.Vector3(0, 1.5, 0));
      sunLine.add(line([c.toArray(), c.clone().add(v).toArray()], 0xffc531, 3));
      const ball = new THREE.Mesh(new THREE.SphereGeometry(1.2, 24, 12), flat(0xffd75e)); ball.position.copy(c).add(v); sunLine.add(ball);
    }
    wake();
  }

  function select(id, move = true, animate = true) {
    selected = id; cloud.U.selected.value = id;
    const card = $('card'); card.hidden = !id; document.body.classList.toggle('card', !!id);
    if (id) {
      const t = T.trees[id - 1], sum = light.days[$('day').value];
      const rows = T.features.map((n) => {
        const v = t.features[n], r = t.reference?.[n], e = r ? ((v - r) / r) * 100 : null;
        return `<tr><td>${LABEL[n][0]}</td><td>${v == null ? '–' : nf(2).format(v)} ${LABEL[n][1]}</td><td>${r == null ? '–' : nf(2).format(r)}</td><td class="${Math.abs(e) > 20 ? 'bad' : ''}">${e == null ? '–' : (e > 0 ? '+' : '') + nf(0).format(e) + ' %'}</td></tr>`;
      }).join('');
      card.innerHTML = `<header><h2>Árbol ${id}</h2><nav><button class="icon" data-go="-1" aria-label="Árbol anterior">‹</button><button class="icon" data-go="1" aria-label="Árbol siguiente">›</button><button class="icon" data-go="0" aria-label="Cerrar">×</button></nav></header>
        <table><thead><tr><th>14-11-2024</th><th>Ouster</th><th>Viametris</th><th>Dif.</th></tr></thead><tbody>${rows}</tbody></table>
        <p class="note">Volumen de copa ${nf(2).format(t.canopy_volume)} m³ · luz directa ${nf(1).format(sum.mj_day[id - 1])} MJ (${$('day').selectedOptions[0].text})<br>UTM 31N: ${nf(2).format(t.utm[0])} E, ${nf(2).format(t.utm[1])} N</p>`;
      if (move) {
        if (cams.modo === 'cabina') setView('3d');
        const small = innerWidth < 760, k = small ? 2 : 1;     // on phones the card covers the upper half
        const p = new THREE.Vector3(t.pos[0], t.pos[1] + (small ? 2.6 : 1.3), t.pos[2]);
        if (cams.modo === '3d') cams.mirarA(p, p.clone().add(new THREE.Vector3((dir.z * 3 - dir.x * 1.5) * k, 1.3, (-dir.x * 3 - dir.z * 1.5) * k)), animate);
      }
    }
    wake();
  }
  $('card').addEventListener('click', (e) => {
    const go = e.target.dataset?.go; if (go === undefined) return;
    select(go === '0' ? 0 : ((selected - 1 + Number(go) + T.trees.length) % T.trees.length) + 1);
  });

  function setView(v) {
    cams.setModo(v);
    document.querySelectorAll('#view button').forEach((b) => b.setAttribute('aria-pressed', b.dataset.v === v));
    vehicle.visible = v !== 'cabina';
    scene.fog = v === '2d' ? null : fog;          // the plan camera is 1500 m up
    if (v !== 'cabina') cams.encuadrar(undefined, v === '3d'); else setTime(time);
    wake();
  }
  function home(animate) {
    const p = new THREE.Vector3(a0[0], a0[1] + 1.2, a0[2]).addScaledVector(dir, 13);
    const portrait = innerHeight > innerWidth ? 1.7 : 1;
    cams.mirarA(p, new THREE.Vector3(a0[0], a0[1] + 7 * portrait, a0[2]).addScaledVector(dir, -5 * portrait).add(new THREE.Vector3(dir.z, 0, -dir.x).multiplyScalar(5 * portrait)), animate);
  }

  const packed = new Uint16Array(cb);
  const measure = createMeasure({ scene, line, label: $('mlabel'), wake, pickAt(r) {
    const persp = cams.camera.isPerspectiveCamera;
    const mpp = persp ? (2 * Math.tan(THREE.MathUtils.degToRad(cams.camera.fov / 2))) / canvas.clientHeight : cams.metrosPorPixel();
    const p = cloud.group.visible ? pick(site.cloud, packed, r, mpp, persp) : null;
    return p || new THREE.Raycaster(r.origin, r.direction).intersectObject(ground.ground)[0]?.point || null;
  } });
  $('measure').addEventListener('click', () => { $('measure').setAttribute('aria-pressed', measure.toggle()); });

  // ---- interaction ---------------------------------------------------------
  document.querySelectorAll('#view button').forEach((b) => b.addEventListener('click', () => setView(b.dataset.v)));
  document.querySelectorAll('#mode button').forEach((b) => b.addEventListener('click', () => setMode(b.dataset.m)));
  const layer = (id, f) => $(id).addEventListener('change', (e) => { f(e.target.checked); wake(); });
  layer('s_cloud', (v) => { cloud.group.visible = v; }); layer('s_ref', (v) => { ref.visible = v; }); layer('s_skel', (v) => { skel.visible = v; });
  layer('s_ctx', (v) => { context.group.visible = v; }); layer('s_plot', (v) => { plots.visible = v; }); layer('s_track', (v) => { track.visible = v; });
  layer('reveal', () => setTime(time));
  $('s_thesis').addEventListener('change', async (e) => {
    if (e.target.checked && !thesis) {
      thesis = createCloud(site.thesis, await binary(site.thesis.file), { tint: [0.94, 0.33, 0.16], worldSize: 0.025, groundAt: ground.at });
      scene.add(thesis.group);
    }
    if (thesis) thesis.group.visible = e.target.checked;
    wake();
  });
  $('play').addEventListener('click', () => { playing = !playing; if (playing && time >= t1) setTime(t0); $('play').textContent = playing ? '❚❚' : '▶'; $('play').setAttribute('aria-label', playing ? 'Pausar' : 'Reproducir'); wake(); });
  $('time').addEventListener('input', (e) => setTime(t0 + Number(e.target.value) * (t1 - t0)));
  $('day').addEventListener('change', () => { const d = light.days[$('day').value]; $('hour').max = d.hours_utc.length - 1; $('hour').value = Math.floor(d.hours_utc.length / 2); setLight(); if (selected) select(selected, false); });
  $('hour').addEventListener('input', () => { if (mode !== 'light') setMode('light'); else setLight(); });
  $('zin').addEventListener('click', () => { cams.zoom(0.7); wake(); }); $('zout').addEventListener('click', () => { cams.zoom(1.4); wake(); });
  $('north').addEventListener('click', () => { cams.norte(); wake(); });
  $('fit').addEventListener('click', () => { if (cams.modo === '3d') home(true); else cams.encuadrar(); wake(); });
  const panel = (open) => { $('panel').hidden = !open; $('toggle').setAttribute('aria-expanded', open); document.body.classList.toggle('panel', open); };
  $('toggle').addEventListener('click', () => panel($('panel').hidden));
  if (innerWidth < 760) panel(false);

  const ray = new THREE.Raycaster(), ptr = new THREE.Vector2(); let down = null;
  canvas.addEventListener('pointerdown', (e) => { down = [e.clientX, e.clientY]; wake(); });
  canvas.addEventListener('pointermove', (e) => {
    if (cams.modo === 'cabina' && e.buttons) { look += e.movementX * 0.004; setTime(time); }
  });
  canvas.addEventListener('pointerup', (e) => {
    if (!down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 5) return;
    ptr.set((e.clientX / canvas.clientWidth) * 2 - 1, 1 - (e.clientY / canvas.clientHeight) * 2);
    ray.setFromCamera(ptr, cams.camera);
    if (measure.on) { measure.click(ray.ray); return; }
    let best = 0, score = 0.75;                      // closest trunk axis to the ray, in metres
    const p0 = new THREE.Vector3(), p1 = new THREE.Vector3();
    for (const t of T.trees) {
      p0.set(t.pos[0], t.pos[1] + 0.2, t.pos[2]); p1.set(t.pos[0], t.pos[1] + 2.6, t.pos[2]);
      const d = Math.sqrt(ray.ray.distanceSqToSegment(p0, p1));
      if (d < score) { score = d; best = t.id; }
    }
    select(best, false);
  });
  addEventListener('keydown', (e) => {
    if (e.target.matches('input,select')) return;
    const k = { 1: () => setView('3d'), 2: () => setView('2d'), 3: () => setView('cabina'), f: () => $('fit').click(), n: () => $('north').click(), Escape: () => { if (measure.on) $('measure').click(); else select(0); }, m: () => $('measure').click(),
      ArrowRight: () => selected && select((selected % T.trees.length) + 1), ArrowLeft: () => selected && select(((selected - 2 + T.trees.length) % T.trees.length) + 1), ' ': () => $('play').click() }[e.key];
    if (k) { k(); e.preventDefault(); }
  });
  canvas.addEventListener('wheel', wake, { passive: true });
  cams.orbit.addEventListener('change', wake); cams.mapa.addEventListener('change', wake);
  const resize = () => { engine.resize(cams); wake(); };
  addEventListener('resize', resize); engine.alCambiar(resize); resize();

  $('cmp').textContent = `La fórmula del TFG reflejaba la nube e intercambiaba las dos filas. Las posiciones de Viametris caen sobre la fila corregida, con ${nf(1).format(Math.abs(T.report.along_offset_m))} m de diferencia a lo largo que aún no tiene explicación.`;
  const nice = [0.5, 1, 2, 5, 10, 20, 50, 100, 200];
  function hud() {
    const mpp = cams.metrosPorPixel(), n = nice.find((v) => v / mpp > 60) || 200;
    document.querySelector('#scale i').style.width = `${n / mpp}px`; document.querySelector('#scale span').textContent = `${String(n).replace('.', ',')} m`;
    $('stats').textContent = `${nf(0).format(cloud.total)} puntos, ${nf(1).format(cloud.drawn / 1e6)} M en pantalla · ${T.trees.length} árboles · ${engine.backend}`;
  }

  setTime(t0); setMode(params.get('color') in MODES ? params.get('color') : 'natural'); $('hour').value = 14; setLight(); home(false);
  if (params.has('tree')) select(Number(params.get('tree')), true, false);
  const edl = params.has('noedl') ? null : createEDL(engine.renderer, scene, cams.cam3d);
  let frames = 0;
  const tick = (now) => {
    const dt = Math.min(0.1, (now - last) / 1000), interval = now - last; last = now;
    if (playing) { setTime(time + dt * 4); if (time >= t1) $('play').click(); }
    if (cams.actualizar(dt)) wake();
    if (!dirty) return;
    dirty--;
    cams.camera.updateMatrixWorld();
    const half = canvas.clientHeight / 2;
    cloud.update(cams.camera, half, BUDGET * (engine.calidad.dpr >= 1 ? 1 : 0.6)); context.update(cams.camera, half, MOBILE ? 60_000 : 160_000);
    if (thesis?.group.visible) thesis.update(cams.camera, half, 700_000);
    const c0 = performance.now();
    if (edl && cams.camera.isPerspectiveCamera) edl.render(cams.camera); else engine.renderer.render(scene, cams.camera);
    engine.medir(performance.now() - c0, interval);
    if (frames++ % 6 === 0 || !dirty) hud();
    if (frames === 3) $('load').remove();
  };
  engine.renderer.setAnimationLoop(tick);
  window.__app = { tick, measure, engine, edl, center, cams, cloud, select, setMode, setView, setTime, wake, T, site };
}

start().catch((e) => { console.error(e); const l = $('load'); if (l) l.innerHTML = `<p>No se ha podido abrir el visor. ${e.message}</p>`; });
