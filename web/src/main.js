import * as THREE from 'three/webgpu';
import { color, mix, normalWorldGeometry, uniformArray } from 'three/tsl';
import { Line2 } from 'three/examples/jsm/lines/webgpu/Line2.js';
import { LineGeometry } from 'three/examples/jsm/lines/LineGeometry.js';
import { crearMotor } from './engine.js';
import { crearCamaras } from './cameras.js';
import { binary, json } from './data.js';
import { createTerrain } from './terrain.js';
import { MODES, createCloud } from './cloud.js';
import { createEDL } from './edl.js';
import { createMeasure, pick } from './measure.js';
import { day, initLanguage, nf, onLanguage, t } from './i18n.js';

const $ = (id) => document.getElementById(id);
const params = new URLSearchParams(location.search);
const MOBILE = matchMedia('(pointer: coarse)').matches || innerWidth < 760;
const BUDGET = Number(params.get('points')) || (MOBILE ? 400_000 : 900_000);
const UNIT = (name) => (name.startsWith('S_') ? 'm²' : 'm');
initLanguage($('lang'));

async function start() {
  const canvas = $('c'), scene = new THREE.Scene();
  // Pale from the horizon down, where the ground fades into it, and bluer above.
  const HORIZON = 0xd5dfe6;
  scene.backgroundNode = mix(color(HORIZON), color(0x7fa6cc), normalWorldGeometry.y.clamp(0, 1).pow(0.55));
  const engine = crearMotor(canvas, { forzarWebGL: params.has('webgl') });
  await engine.renderer.init();
  const cams = crearCamaras(canvas);

  const [site, T, light] = await Promise.all([json('site.json'), json('trees.json'), json('light.json')]);
  const bar = document.querySelector('#load progress');
  const meta = MOBILE ? site.cloud_lite : site.cloud;
  const [tb, cb] = await Promise.all([binary('terrain.bin'), binary(meta.file, (f) => { bar.value = f; })]);
  const ground = await createTerrain(scene, site, tb, HORIZON);
  cams.alto = ground.at;
  const trees = T.trees;

  const values = uniformArray(Array.from({ length: trees.length + 1 }, () => 0), 'float');
  const cloud = createCloud(meta, cb, { groundAt: ground.at, treeValues: values, worldSize: MOBILE ? 0.024 : 0.019 });
  scene.add(cloud.group);
  let thesis = null;

  // ---- reference positions and skeletons -----------------------------------
  const flat = (c) => new THREE.MeshBasicNodeMaterial({ color: c });
  const line = (pts, color, width) => {
    const g = new LineGeometry(); g.setPositions(pts.flat());
    return new Line2(g, new THREE.Line2NodeMaterial({ color, linewidth: width, transparent: true, opacity: 0.95 }));
  };
  const ref = new THREE.InstancedMesh(new THREE.CylinderGeometry(0.035, 0.035, 3.2), flat(0x1f8fd0), trees.length);
  const placeRef = (k) => {                        // thicker in plan, where a pole is only a dot
    trees.forEach((tree, i) => { const p = tree.reference_pos || tree.pos; ref.setMatrixAt(i, new THREE.Matrix4().makeScale(k, 1, k).setPosition(p[0], p[1] + 1.6, p[2])); });
    ref.instanceMatrix.needsUpdate = true;
  };
  placeRef(1);
  const seg = [];
  for (const { skeleton: s } of trees) for (const [a, b] of s.edges) seg.push(...s.nodes[a].slice(0, 3), ...s.nodes[b].slice(0, 3));
  const sg = new THREE.BufferGeometry(); sg.setAttribute('position', new THREE.Float32BufferAttribute(seg, 3));
  const skel = new THREE.LineSegments(sg, new THREE.LineBasicNodeMaterial({ color: 0xffb35c, depthTest: false, transparent: true }));
  skel.renderOrder = 3; ref.visible = skel.visible = false;
  const sun = new THREE.Group();
  scene.add(ref, skel, sun);

  // ---- state; frames are drawn on demand -----------------------------------
  let dirty = 3, selected = 0, mode = 'natural', last = performance.now();
  const wake = () => { dirty = 3; };
  const center = trees[Math.floor(trees.length / 2)].pos, a0 = trees[0].pos, a1 = trees.at(-1).pos;
  const dir = new THREE.Vector3(a1[0] - a0[0], 0, a1[2] - a0[2]).normalize();
  cams.encuadre = { cx: center[0], cz: center[2], w: Math.abs(a1[0] - a0[0]) + 8, l: Math.abs(a1[2] - a0[2]) + 8 };

  function setMode(m) {
    mode = m; cloud.U.mode.value = MODES[m];
    document.querySelector(`#mode [value=${m}]`).checked = true;
    $('legend').hidden = m === 'natural' || m === 'tree';
    setLight();
  }
  function setLight() {
    const d = light.days[$('day').value], h = $('hour');
    h.max = d.hours_utc.length - 1;
    const i = Math.min(Number(h.value), d.hours_utc.length - 1), mj = d.mj_day, area = d.lit_area[i], hi = Math.max(...area), lo = Math.min(...area);
    area.forEach((v, k) => { values.array[k + 1] = (v - lo) / (hi - lo || 1); });
    const minutes = Math.round(d.hours_utc[i] * 60);
    $('hout').textContent = `${String(Math.floor(minutes / 60)).padStart(2, '0')}:${String(minutes % 60).padStart(2, '0')}`;
    $('sun').textContent = t('sun', nf().format(d.elevation[i]), nf().format(mj.reduce((a, b) => a + b, 0)), nf().format(Math.min(...mj)), nf().format(Math.max(...mj)));
    const [l0, l1] = { height: ['0 m', `${nf(1).format(3.2)} m`], intensity: [t('low'), t('high')], light: [`${nf(2).format(lo)} m²`, `${nf(2).format(hi)} m² ${t('lit')}`] }[mode] || ['', ''];
    $('l0').textContent = l0; $('l1').textContent = l1;
    sun.clear();
    if (mode === 'light') {
      const a = THREE.MathUtils.degToRad(d.azimuth[i]), e = THREE.MathUtils.degToRad(d.elevation[i]);
      const v = new THREE.Vector3(Math.sin(a) * Math.cos(e), Math.sin(e), -Math.cos(a) * Math.cos(e)).multiplyScalar(30);
      const c = new THREE.Vector3(...center).add(new THREE.Vector3(0, 1.5, 0));
      const ball = new THREE.Mesh(new THREE.SphereGeometry(1.2, 24, 12), flat(0xffd75e)); ball.position.copy(c).add(v);
      sun.add(line([c.toArray(), c.clone().add(v).toArray()], 0xffc531, 3), ball);
    }
    wake();
  }

  function card() {
    const el = $('card'); el.hidden = !selected;
    if (!selected) return;
    const tree = trees[selected - 1], sign = new Intl.NumberFormat(t('locale'), { maximumFractionDigits: 0, signDisplay: 'exceptZero' });
    const rows = T.features.map((n) => {
      const v = tree.features[n], r = tree.reference?.[n], e = r && v != null ? ((v - r) / r) * 100 : null, f = (x) => (x == null ? '' : nf(2).format(x));
      return `<tr><td>${t(n)}, ${UNIT(n)}</td><td>${f(v)}</td><td>${f(r)}</td><td class="${Math.abs(e) > 20 ? 'bad' : ''}">${e == null ? '' : sign.format(e) + ' %'}</td></tr>`;
    }).join('');
    const extra = [[t('canopy'), `${nf(2).format(tree.canopy_volume)} m³`], [t('direct', day($('day').value)), `${nf().format(light.days[$('day').value].mj_day[selected - 1])} MJ`],
      [t('position'), `${nf(1).format(tree.utm[0])} E, ${nf(1).format(tree.utm[1])} N`]].map(([a, b]) => `<tr><td>${a}</td><td colspan="3">${b}</td></tr>`).join('');
    el.innerHTML = `<header><h2>${t('treeN', selected)}</h2><button data-go="-1" aria-label="${t('prev')}">‹</button><button data-go="1" aria-label="${t('next')}">›</button><button data-go="0" aria-label="${t('close')}">×</button></header>
      <table><thead><tr><th></th><th>Ouster</th><th>Viametris</th><th>${t('diff')}</th></tr></thead><tbody>${rows}</tbody><tfoot>${extra}</tfoot></table>`;
  }
  function select(id, move = true, animate = true) {
    selected = id; cloud.U.selected.value = id; card();
    if (id && move && cams.modo === '3d') {
      const [x, y, z] = trees[id - 1].pos, small = innerWidth < 760, k = small ? 2 : 1;  // on phones the card covers the upper half
      const p = new THREE.Vector3(x, y + (small ? 2.6 : 1.3), z);
      cams.mirarA(p, p.clone().add(new THREE.Vector3((dir.z * 3 - dir.x * 1.5) * k, 1.3, (-dir.x * 3 - dir.z * 1.5) * k)), animate);
    }
    wake();
  }
  const step = (n) => select(((selected - 1 + n + trees.length) % trees.length) + 1);
  $('card').addEventListener('click', (e) => {
    const go = e.target.dataset?.go; if (go === undefined) return;
    if (go === '0') select(0); else { step(Number(go)); $('card').querySelector(`[data-go="${go}"]`).focus(); }
  });

  function setView(v) {
    cams.setModo(v);
    document.querySelectorAll('#view button').forEach((b) => b.setAttribute('aria-pressed', b.dataset.v === v));
    placeRef(v === '2d' ? 7 : 1);
    if (v === '2d') cams.encuadrar(undefined, false);
    wake();
  }
  function home(animate) {
    const p = new THREE.Vector3(a0[0], a0[1] + 1.2, a0[2]).addScaledVector(dir, 11), k = innerHeight > innerWidth ? 1.7 : 1;
    cams.mirarA(p, new THREE.Vector3(a0[0], a0[1] + 4.5 * k, a0[2]).addScaledVector(dir, -4 * k).add(new THREE.Vector3(dir.z, 0, -dir.x).multiplyScalar(6 * k)), animate);
  }

  const packed = new Uint16Array(cb);
  const measure = createMeasure({ scene, line, label: $('mlabel'), wake, pickAt(r) {
    const persp = cams.camera.isPerspectiveCamera;
    const mpp = persp ? (2 * Math.tan(THREE.MathUtils.degToRad(cams.camera.fov / 2))) / canvas.clientHeight : cams.metrosPorPixel();
    const p = cloud.group.visible ? pick(meta, packed, r, mpp, persp) : null;
    return p || new THREE.Raycaster(r.origin, r.direction).intersectObject(ground.ground)[0]?.point || null;
  } });

  // ---- menus and controls --------------------------------------------------
  const menus = [...document.querySelectorAll('#menus details')];
  const closeMenus = () => menus.forEach((m) => { m.open = false; });
  menus.forEach((m) => m.addEventListener('toggle', () => { if (m.open) menus.forEach((o) => { if (o !== m) o.open = false; }); }));
  addEventListener('pointerdown', (e) => { if (!e.target.closest?.('#menus')) closeMenus(); });
  document.querySelectorAll('#view button').forEach((b) => b.addEventListener('click', () => setView(b.dataset.v)));
  $('mode').addEventListener('change', (e) => setMode(e.target.value));
  const layer = (id, f) => $(id).addEventListener('change', (e) => { f(e.target.checked); wake(); });
  layer('s_cloud', (v) => { cloud.group.visible = v; }); layer('s_ref', (v) => { ref.visible = v; }); layer('s_skel', (v) => { skel.visible = v; });
  layer('s_detail', (v) => { ground.U.detail.value = v ? 1 : 0; ground.tufts.visible = v; });
  $('s_thesis').addEventListener('change', async (e) => {
    if (e.target.checked && !thesis) {
      thesis = createCloud(site.thesis, await binary(site.thesis.file), { tint: [0.94, 0.33, 0.16], worldSize: 0.025, groundAt: ground.at });
      scene.add(thesis.group);
    }
    if (thesis) thesis.group.visible = $('s_thesis').checked;
    wake();
  });
  const fillDays = () => { const v = $('day').value || '06-21'; $('day').replaceChildren(...Object.keys(light.days).map((d) => new Option(day(d), d))); $('day').value = v; };
  $('day').addEventListener('change', () => { const d = light.days[$('day').value]; $('hour').max = d.hours_utc.length - 1; $('hour').value = Math.floor(d.hours_utc.length / 2); setMode('light'); card(); });
  $('hour').addEventListener('input', () => setMode('light'));
  $('measure').addEventListener('click', () => { $('measure').setAttribute('aria-pressed', measure.toggle()); });
  $('zin').addEventListener('click', () => { cams.zoom(0.7); wake(); }); $('zout').addEventListener('click', () => { cams.zoom(1.4); wake(); });
  $('north').addEventListener('click', () => { cams.norte(); wake(); });
  $('fit').addEventListener('click', () => { if (cams.modo === '3d') home(true); else cams.encuadrar(); wake(); });

  const ray = new THREE.Raycaster(), ptr = new THREE.Vector2(); let down = null;
  canvas.addEventListener('pointerdown', (e) => { down = [e.clientX, e.clientY]; wake(); });
  canvas.addEventListener('pointerup', (e) => {
    if (!down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 5) return;
    const box = canvas.getBoundingClientRect();
    ptr.set(((e.clientX - box.left) / box.width) * 2 - 1, 1 - ((e.clientY - box.top) / box.height) * 2);
    ray.setFromCamera(ptr, cams.camera);
    if (measure.on) { measure.click(ray.ray); return; }
    let best = 0, score = 0.75;                    // closest trunk axis to the ray, in metres
    const p0 = new THREE.Vector3(), p1 = new THREE.Vector3();
    for (const { id, pos: [x, y, z] } of trees) {
      const d = Math.sqrt(ray.ray.distanceSqToSegment(p0.set(x, y + 0.2, z), p1.set(x, y + 2.6, z)));
      if (d < score) { score = d; best = id; }
    }
    select(best, false);
  });
  addEventListener('keydown', (e) => {
    if (e.key === 'Escape') {
      const open = menus.find((m) => m.open);
      if (open) { open.open = false; open.firstElementChild.focus(); } else if (measure.on) $('measure').click(); else select(0);
      return;
    }
    if (e.target.matches('input,select') || e.metaKey || e.ctrlKey || e.altKey) return;
    const k = { 1: () => setView('3d'), 2: () => setView('2d'), f: () => $('fit').click(), n: () => $('north').click(), m: () => $('measure').click(),
      ArrowRight: () => selected && step(1), ArrowLeft: () => selected && step(-1) }[e.key];
    if (k) { k(); e.preventDefault(); }
  });
  canvas.addEventListener('wheel', wake, { passive: true });
  cams.orbit.addEventListener('change', wake); cams.mapa.addEventListener('change', wake);
  const resize = () => { engine.resize(cams); wake(); };
  new ResizeObserver(resize).observe(canvas.parentElement); engine.alCambiar(resize); resize();

  const nice = [0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 50, 100, 200];
  function hud() {
    const mpp = cams.metrosPorPixel(), n = nice.find((v) => v / mpp > 50) || 200;
    document.querySelector('#scale i').style.width = `${n / mpp}px`; document.querySelector('#scale span').textContent = `${nf(n < 1 ? 1 : 0).format(n)} m`;
  }
  function texts() {
    $('cmp').textContent = t('compare', nf(1).format(Math.abs(T.report.along_offset_m)));
    $('stats').textContent = t('stats', nf().format(cloud.total), trees.length);
    fillDays(); setLight(); card(); measure.refresh(); hud();
  }
  onLanguage(texts);

  fillDays(); $('hour').max = 99; $('hour').value = 14;
  setMode(params.get('color') in MODES ? params.get('color') : 'natural'); home(false); texts();
  if (params.has('tree')) select(Number(params.get('tree')), true, false);
  const edl = params.has('noedl') ? null : createEDL(engine.renderer, scene, cams.cam3d);
  const draw = (budget) => {
    cams.camera.updateMatrixWorld();
    const half = canvas.clientHeight / 2;
    cloud.update(cams.camera, half, budget);
    ground.tufts.geometry.instanceCount = Math.round(ground.tufts.userData.total * (still ? 1 : 0.45));  // random order: any part is an even sample
    if (thesis?.group.visible) thesis.update(cams.camera, half, 700_000);
    ground.U.plan.value = cams.modo === '2d' ? Math.min(1, Math.max(0, 2 - cams.metrosPorPixel() / 0.02)) : 0;
    ground.U.pixel.value = cams.modo === '2d' ? cams.metrosPorPixel() : 0;
    if (edl && cams.camera.isPerspectiveCamera) edl.render(cams.camera); else engine.renderer.render(scene, cams.camera);
  };
  let frames = 0, moved = 0, still = false;
  const tick = (now) => {
    const dt = Math.min(0.1, (now - last) / 1000), interval = now - last; last = now;
    if (cams.actualizar(dt)) wake();
    if (!dirty) {
      // Nothing moves: draw once more with every point and at full resolution.
      if (!still && frames > 3 && now - moved > 180) { still = true; engine.resize(cams, true); draw(MOBILE ? BUDGET * 2 : Infinity); }
      return;
    }
    dirty--; moved = now;
    if (still) { still = false; engine.resize(cams); }
    const c0 = performance.now();
    draw(BUDGET * (engine.calidad.dpr >= 1 ? 1 : 0.6));
    engine.medir(performance.now() - c0, interval);
    if (frames++ % 6 === 0 || !dirty) hud();
    if (frames === 3) { $('load').remove(); performance.mark('ready'); }
  };
  engine.renderer.setAnimationLoop(tick);
  performance.mark('built');
  window.__app = { tick, engine, cams, cloud, measure, select, setMode, setView, wake, T, site, ground };
}

start().catch((e) => { console.error(e); const l = $('load'); if (l) l.textContent = `${t('failed')} ${e.file ? t('missing', e.file) : e.message}`; });
