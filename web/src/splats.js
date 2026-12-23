// Trees as Gaussian splats with Spark (WebGL). Splats come straight from the LiDAR points: position from the
// point, shape from the local surface (PCA of its neighbours), colour from intensity and height.
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { SparkRenderer, SplatMesh } from '@sparkjsdev/spark';
import { binary, json } from './data.js';
import { initLanguage, nf, onLanguage, t } from './i18n.js';

const $ = (id) => document.getElementById(id);
initLanguage($('lang'));
const PER_TREE = 45_000, GROUP = 5;

/** Smallest-variance axis and spreads of a 3x3 covariance, by Jacobi rotations. */
function eigen(c) {
  const a = [[c[0], c[1], c[2]], [c[1], c[3], c[4]], [c[2], c[4], c[5]]], v = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
  for (let s = 0; s < 8; s++) for (const [p, q] of [[0, 1], [0, 2], [1, 2]]) {
    if (Math.abs(a[p][q]) < 1e-12) continue;
    const th = (a[q][q] - a[p][p]) / (2 * a[p][q]), t = Math.sign(th || 1) / (Math.abs(th) + Math.hypot(th, 1)), k = 1 / Math.hypot(t, 1), n = t * k;
    for (let i = 0; i < 3; i++) { const x = a[i][p], y = a[i][q]; a[i][p] = k * x - n * y; a[i][q] = n * x + k * y; }
    for (let i = 0; i < 3; i++) { const x = a[p][i], y = a[q][i]; a[p][i] = k * x - n * y; a[q][i] = n * x + k * y; }
    for (let i = 0; i < 3; i++) { const x = v[i][p], y = v[i][q]; v[i][p] = k * x - n * y; v[i][q] = n * x + k * y; }
  }
  return { l: [a[0][0], a[1][1], a[2][2]], v };
}

async function start() {
  const [site, T, buf] = await Promise.all([json('site.json'), json('trees.json'), binary('cloud.bin')]);
  const u16 = new Uint16Array(buf), { min, scale } = site.cloud;
  const canvas = $('c'), renderer = new THREE.WebGLRenderer({ canvas, antialias: false });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 1.5));
  const scene = new THREE.Scene(); scene.background = new THREE.Color(0x11161a);
  const camera = new THREE.PerspectiveCamera(45, 1, 0.05, 200), orbit = new OrbitControls(camera, canvas);
  orbit.enableDamping = true;
  scene.add(new SparkRenderer({ renderer }));
  let total = 0;
  const texts = () => {
    const v = $('tree').value || 0;
    $('tree').replaceChildren(...Array.from({ length: Math.ceil(T.trees.length / GROUP) }, (_, k) => new Option(t('treesRange', k * GROUP + 1, Math.min(T.trees.length, (k + 1) * GROUP)), k * GROUP)));
    $('tree').value = v;
    if (total) $('stats').textContent = t('nSplats', nf().format(total));
  };
  texts(); onLanguage(texts);

  let mesh = null, base = 1;
  async function show(from) {
    $('stats').textContent = t('computing');
    await new Promise((r) => setTimeout(r, 20));
    const pts = [], count = new Map();
    for (let i = 0; i < u16.length; i += 4) {
      const id = u16[i + 3] >> 8;
      if (id <= from || id > from + GROUP) continue;
      const n = count.get(id) || 0; if (n >= PER_TREE) continue;
      count.set(id, n + 1);
      pts.push(u16[i] * scale + min[0], u16[i + 1] * scale + min[1], u16[i + 2] * scale + min[2], (u16[i + 3] & 255) / 255);
    }
    const n = pts.length / 4, cell = 0.06, grid = new Map(), key = (x, y, z) => `${x},${y},${z}`;
    for (let i = 0; i < n; i++) {
      const k = key(Math.floor(pts[i * 4] / cell), Math.floor(pts[i * 4 + 1] / cell), Math.floor(pts[i * 4 + 2] / cell));
      const g = grid.get(k) || [0, 0, 0, 0, 0, 0, 0, 0, 0, 0], x = pts[i * 4], y = pts[i * 4 + 1], z = pts[i * 4 + 2];
      g[0]++; g[1] += x; g[2] += y; g[3] += z; g[4] += x * x; g[5] += x * y; g[6] += x * z; g[7] += y * y; g[8] += y * z; g[9] += z * z;
      grid.set(k, g);
    }
    const shape = new Map(), M = new THREE.Matrix4();
    for (const [k, g] of grid) {
      const m = g[0], a = g[1] / m, b = g[2] / m, c = g[3] / m;
      const { l, v } = eigen([g[4] / m - a * a, g[5] / m - a * b, g[6] / m - a * c, g[7] / m - b * b, g[8] / m - b * c, g[9] / m - c * c]);
      const s = l.map((e) => Math.min(0.016, Math.max(0.003, Math.sqrt(Math.max(0, e)) * 1.6 / Math.cbrt(Math.max(1, m / 3)))));
      const det = v[0][0] * (v[1][1] * v[2][2] - v[1][2] * v[2][1]) - v[0][1] * (v[1][0] * v[2][2] - v[1][2] * v[2][0]) + v[0][2] * (v[1][0] * v[2][1] - v[1][1] * v[2][0]);
      const f = det < 0 ? -1 : 1;
      M.set(v[0][0], v[0][1], v[0][2] * f, 0, v[1][0], v[1][1], v[1][2] * f, 0, v[2][0], v[2][1], v[2][2] * f, 0, 0, 0, 0, 1);
      const n = l.indexOf(Math.min(...l)), light = 0.45 + 0.75 * Math.abs(v[0][n] * 0.45 + v[1][n] * 0.8 + v[2][n] * 0.4);
      shape.set(k, { light, q: new THREE.Quaternion().setFromRotationMatrix(M), s: new THREE.Vector3(...s) });
    }
    const first = T.trees[from], last = T.trees[Math.min(T.trees.length, from + GROUP) - 1];
    const o = new THREE.Vector3(...first.pos).add(new THREE.Vector3(...last.pos)).multiplyScalar(0.5);
    const lo = new THREE.Color(0x2a1c10), hi = new THREE.Color(0xa9bd55), col = new THREE.Color(), p = new THREE.Vector3();
    const next = new SplatMesh({ constructSplats: (splats) => {
      for (let i = 0; i < n; i++) {
        const x = pts[i * 4], y = pts[i * 4 + 1], z = pts[i * 4 + 2], h = shape.get(key(Math.floor(x / cell), Math.floor(y / cell), Math.floor(z / cell)));
        col.lerpColors(lo, hi, Math.min(1, pts[i * 4 + 3] * 0.8 + Math.min(1, (y - o.y) / 3) * 0.2)).multiplyScalar(h.light);
        splats.pushSplat(p.set(x - o.x, y - o.y, z - o.z), h.s, h.q, 0.85, col);
      }
    } });
    await next.initialized;
    if (mesh) { scene.remove(mesh); mesh.dispose(); }
    mesh = next; scene.add(mesh);
    const d = new THREE.Vector3(...last.pos).sub(new THREE.Vector3(...first.pos)).normalize();
    orbit.target.set(0, 1.3, 0); camera.position.set(-d.z * -7, 2.2, d.x * -7);
    total = n; $('stats').textContent = t('nSplats', nf().format(n));
    window.__splats = { n, mesh, scene, camera, orbit };
  }
  const resize = () => { const { clientWidth: w, clientHeight: h } = canvas.parentElement; renderer.setSize(w, h, false); camera.aspect = w / h; camera.updateProjectionMatrix(); };
  new ResizeObserver(resize).observe(canvas.parentElement); resize();
  $('tree').addEventListener('change', () => show(Number($('tree').value)));
  // Spark only accepts uniform mesh scaling, so the slider changes the size of each splat, not the tree.
  $('size').addEventListener('input', () => { base = Number($('size').value); if (mesh) rescale(); });
  let applied = 1;
  function rescale() {
    const k = base / applied; applied = base;
    mesh.packedSplats.forEachSplat((i, c, s, q, o, col) => mesh.packedSplats.setSplat(i, c, s.multiplyScalar(k), q, o, col));
    mesh.packedSplats.needsUpdate = true; mesh.updateVersion?.();
  }
  const showBase = show; show = async (f) => { await showBase(f); applied = 1; if (base !== 1) rescale(); };
  await show(0);
  renderer.setAnimationLoop(() => { orbit.update(); renderer.render(scene, camera); });
}
start().catch((e) => { console.error(e); $('stats').textContent = `${t('failed')} ${e.file ? t('missing', e.file) : e.message}`; });
