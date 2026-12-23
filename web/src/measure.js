// Distance between two points picked on the cloud (or on the ground when no point is near the cursor).
import * as THREE from 'three/webgpu';
import { nf, t } from './i18n.js';

/** Frontmost cloud point within ``px`` pixels of the ray, or null. Reads the packed buffer directly. */
export function pick(meta, u16, ray, mpp, persp, px = 6) {
  const { origin: o, direction: d } = ray, [mx, my, mz] = meta.min, s = meta.scale, box = new THREE.Box3(), hit = new THREE.Vector3();
  let best = Infinity, out = null;
  for (const c of meta.chunks) {
    box.min.set(...c.min); box.max.set(...c.max); box.expandByScalar(0.1);
    if (!ray.intersectBox(box, hit)) continue;
    for (let i = c.start * 4, e = (c.start + c.count) * 4; i < e; i += 4) {
      const x = u16[i] * s + mx - o.x, y = u16[i + 1] * s + my - o.y, z = u16[i + 2] * s + mz - o.z, along = x * d.x + y * d.y + z * d.z;
      if (along < 0.1 || along >= best) continue;
      const r = px * mpp * (persp ? along : 1);
      if (x * x + y * y + z * z - along * along < r * r) { best = along; out = i; }
    }
  }
  return out === null ? null : new THREE.Vector3(u16[out] * s + mx, u16[out + 1] * s + my, u16[out + 2] * s + mz);
}

export function createMeasure({ scene, line, label, pickAt, wake }) {
  const group = new THREE.Group(); group.renderOrder = 5; scene.add(group);
  let pts = [], on = false;
  const draw = () => {
    group.clear();
    for (const p of pts) { const m = new THREE.Mesh(new THREE.SphereGeometry(0.03, 12, 8), new THREE.MeshBasicNodeMaterial({ color: 0xffffff, depthTest: false })); m.position.copy(p); group.add(m); }
    if (pts.length === 2) { const l = line(pts.map((p) => p.toArray()), 0xffffff, 3); l.material.depthTest = false; group.add(l); }
    label.hidden = !on;
    label.textContent = pts.length === 2 ? t('distance', nf(2).format(pts[0].distanceTo(pts[1])), nf(2).format(Math.abs(pts[0].y - pts[1].y))) : t(pts.length ? 'second' : 'first');
    wake();
  };
  return {
    get on() { return on; }, get points() { return pts; },
    refresh: () => { if (on) draw(); },
    toggle(v = !on) { on = v; pts = []; draw(); return on; },
    click(ray) { const p = pickAt(ray); if (!p) return; pts = pts.length === 2 ? [p] : [...pts, p]; draw(); },
  };
}
