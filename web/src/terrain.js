// ICGC terrain (0.5 m) with the 10 cm orthophoto, and a flat apron with the 50 cm one.
import * as THREE from 'three/webgpu';
import { dataUrl } from './data.js';

export async function createTerrain(scene, site, buffer, renderer) {
  const { nx, nz, step, x0, z0, scale } = site.terrain;
  const h = new Uint16Array(buffer);
  const pos = new Float32Array(nx * nz * 3), uv = new Float32Array(nx * nz * 2), idx = new Uint32Array((nx - 1) * (nz - 1) * 6);
  for (let j = 0, k = 0; j < nz; j++) for (let i = 0; i < nx; i++, k++) {
    pos[k * 3] = x0 + i * step; pos[k * 3 + 1] = h[k] * scale; pos[k * 3 + 2] = z0 + j * step;
    uv[k * 2] = i / (nx - 1); uv[k * 2 + 1] = 1 - j / (nz - 1);
  }
  for (let j = 0, t = 0; j < nz - 1; j++) for (let i = 0; i < nx - 1; i++) {
    const a = j * nx + i;
    idx.set([a, a + nx, a + 1, a + 1, a + nx, a + nx + 1], t); t += 6;
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  geo.setAttribute('uv', new THREE.BufferAttribute(uv, 2));
  geo.setIndex(new THREE.BufferAttribute(idx, 1));
  const loader = new THREE.TextureLoader();
  const [near, far] = await Promise.all(['ortho.jpg', 'ortho_far.jpg'].map((f) => loader.loadAsync(dataUrl(f))));
  for (const t of [near, far]) { t.colorSpace = THREE.SRGBColorSpace; t.anisotropy = 8; }
  const ground = new THREE.Mesh(geo, new THREE.MeshBasicNodeMaterial({ map: near }));
  scene.add(ground);

  const W = (nx - 1) * step, L = (nz - 1) * step, m = site.far_margin;
  let edge = 0, n = 0;
  for (let i = 0; i < nx; i++) { edge += h[i] + h[(nz - 1) * nx + i]; n += 2; }
  const apron = new THREE.Mesh(new THREE.PlaneGeometry(W + 2 * m, L + 2 * m).rotateX(-Math.PI / 2), new THREE.MeshBasicNodeMaterial({ map: far }));
  apron.position.set(x0 + W / 2, (edge / n) * scale - 1.2, z0 + L / 2);
  scene.add(apron);

  const at = (x, z) => {
    const fx = Math.min(nx - 1.001, Math.max(0, (x - x0) / step)), fz = Math.min(nz - 1.001, Math.max(0, (z - z0) / step));
    const i = fx | 0, j = fz | 0, u = fx - i, v = fz - j, q = (a, b) => h[(j + b) * nx + i + a] * scale;
    return (q(0, 0) * (1 - u) + q(1, 0) * u) * (1 - v) + (q(0, 1) * (1 - u) + q(1, 1) * u) * v;
  };
  return { ground, at };
}
