// ICGC terrain with the 25 cm orthophoto of 2024. Only the surroundings of the row are drawn; they fade into the sky.
// From close up the photo only gives the colour. Grain comes from two CC0 materials, placed by the infrared band
// (grass or bare soil), and from the relief that the own scan measured next to the row (2.5 cm).
import * as THREE from 'three/webgpu';
import { Fn, abs, attribute, cameraPosition, color, cos, dot, float, fract, length, luminance, max, mix, mx_noise_float, normalize, positionGeometry, positionWorld, select, sin, smoothstep, texture, uniform, uv, varying, vec2, vec3 } from 'three/tsl';
import { dataUrl } from './data.js';

const MEAN = { grass: [0.1294, 0.1652, 0.0318], soil: [0.2001, 0.1235, 0.0564] };  // linear mean of each material
const SIZE = { grass: 1.3, soil: 1.3 };                                           // metres per tile

const REACH = [24, 40];                                                            // metres from the row: the ground starts to fade, ends
const GREEN = vec3(0.86, 1.1, 0.4);                                               // grass hue at luminance 1

export async function createTerrain(scene, site, buffer, horizon) {
  const { nx, nz, step, x0, z0, scale } = site.terrain;
  const h = new Uint16Array(buffer);
  const pos = new Float32Array(nx * nz * 3), uvs = new Float32Array(nx * nz * 2), idx = new Uint32Array((nx - 1) * (nz - 1) * 6);
  for (let j = 0, k = 0; j < nz; j++) for (let i = 0; i < nx; i++, k++) {
    pos[k * 3] = x0 + i * step; pos[k * 3 + 1] = h[k] * scale; pos[k * 3 + 2] = z0 + j * step;
    uvs[k * 2] = i / (nx - 1); uvs[k * 2 + 1] = 1 - j / (nz - 1);
  }
  const { origin: o, dir: d, s0, length: L, across: [c0, c1], cell, depth } = site.strip;
  let used = 0;
  for (let j = 0; j < nz - 1; j++) for (let i = 0; i < nx - 1; i++) {
    const x = x0 + i * step - o[0], z = z0 + j * step - o[1], s = x * d[0] + z * d[1] - s0, c = x * d[1] - z * d[0];
    if (Math.hypot(c, Math.max(0, -s, s - L)) > REACH[1] + 1) continue;
    const a = j * nx + i;
    idx.set([a, a + nx, a + 1, a + 1, a + nx, a + nx + 1], used); used += 6;
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  geo.setAttribute('uv', new THREE.BufferAttribute(uvs, 2));
  geo.setIndex(new THREE.BufferAttribute(idx.slice(0, used), 1));

  const loader = new THREE.TextureLoader();
  const load = async (url, { srgb = true, tile = false } = {}) => {
    const t = await loader.loadAsync(url);
    t.colorSpace = srgb ? THREE.SRGBColorSpace : THREE.NoColorSpace; t.anisotropy = 16;
    if (tile) t.wrapS = t.wrapT = THREE.RepeatWrapping;
    return t;
  };
  const [photo, clean, mask, relief, shadeMap, grass, soil] = await Promise.all([
    load(dataUrl('ortho.webp')), load(dataUrl('ground.webp')), load(dataUrl('mask.webp'), { srgb: false }),
    load(dataUrl('relief.webp'), { srgb: false }), load(dataUrl('shade.webp'), { srgb: false }),
    load('./textures/grass.webp', { tile: true }), load('./textures/soil.webp', { tile: true }),
  ]);

  const U = { detail: uniform(1), plan: uniform(0), pixel: uniform(0), sun: uniform(new THREE.Vector3(-0.45, 0.72, 0.52).normalize()) };
  const material = new THREE.MeshBasicNodeMaterial();
  material.colorNode = Fn(() => {
    const p = positionWorld.xz, m = texture(mask, uv());

    // Strip next to the row: s along it, c to its left.
    const q = p.sub(vec2(...o)), s = q.x.mul(d[0]).add(q.y.mul(d[1])).sub(s0), c = q.x.mul(d[1]).sub(q.y.mul(d[0]));
    const st = vec2(s.div(L), float(1).sub(c.sub(c0).div(c1 - c0)));
    const inside = s.greaterThan(0).and(s.lessThan(L)).and(c.greaterThan(c0)).and(c.lessThan(c1)).select(1, 0);
    const rel = (du, dv) => texture(relief, st.add(vec2(du * cell / L, -dv * cell / (c1 - c0))));
    const r = rel(0, 0).toVar(), cover = r.b.mul(inside).toVar();
    const slope = (a, b) => a.r.sub(b.r).mul(2 * depth).div(4 * cell).mul(cover);
    const gs = slope(rel(2, 0), rel(-2, 0)).toVar(), gc = slope(rel(0, 2), rel(0, -2)).toVar();
    // Back to world axes: along = (d0, d1), left = (d1, -d0) in x, z.
    const n = normalize(vec3(gs.mul(d[0]).add(gc.mul(d[1])).negate(), 1, gs.mul(d[1]).sub(gc.mul(d[0])).negate()));
    const lit = dot(n, U.sun).div(U.sun.y).clamp(0.45, 1.5);

    // Shade of the row: sun and sky that reach the ground through the measured canopy.
    const half = site.strip.shade, sh = texture(shadeMap, vec2(s.div(L), float(1).sub(c.add(half).div(2 * half))));
    const under = s.greaterThan(0).and(s.lessThan(L)).and(abs(c).lessThan(half)).select(1, 0);
    const shaded = mix(1, sh.r.mul(0.62).add(sh.g.mul(0.38)).add(0.04), under).toVar();

    // Each material twice, turned and at another scale, so that the tiles do not repeat visibly.
    const swap = smoothstep(-0.25, 0.25, mx_noise_float(p.mul(0.45)));
    // Seen from afar the largest stones would draw a grid: lower the contrast as pixels grow.
    const metres = select(U.pixel.greaterThan(0), U.pixel, length(positionWorld.sub(cameraPosition)).mul(0.0008)), calm = smoothstep(0.008, 0.045, metres).mul(0.75).toVar();
    const grain = (t, name) => {
      const a = texture(t, p.div(SIZE[name])).rgb, b = texture(t, vec2(p.x.mul(0.8).add(p.y.mul(0.6)), p.y.mul(0.8).sub(p.x.mul(0.6))).div(SIZE[name] * 1.37)).rgb;
      const k = mix(a, b, swap), mean = new THREE.Color(...MEAN[name]);
      return mix(mix(vec3(luminance(k)).div(0.2126 * mean.r + 0.7152 * mean.g + 0.0722 * mean.b), k.div(vec3(mean.r, mean.g, mean.b)), 0.35).clamp(0, 3), vec3(1), calm);
    };
    const g = grain(grass, 'grass').toVar(), e = grain(soil, 'soil').toVar();
    const patch = mx_noise_float(p.mul(1.7)).mul(0.24).add(mx_noise_float(p.mul(9)).mul(0.22));
    const veg = m.r.add(patch).add(r.g.sub(0.5).mul(cover).mul(0.7));
    const isGrass = smoothstep(0.3, 0.44, veg.add(luminance(g).sub(1).mul(0.14)));

    const base = texture(clean, uv()).rgb, tone = luminance(base).max(0.004).toVar(), hue = base.div(tone);
    // Even out the photo's own light: its shadows would otherwise be painted on the ground.
    const level = (target) => tone.pow(0.24).mul(target ** 0.76);
    const own = smoothstep(0.02, 0.25, tone);                       // dark pixels have no reliable colour
    const brown = mix(vec3(1.22, 0.97, 0.7), hue, own.mul(0.4)).mul(level(0.33)), green = mix(GREEN, hue, own.mul(0.3)).mul(level(0.14));
    const ground = mix(brown.mul(e), green.mul(g), isGrass).mul(lit).mul(shaded);
    const away = length(vec2(c, max(s.negate(), s.sub(L)).max(0)));
    return mix(mix(texture(photo, uv()).rgb, ground, U.detail), color(horizon), smoothstep(...REACH, away));
  })();
  const ground = new THREE.Mesh(geo, material);
  scene.add(ground);

  const W = (nx - 1) * step, D = (nz - 1) * step;
  const at = (x, z) => {
    const fx = Math.min(nx - 1.001, Math.max(0, (x - x0) / step)), fz = Math.min(nz - 1.001, Math.max(0, (z - z0) / step));
    const i = fx | 0, j = fz | 0, u = fx - i, v = fz - j, q = (a, b) => h[(j + b) * nx + i + a] * scale;
    return (q(0, 0) * (1 - u) + q(1, 0) * u) * (1 - v) + (q(0, 1) * (1 - u) + q(1, 1) * u) * v;
  };
  const tufts = createGrass(site.strip, mask.image, { x0, z0, W, D }, at, U);
  scene.add(tufts);
  return { ground, at, U, tufts };
}

/** Grass tufts on the green strips around the row. They stand where the infrared band sees vegetation; each blade is illustrative. */
function createGrass({ origin: o, dir: d, s0, length: L }, image, box, at, U) {
  const w = 1040, ctx = Object.assign(document.createElement('canvas'), { width: w, height: w }).getContext('2d', { willReadFrequently: true });
  ctx.drawImage(image, 0, 0, w, w);
  const px = ctx.getImageData(0, 0, w, w).data;
  const count = matchMedia('(pointer: coarse)').matches || innerWidth < 760 ? 40_000 : 260_000, reach = 14;
  const place = new Float32Array(count * 4), look = new Float32Array(count * 3);
  let n = 0;
  for (let i = 0; i < count * 12 && n < count; i++) {
    const s = s0 - 6 + Math.random() * (L + 12), c = (Math.random() * 2 - 1) * reach;
    const x = o[0] + s * d[0] + c * d[1], z = o[1] + s * d[1] - c * d[0];
    const k = ((((z - box.z0) / box.D) * w) | 0) * w + ((((x - box.x0) / box.W) * w) | 0), veg = px[k * 4] / 255, shade = Math.max(0, 1 - Math.abs(c) / 0.9);
    if (Math.random() > (veg - 0.2) * 1.8 + 0.03) continue;
    place.set([x, at(x, z), z, Math.random() * Math.PI * 2], n * 4);
    look.set([0.035 + 0.06 * Math.random() * (0.5 + veg), Math.random(), shade], n * 3); n++;
  }
  // Seven one-triangle blades, unit height.
  const v = [], T = 7;
  for (let b = 0; b < T; b++) {
    const a = (b / T) * Math.PI * 2 + b, r = 0.45 * ((b * 0.618) % 1), hh = 0.6 + 0.4 * ((b * 0.382) % 1), lean = 0.45;
    const cx = Math.cos(a) * r, cz = Math.sin(a) * r, tx = -Math.sin(a) * 0.055, tz = Math.cos(a) * 0.055;
    v.push(cx - tx, 0, cz - tz, cx + tx, 0, cz + tz, cx + Math.cos(a) * lean, hh, cz + Math.sin(a) * lean);
  }
  const geo = new THREE.InstancedBufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(v, 3));
  geo.setAttribute('place', new THREE.InstancedBufferAttribute(place, 4)); geo.setAttribute('look', new THREE.InstancedBufferAttribute(look, 3));
  geo.instanceCount = n;
  const at4 = attribute('place', 'vec4'), lk = attribute('look', 'vec3');
  const fade = max(float(1).sub(smoothstep(24, 55, length(at4.xyz.sub(cameraPosition)))), U.plan).mul(U.detail);
  const q = positionGeometry.mul(vec3(1.5, 1, 1.5)).mul(lk.x).mul(fade), cs = cos(at4.w), sn = sin(at4.w);
  const mat = new THREE.MeshBasicNodeMaterial({ side: THREE.DoubleSide });
  mat.positionNode = vec3(q.x.mul(cs).sub(q.z.mul(sn)), q.y, q.x.mul(sn).add(q.z.mul(cs))).add(at4.xyz);
  const tip = varying(positionGeometry.y), dry = varying(lk.y), dark = varying(lk.z);
  mat.colorNode = mix(GREEN, vec3(1.25, 1.02, 0.5), smoothstep(0.55, 1, dry).mul(0.8)).mul(mix(0.06, 0.24, tip)).mul(mix(0.8, 1.25, fract(dry.mul(7)))).mul(float(1).sub(dark.mul(0.45)));
  const mesh = new THREE.Mesh(geo, mat); mesh.frustumCulled = false; mesh.userData.total = n;
  return mesh;
}
