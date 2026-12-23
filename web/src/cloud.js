// Point clouds as instanced sprites (WebGPU points are 1 px). Each chunk is stored in random order, so
// drawing a prefix is a uniform subsample: the level of detail is just the instance count.
import * as THREE from 'three/webgpu';
import { Fn, abs, clamp, cos, float, floor, fract, instanceIndex, instancedBufferAttribute, mix, mod, positionView, select, sin, step, uniform, uv, vec2, vec3, smoothstep, Discard, length } from 'three/tsl';

export const MODES = { natural: 0, height: 1, intensity: 2, tree: 3, light: 4 };
const ramp = Fn(([t]) => {                          // perceptual ramp close to viridis
  const c0 = vec3(0.267, 0.005, 0.329), c1 = vec3(0.229, 0.322, 0.546), c2 = vec3(0.128, 0.567, 0.551), c3 = vec3(0.369, 0.789, 0.383), c4 = vec3(0.993, 0.906, 0.144);
  const x = clamp(t, 0, 1).mul(4);
  return mix(mix(mix(mix(c0, c1, clamp(x, 0, 1)), c2, clamp(x.sub(1), 0, 1)), c3, clamp(x.sub(2), 0, 1)), c4, clamp(x.sub(3), 0, 1));
});

export function createCloud(meta, buffer, { tint = null, worldSize = 0.02, groundAt = null, treeValues = null } = {}) {
  // Each point: position, then one byte with reflectance and shade (4 bits each) and one with the tree.
  const all = new Uint16Array(buffer), group = new THREE.Group();
  const U = { mode: uniform(0), size: uniform(worldSize), px: uniform(1000), ortho: uniform(0), selected: uniform(0), min: uniform(1.3) };
  const lo = vec3(...meta.min), span = float(meta.scale * 65535);
  const frustum = new THREE.Frustum(), M = new THREE.Matrix4(), closest = new THREE.Vector3();

  const chunks = meta.chunks.map((c) => {
    const attr = new THREE.InstancedBufferAttribute(all.subarray(c.start * 4, (c.start + c.count) * 4), 4, true);
    const p = instancedBufferAttribute(attr), packed = floor(p.w.mul(65535).add(0.5));
    const byte = mod(packed, 256), a = floor(byte.div(16)).div(15), shade = mod(byte, 16).div(15), id = floor(packed.div(256));
    const world = p.xyz.mul(span).add(lo);
    const mid = new THREE.Vector3((c.min[0] + c.max[0]) / 2, 0, (c.min[2] + c.max[2]) / 2);
    const g = uniform(groundAt ? groundAt(mid.x, mid.z) : c.min[1]);
    const h = world.y.sub(g);

    const grow = uniform(1);                          // fewer points drawn, larger points
    const mat = new THREE.PointsNodeMaterial({ sizeAttenuation: false });
    mat.positionNode = world;
    const dist = positionView.z.negate().max(0.05);
    mat.sizeNode = clamp(select(U.ortho.greaterThan(0.5), U.size.mul(grow).mul(U.px), U.size.mul(grow).mul(mix(1, 1.6, smoothstep(3, 8, dist))).mul(U.px).div(dist)), U.min, 26);
    mat.colorNode = Fn(() => {
      // A leaf-shaped mark at a random angle instead of a disc.
      const turn = fract(float(instanceIndex).mul(0.61803)).mul(6.2832), q = uv().sub(0.5), cs = cos(turn), sn = sin(turn);
      const e = vec2(q.x.mul(cs).sub(q.y.mul(sn)), q.x.mul(sn).add(q.y.mul(cs)).mul(1.65));
      Discard(length(e).greaterThan(0.5));
      if (tint) return vec3(...tint).mul(a.mul(0.2).add(0.8)).mul(clamp(h.div(3), 0, 1).mul(0.5).add(0.6));
      const soil = mix(vec3(0.30, 0.22, 0.13), vec3(0.52, 0.41, 0.26), a);
      const leaf = mix(mix(vec3(0.16, 0.10, 0.06), vec3(0.17, 0.27, 0.07), smoothstep(0.1, 0.45, a)), vec3(0.52, 0.56, 0.20), smoothstep(0.45, 1, a).mul(0.8).add(clamp(h.div(3), 0, 1).mul(0.12)));
      const natural = mix(soil, leaf, smoothstep(0.15, 0.5, h));
      const hue = fract(id.mul(0.61803));
      const byTree = clamp(abs(fract(vec3(hue).add(vec3(0, 2 / 3, 1 / 3))).mul(6).sub(3)).sub(1), 0, 1).mul(0.65).add(0.3);
      const other = vec3(0.42).mul(a.mul(0.6).add(0.5));
      const isTree = step(0.5, id);
      const light = treeValues ? ramp(treeValues.element(id.toInt())) : vec3(0.5);
      let c = select(U.mode.lessThan(0.5), natural, select(U.mode.lessThan(1.5), ramp(h.div(3.2)),
        select(U.mode.lessThan(2.5), ramp(a), mix(other, select(U.mode.lessThan(3.5), byTree, light), isTree))));
      c = c.mul(mix(select(U.mode.lessThan(0.5), 0.34, 0.62), select(U.mode.lessThan(0.5), 1.45, 1.1), shade));
      const on = abs(id.sub(U.selected)).lessThan(0.5);
      c = select(U.selected.greaterThan(0.5), select(on, mix(c, vec3(1, 0.62, 0.2), 0.45).mul(1.25), c.mul(0.55)), c);
      return c;
    })();
    const s = new THREE.Sprite(mat);
    s.frustumCulled = false;
    s.count = c.count;
    group.add(s);
    return { s, grow, n: c.count, box: new THREE.Box3(new THREE.Vector3(...c.min), new THREE.Vector3(...c.max)) };
  });

  return {
    group, U, total: meta.points, drawn: 0,
    /** budget: maximum number of points drawn in this frame; Infinity draws them all. */
    update(camera, halfHeight, budget) {
      const persp = camera.isPerspectiveCamera;
      U.ortho.value = persp ? 0 : 1;
      U.px.value = persp ? halfHeight / Math.tan(THREE.MathUtils.degToRad(camera.fov / 2)) : (halfHeight * 2 * camera.zoom) / (camera.top - camera.bottom);
      M.multiplyMatrices(camera.projectionMatrix, camera.matrixWorldInverse);
      frustum.setFromProjectionMatrix(M, camera.coordinateSystem);
      let want = 0;
      for (const c of chunks) {
        c.s.visible = frustum.intersectsBox(c.box);
        if (!c.s.visible) { c.w = 0; continue; }
        const d = persp ? Math.max(1.5, c.box.clampPoint(camera.position, closest).distanceTo(camera.position)) : 60 / camera.zoom;
        c.w = c.n * Math.min(1, (budget === Infinity ? 1e9 : 9 / d) ** 1.3); want += c.w;
      }
      const f = Math.min(1, budget / Math.max(1, want));
      this.drawn = 0;
      for (const c of chunks) if (c.s.visible) { c.s.count = Math.max(500, Math.min(c.n, Math.floor(c.w * f))); c.grow.value = Math.min(2.2, Math.sqrt(c.n / c.s.count)); this.drawn += c.s.count; }
    },
  };
}
