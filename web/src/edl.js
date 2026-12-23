// Eye-dome lighting (Boucheny, 2009): darkens each pixel by how far its neighbours stand in front of it.
// Gives relief to a point cloud that has neither normals nor lights. Perspective cameras only.
import * as THREE from 'three/webgpu';
import { Fn, exp, float, log2, max, pass, perspectiveDepthToViewZ, screenSize, step, uniform, uv, vec2, vec4 } from 'three/tsl';

export function createEDL(renderer, scene, camera) {
  const pipeline = new THREE.RenderPipeline(renderer);
  const scenePass = pass(scene, camera, { samples: 0 });
  const U = { strength: uniform(3), radius: uniform(1.2), near: uniform(camera.near), far: uniform(camera.far) };
  const color = scenePass.getTextureNode(), depth = scenePass.getTextureNode('depth');
  const logZ = (p) => log2(max(perspectiveDepthToViewZ(depth.sample(p).r, U.near, U.far).negate(), 1e-3));
  pipeline.outputNode = Fn(() => {
    const p = uv(), px = vec2(1).div(screenSize).mul(U.radius).toVar();
    const d = logZ(p).toVar();
    let sum = float(0);
    for (const [x, y] of [[1, 0], [-1, 0], [0, 1], [0, -1], [2, 2], [-2, 2], [2, -2], [-2, -2]]) {
      sum = sum.add(d.sub(logZ(p.add(vec2(x, y).mul(px)))).clamp(0, 0.05));
    }
    const sky = step(0.99999, depth.sample(p).r);
    const shade = exp(sum.mul(U.strength).negate()).max(0.2).add(sky).min(1);
    return vec4(color.sample(p).rgb.mul(shade), 1);
  })();
  return {
    U,
    render(cam) { U.radius.value = 0.8 * renderer.getPixelRatio(); scenePass.camera = cam; U.near.value = cam.near; U.far.value = cam.far; pipeline.render(); },
  };
}
