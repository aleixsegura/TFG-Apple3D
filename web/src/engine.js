// Motor de render: WebGPURenderer (WebGL 2 de respaldo automático) y resolución adaptativa.
//
// Se mide el coste real de cada fotograma: tiempo de GPU (consultas de marca de tiempo) y de CPU del render.
// No se usa el ritmo de pantalla, porque el navegador puede limitarlo (ahorro de batería, pestaña oculta)
// sin que falte potencia. Presupuesto: 16,7 ms (60 fps). Coste ~ DPR², con histéresis para no oscilar.
import * as THREE from 'three/webgpu';

export function crearMotor(canvas, { forzarWebGL = false } = {}) {
  const renderer = new THREE.WebGPURenderer({ canvas, antialias: true, forceWebGL: forzarWebGL, trackTimestamp: true });
  renderer.toneMapping = THREE.NeutralToneMapping;
  renderer.shadowMap.enabled = false;
  renderer.shadowMap.type = THREE.PCFShadowMap;

  const nativo = window.devicePixelRatio || 1, movil = matchMedia('(pointer: coarse)').matches;
  const calidad = { quieta: movil ? Math.min(nativo, 2) : 2, max: movil ? Math.min(nativo, 2) : Math.min(Math.max(nativo, 1.5), 2), min: 0.75, dpr: 0, gpu: 0, cpu: 0, t: 0, n: 0, pidiendo: false };
  calidad.dpr = calidad.max;
  const alCambiar = new Set();                      // avisos: la resolución cambió (para la interfaz)
  const alSaturar = new Set();                      // avisos: con la resolución al mínimo sigue sin llegar

  const motor = {
    renderer, calidad,
    get backend() { return renderer.backend && renderer.backend.isWebGPUBackend ? 'WebGPU' : 'WebGL 2'; },
    alCambiar: (f) => alCambiar.add(f),
    alSaturar: (f) => alSaturar.add(f),
    /** Con `quieta`, resolución máxima para la imagen fija que queda al parar. */
    resize(camaras, quieta = false) {
      const w = canvas.clientWidth, h = canvas.clientHeight, dpr = quieta ? calidad.quieta : calidad.dpr;
      if (renderer.getPixelRatio() !== dpr) renderer.setPixelRatio(dpr);
      renderer.setSize(w, h, false);
      camaras?.ajustarAspecto(w, h);
    },
    /** Llamar tras cada render seguido (no tras un render aislado bajo demanda). */
    medir(msCPU, msIntervalo) {
      calidad.cpu = calidad.cpu * 0.9 + msCPU * 0.1;
      calidad.t += msIntervalo; calidad.n++;
      if (!calidad.pidiendo && calidad.n >= 10 && renderer.backend.trackTimestamp) {
        calidad.pidiendo = true;
        const n = calidad.n; calidad.n = 0;
        renderer.resolveTimestampsAsync('render').then((ms) => {
          if (ms > 0) calidad.gpu = calidad.gpu ? calidad.gpu * 0.6 + (ms / n) * 0.4 : ms / n;
          calidad.pidiendo = false;
        }).catch(() => { calidad.pidiendo = false; });
      }
      const coste = Math.max(calidad.gpu, calidad.cpu);
      const sinTiempos = !renderer.backend.trackTimestamp;
      const caro = sinTiempos ? msIntervalo > 40 : coste > 13;
      let nuevo = calidad.dpr;
      if (calidad.t > 1500 && caro && calidad.dpr > calidad.min) nuevo = Math.max(calidad.min, calidad.dpr - 0.25);
      else if (calidad.t > 4000 && !sinTiempos && calidad.dpr < calidad.max) {
        const sig = Math.min(calidad.max, calidad.dpr + 0.25);
        if (calidad.gpu * (sig / calidad.dpr) ** 2 < 10 && calidad.cpu < 10) nuevo = sig;
      }
      if (nuevo !== calidad.dpr) { calidad.dpr = nuevo; calidad.t = 0; alCambiar.forEach((f) => f()); }
      else if (caro && calidad.dpr <= calidad.min && calidad.t > 3000) { calidad.t = 0; alSaturar.forEach((f) => f()); }
    },
  };
  return motor;
}
