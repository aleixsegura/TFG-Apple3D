// Cámaras y modos de vista: 3D (órbita), plano 2D (ortográfica, norte arriba) y vehículo de escaneo.
// También las operaciones de los controles de mapa: zoom, norte, encuadre y escala (metros por píxel).
import * as THREE from 'three/webgpu';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { MapControls } from 'three/examples/jsm/controls/MapControls.js';

export function crearCamaras(canvas) {
  const cam3d = new THREE.PerspectiveCamera(45, 1, 0.1, 3000);
  // Plano: el "arriba" de la pantalla es el norte (-z). Se fija ANTES de crear los controles: MapControls
  // guarda la orientación al construirse, y cambiarla después hacía que al arrastrar la cámara acabara
  // mirando al horizonte (todo azul).
  const cam2d = new THREE.OrthographicCamera(-1, 1, 1, -1, 1, 4000);
  cam2d.up.set(0, 0, -1);
  cam2d.position.set(0, 1500, 0);
  cam2d.lookAt(0, 0, 0);
  const camCab = new THREE.PerspectiveCamera(68, 1, 0.05, 3000);

  const orbit = new OrbitControls(cam3d, canvas);
  Object.assign(orbit, { enableDamping: true, dampingFactor: 0.08, maxPolarAngle: Math.PI * 0.49, minDistance: 0.8, maxDistance: 900,
    zoomToCursor: true });
  const mapa = new MapControls(cam2d, canvas);
  Object.assign(mapa, { enableRotate: false, enableDamping: true, dampingFactor: 0.12, screenSpacePanning: true,
    minZoom: 0.25, maxZoom: 60, zoomToCursor: true, enabled: false });

  const ojo = new THREE.Object3D(); ojo.position.set(0, 1.7, 0); ojo.rotation.order = 'YXZ';
  ojo.add(camCab);

  const anim = { activa: null };                   // animación de cámara en curso (zoom, norte, encuadre)
  const C = {
    cam3d, cam2d, camCab, orbit, mapa, ojo, modo: '3d', camera: cam3d, encuadre: null, alto: () => 0,
    ajustarAspecto(w, h) {
      for (const c of [cam3d, camCab]) { c.aspect = w / h; c.updateProjectionMatrix(); }
      const half = (cam2d.top - cam2d.bottom) / 2 || 1;
      Object.assign(cam2d, { left: -half * (w / h), right: half * (w / h) }); cam2d.updateProjectionMatrix();
    },
    setModo(m) {
      C.modo = m;
      orbit.enabled = m === '3d';
      mapa.enabled = m === '2d';
      C.camera = m === '2d' ? cam2d : m === 'cabina' ? camCab : cam3d;
      if (m === '2d') {
        const t = orbit.target;
        mapa.target.set(t.x, 0, t.z);
        cam2d.position.set(t.x, 1500, t.z);
        cam2d.lookAt(mapa.target);
        mapa.update();
      }
      if (m === 'cabina') ojo.rotation.set(-0.12, 0, 0);
    },
    /** Encuadra la caja {cx, cz, w, l} de la finca. */
    encuadrar(caja = C.encuadre, animar = true) {
      if (!caja) return;
      const { cx, cz, w, l } = caja;
      if (C.modo === '2d') {
        const a = canvas.clientWidth / canvas.clientHeight;
        const half = Math.max(l / 2, w / 2 / a) * 1.08;
        Object.assign(cam2d, { top: half, bottom: -half, left: -half * a, right: half * a });
        mover2d(cx, cz, 1, animar);
        return;
      }
      if (C.modo === 'cabina') C.setModo('3d');
      // en pantallas verticales hace falta alejarse más para que quepa a lo ancho
      const asp = canvas.clientWidth / canvas.clientHeight;
      const cy = C.alto(cx, cz), e = Math.max(w, l) * Math.max(1, 1.25 / asp);
      mover3d(new THREE.Vector3(cx, cy, cz), new THREE.Vector3(cx - e * 0.55, cy + e * 0.7, cz + e * 0.8), animar);
    },
    mirarA(objetivo, posicion, animar = true) { mover3d(objetivo, posicion, animar); },
    /** f < 1 acerca, f > 1 aleja. */
    zoom(f) {
      if (C.modo === '2d') { mover2d(mapa.target.x, mapa.target.z, cam2d.zoom / f, true); return; }
      if (C.modo === 'cabina') {                     // en cabina, el zoom estrecha o abre el campo de visión
        camCab.fov = THREE.MathUtils.clamp(camCab.fov * Math.sqrt(f), 24, 85); camCab.updateProjectionMatrix(); return;
      }
      const t = orbit.target, d = cam3d.position.clone().sub(t);
      const n = THREE.MathUtils.clamp(d.length() * f, orbit.minDistance, orbit.maxDistance);
      mover3d(t.clone(), t.clone().add(d.setLength(n)), true);
    },
    /** Rumbo de la vista (radianes, 0 = mirando al norte, positivo hacia el este). */
    rumbo() {
      if (C.modo === '2d') return 0;
      const v = new THREE.Vector3();
      C.camera.getWorldDirection(v);
      return Math.atan2(v.x, -v.z);
    },
    /** Gira la vista 3D para mirar al norte sin cambiar distancia ni altura. */
    norte() {
      if (C.modo !== '3d') return;
      const t = orbit.target, d = cam3d.position.clone().sub(t);
      const hz = Math.hypot(d.x, d.z);
      mover3d(t.clone(), new THREE.Vector3(t.x, t.y + d.y, t.z + hz), true);
    },
    /** Metros por píxel CSS en el centro de la pantalla (para la barra de escala). */
    metrosPorPixel() {
      const h = canvas.clientHeight || 1;
      if (C.modo === '2d') return (cam2d.top - cam2d.bottom) / cam2d.zoom / h;
      const cam = C.camera, d = C.modo === '3d' ? cam.position.distanceTo(orbit.target) : 30;
      return (2 * d * Math.tan(THREE.MathUtils.degToRad(cam.fov / 2))) / h;
    },
    /** Avanza animaciones y amortiguación. Devuelve true si la cámara se ha movido. */
    actualizar(dt) {
      let movida = false;
      if (anim.activa) movida = anim.activa(dt) || true;
      if (C.modo === '3d') movida = orbit.update() || movida;
      else if (C.modo === '2d') movida = mapa.update() || movida;
      return movida;
    },
    get animando() { return !!anim.activa; },
    cancelarAnimacion() { anim.activa = null; },
  };

  const suave = (t) => t * t * (3 - 2 * t);
  function mover3d(objetivo, posicion, animar) {
    if (!animar) { anim.activa = null; orbit.target.copy(objetivo); cam3d.position.copy(posicion); orbit.update(); return; }
    const t0 = orbit.target.clone(), p0 = cam3d.position.clone();
    let t = 0;
    anim.activa = (dt) => {
      t = Math.min(1, t + dt / 0.45);
      const k = suave(t);
      orbit.target.lerpVectors(t0, objetivo, k);
      cam3d.position.lerpVectors(p0, posicion, k);
      if (t >= 1) anim.activa = null;
      return true;
    };
  }
  function mover2d(x, z, zoom, animar) {
    zoom = THREE.MathUtils.clamp(zoom, mapa.minZoom, mapa.maxZoom);
    const x0 = mapa.target.x, z0 = mapa.target.z, zm0 = cam2d.zoom;
    const fijar = (k) => {
      const zx = x0 + (x - x0) * k, zz = z0 + (z - z0) * k;
      mapa.target.set(zx, 0, zz); cam2d.position.set(zx, 1500, zz);
      cam2d.zoom = zm0 * Math.pow(zoom / zm0, k); cam2d.updateProjectionMatrix();
    };
    if (!animar) { anim.activa = null; fijar(1); return; }
    let t = 0;
    anim.activa = (dt) => { t = Math.min(1, t + dt / 0.35); fijar(suave(t)); if (t >= 1) anim.activa = null; return true; };
  }
  // cualquier interacción del usuario corta la animación en curso
  for (const c of [orbit, mapa]) c.addEventListener('start', () => { anim.activa = null; });
  return C;
}
