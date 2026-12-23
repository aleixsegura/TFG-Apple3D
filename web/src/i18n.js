// Texts of the viewer. English unless the visitor picks another language (menu, or ?lang=es / ?lang=ca).
const T = {
  en: {
    locale: 'en-GB', place: 'Gimenells, 14 November 2024', canvas: '3D view of the apple tree row', language: 'Language',
    view: 'View', plan: 'Plan', color: 'Colour', layers: 'Layers', light: 'Sunlight',
    natural: 'Natural', height: 'Height', intensity: 'Intensity', tree: 'Tree', sunlit: 'Sunlit area', low: 'low', high: 'high', lit: 'lit',
    cloud: 'Corrected cloud', thesis: 'Thesis formula (2025)', reference: 'Viametris positions', skeleton: 'Tree skeletons', detail: 'Detailed ground',
    compare: (d) => `The thesis formula mirrored the row. Viametris is ${d} m away along the row; the cause is still unknown.`,
    day: 'Day', hour: 'Time', sun: (e, sum, lo, hi) => `UTC. Sun at ${e}°. The row receives ${sum} MJ of direct light that day, ${lo} to ${hi} per tree. Clear sky, opaque canopy.`,
    measure: 'Measure a distance', zin: 'Zoom in', zout: 'Zoom out', north: 'Face north', fit: 'Frame the row',
    first: 'Click the first point', second: 'Click the second point', distance: (d, h) => `${d} m, height difference ${h} m`,
    treeN: (n) => `Tree ${n}`, prev: 'Previous tree', next: 'Next tree', close: 'Close', diff: 'Diff.', canopy: 'Canopy volume', direct: (d) => `Direct light, ${d}`, position: 'UTM 31N',
    AmpleMax: 'Maximum width', Ample95: 'Width p95', AltMax: 'Maximum height', Alt95: 'Height p95', S_CHULL: 'Convex hull', S_AmpleMax: 'Maximum section', S_Ample90: 'Section p95', S_reticula005: 'Occupied section',
    stats: (n, t) => `${n} points, ${t} trees`, credits: 'Imagery and terrain © ICGC, CC BY 4.0.',
    loading: 'Loading the row', failed: 'The viewer could not open.', missing: (f) => `data/${f} is missing. Run python -m apple3d.site.export_web.`,
  },
  es: {
    locale: 'es-ES', place: 'Gimenells, 14 de noviembre de 2024', canvas: 'Vista 3D de la hilera de manzanos', language: 'Idioma',
    view: 'Vista', plan: 'Plano', color: 'Color', layers: 'Capas', light: 'Luz solar',
    natural: 'Natural', height: 'Altura', intensity: 'Intensidad', tree: 'Árbol', sunlit: 'Superficie iluminada', low: 'baja', high: 'alta', lit: 'iluminados',
    cloud: 'Nube corregida', thesis: 'Fórmula del TFG (2025)', reference: 'Posiciones de Viametris', skeleton: 'Esqueleto de los árboles', detail: 'Suelo con detalle',
    compare: (d) => `La fórmula del TFG reflejaba la hilera. Viametris queda a ${d} m a lo largo de ella; aún no se sabe por qué.`,
    day: 'Día', hour: 'Hora', sun: (e, sum, lo, hi) => `UTC. Sol a ${e}°. La hilera recibe ${sum} MJ de luz directa ese día, de ${lo} a ${hi} por árbol. Cielo despejado y copa opaca.`,
    measure: 'Medir una distancia', zin: 'Acercar', zout: 'Alejar', north: 'Orientar al norte', fit: 'Encuadrar la hilera',
    first: 'Marca el primer punto', second: 'Marca el segundo punto', distance: (d, h) => `${d} m, desnivel ${h} m`,
    treeN: (n) => `Árbol ${n}`, prev: 'Árbol anterior', next: 'Árbol siguiente', close: 'Cerrar', diff: 'Dif.', canopy: 'Volumen de copa', direct: (d) => `Luz directa, ${d}`, position: 'UTM 31N',
    AmpleMax: 'Anchura máxima', Ample95: 'Anchura p95', AltMax: 'Altura máxima', Alt95: 'Altura p95', S_CHULL: 'Envolvente convexa', S_AmpleMax: 'Sección máxima', S_Ample90: 'Sección p95', S_reticula005: 'Sección ocupada',
    stats: (n, t) => `${n} puntos, ${t} árboles`, credits: 'Ortofoto y terreno © ICGC, CC BY 4.0.',
    loading: 'Cargando la hilera', failed: 'No se ha podido abrir el visor.', missing: (f) => `Falta data/${f}. Ejecuta python -m apple3d.site.export_web.`,
  },
  ca: {
    locale: 'ca-ES', place: 'Gimenells, 14 de novembre de 2024', canvas: 'Vista 3D de la filera de pomeres', language: 'Idioma',
    view: 'Vista', plan: 'Plànol', color: 'Color', layers: 'Capes', light: 'Llum solar',
    natural: 'Natural', height: 'Alçada', intensity: 'Intensitat', tree: 'Arbre', sunlit: 'Superfície il·luminada', low: 'baixa', high: 'alta', lit: 'il·luminats',
    cloud: 'Núvol corregit', thesis: 'Fórmula del TFG (2025)', reference: 'Posicions de Viametris', skeleton: 'Esquelet dels arbres', detail: 'Sòl amb detall',
    compare: (d) => `La fórmula del TFG reflectia la filera. Viametris queda a ${d} m al llarg de la filera; encara no se sap per què.`,
    day: 'Dia', hour: 'Hora', sun: (e, sum, lo, hi) => `UTC. Sol a ${e}°. La filera rep ${sum} MJ de llum directa aquest dia, de ${lo} a ${hi} per arbre. Cel serè i capçada opaca.`,
    measure: 'Mesurar una distància', zin: 'Apropar', zout: 'Allunyar', north: 'Orientar al nord', fit: 'Enquadrar la filera',
    first: 'Marca el primer punt', second: 'Marca el segon punt', distance: (d, h) => `${d} m, desnivell ${h} m`,
    treeN: (n) => `Arbre ${n}`, prev: 'Arbre anterior', next: 'Arbre següent', close: 'Tancar', diff: 'Dif.', canopy: 'Volum de capçada', direct: (d) => `Llum directa, ${d}`, position: 'UTM 31N',
    AmpleMax: 'Amplada màxima', Ample95: 'Amplada p95', AltMax: 'Alçada màxima', Alt95: 'Alçada p95', S_CHULL: 'Envolupant convexa', S_AmpleMax: 'Secció màxima', S_Ample90: 'Secció p95', S_reticula005: 'Secció ocupada',
    stats: (n, t) => `${n} punts, ${t} arbres`, credits: 'Ortofoto i terreny © ICGC, CC BY 4.0.',
    loading: 'Carregant la filera', failed: "No s'ha pogut obrir el visor.", missing: (f) => `Falta data/${f}. Executa python -m apple3d.site.export_web.`,
  },
};

const stored = () => { try { return localStorage.getItem('lang'); } catch { return null; } };
const asked = new URLSearchParams(location.search).get('lang');
let lang = [asked, stored()].find((l) => l in T) || 'en';
const listeners = new Set();

export const t = (key, ...args) => { const v = T[lang][key]; return typeof v === 'function' ? v(...args) : v; };
export const nf = (d = 0) => new Intl.NumberFormat(T[lang].locale, { minimumFractionDigits: d, maximumFractionDigits: d });
/** 'MM-DD' as a short date in the current language. */
export const day = (md) => new Intl.DateTimeFormat(T[lang].locale, { day: 'numeric', month: 'short', timeZone: 'UTC' }).format(new Date(`2024-${md}T00:00Z`));
export const onLanguage = (f) => { listeners.add(f); };

/** data-t: text; data-l: accessible name and tooltip. */
function apply() {
  document.documentElement.lang = lang;
  for (const e of document.querySelectorAll('[data-t]')) e.textContent = t(e.dataset.t);
  for (const e of document.querySelectorAll('[data-l]')) { e.setAttribute('aria-label', t(e.dataset.l)); if (e.matches('button')) e.title = t(e.dataset.l); }
}
export function initLanguage(select) {
  select.value = lang;
  select.addEventListener('change', () => {
    lang = select.value;
    try { localStorage.setItem('lang', lang); } catch { /* private mode: the choice lasts for this visit */ }
    const u = new URL(location.href);
    if (u.searchParams.has('lang')) { u.searchParams.delete('lang'); history.replaceState(null, '', u); }
    apply(); listeners.forEach((f) => f());
  });
  apply();
}
