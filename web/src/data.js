// Loading of the files written by python -m apple3d.site.export_web.
const url = (p) => `${import.meta.env.BASE_URL}data/${p}`;
const missing = (file, status) => Object.assign(new Error(`data/${file}: ${status}`), { file });
export const json = async (p) => {
  const r = await fetch(url(p));
  if (!r.ok) throw missing(p, r.status);
  return r.json();
};
export const binary = async (p, onProgress) => {
  const r = await fetch(url(p));
  if (!r.ok) throw missing(p, r.status);
  const total = Number(r.headers.get('content-length')) || 0;
  if (!onProgress || !total || !r.body) return r.arrayBuffer();
  const out = new Uint8Array(total), reader = r.body.getReader();
  let n = 0;
  for (;;) {
    const { done, value } = await reader.read();
    if (done) return out.buffer;
    if (n + value.length > total) return new Response(new Blob([out.subarray(0, n), value, ...(await rest(reader))])).arrayBuffer();
    out.set(value, n); n += value.length; onProgress(n / total);
  }
};
async function rest(reader) { const a = []; for (;;) { const { done, value } = await reader.read(); if (done) return a; a.push(value); } }
export const dataUrl = url;
