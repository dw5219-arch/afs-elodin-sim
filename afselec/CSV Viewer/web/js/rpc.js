// Promise-based calls into the Python worker. py("name", {args}) resolves to the result of
// webapi.name(**args), with arrays decoded to typed arrays and {"$f": "nan"} back to NaN.
const worker = new Worker(new URL("./py-worker.js", import.meta.url), { type: "module" });
let nextId = 1;
const pending = new Map();
const statusListeners = [];
let readyResolve, readyReject;
export const ready = new Promise((res, rej) => { readyResolve = res; readyReject = rej; });

const CTORS = { f64: Float64Array, f32: Float32Array, u32: Uint32Array, i32: Int32Array, u8: Uint8Array };

function decode(v, bufs) {
  if (Array.isArray(v)) return v.map((x) => decode(x, bufs));
  if (v && typeof v === "object") {
    if ("$a" in v) {
      const arr = new CTORS[v.dt](bufs[v.$a]);
      if (v.shape) arr.shape = v.shape;
      return arr;
    }
    if ("$f" in v) return v.$f === "nan" ? NaN : v.$f === "inf" ? Infinity : -Infinity;
    const out = {};
    for (const k in v) out[k] = decode(v[k], bufs);
    return out;
  }
  return v;
}

worker.onmessage = (ev) => {
  const m = ev.data;
  if (m.status !== undefined) { for (const f of statusListeners) f(m.status); return; }
  if (m.ready) { readyResolve(m.version); return; }
  if (m.fatal) { readyReject(new Error(m.fatal)); return; }
  const p = pending.get(m.id);
  if (!p) return;
  pending.delete(m.id);
  if (m.error) { p.reject(new Error(m.error)); return; }
  let res;
  try { res = JSON.parse(m.json); } catch (e) { p.reject(e); return; }
  if (res && typeof res === "object" && "$error" in res) {
    const err = new Error(res.$error);
    err.trace = res.trace;
    console.warn(res.trace);
    p.reject(err);
    return;
  }
  p.resolve(p.raw ? m.bufs : decode(res, m.bufs));
};

function send(msg, transfer = [], raw = false) {
  return new Promise((resolve, reject) => {
    const id = nextId++;
    pending.set(id, { resolve, reject, raw });
    worker.postMessage({ ...msg, id }, transfer);
  });
}

export function py(name, args = {}, opts = {}) {
  return send({ op: "call", name, args, needs: opts.needs });
}

export function writeFile(path, arrayBuffer) {
  return send({ op: "file", path, data: arrayBuffer }, [arrayBuffer]);
}

export function onStatus(fn) { statusListeners.push(fn); }
