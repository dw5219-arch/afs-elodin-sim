// Web Worker that runs Python (Pyodide) with afs_core and webapi.py, so the page never freezes while
// pandas / numpy / scipy work. Messages: {id, op: "call", name, args} -> {id, json, bufs} or {id, error}.
const PYODIDE = "https://cdn.jsdelivr.net/pyodide/v314.0.8/full/";
const PY_DIR = new URL("../py/", import.meta.url).href;

let py = null;
let callFn = null;
let scipyLoaded = false;

function status(text) {
  self.postMessage({ status: text });
}

async function boot() {
  status("Loading Python…");
  const { loadPyodide } = await import(PYODIDE + "pyodide.mjs");
  py = await loadPyodide({ indexURL: PYODIDE });
  status("Loading numpy and pandas…");
  await py.loadPackage(["numpy", "pandas"]);
  status("Loading the viewer's Python code…");
  const man = await (await fetch(PY_DIR + "manifest.json", { cache: "no-store" })).json();
  py.FS.mkdirTree("/app/afs_core");
  py.FS.mkdirTree("/data");
  await Promise.all(man.files.map(async (f) => {
    const txt = await (await fetch(PY_DIR + f, { cache: "no-store" })).text();
    py.FS.writeFile("/app/" + f, txt);
  }));
  py.runPython("import sys; sys.path.insert(0, '/app')");
  // scipy is only needed by the roll fit; the import is deferred until then
  py.runPython("import webapi");
  callFn = py.globals.get("webapi").call;
  self.postMessage({ ready: true, version: man.version });
}

const ready = boot().catch((e) => {
  self.postMessage({ fatal: String(e && e.stack || e) });
  throw e;
});

async function ensureScipy() {
  if (!scipyLoaded) {
    status("Loading scipy (first roll fit only)…");
    await py.loadPackage(["scipy"]);
    scipyLoaded = true;
    status("");
  }
}

self.onmessage = async (ev) => {
  const m = ev.data;
  try {
    await ready;
    if (m.op === "file") {
      py.FS.writeFile(m.path, new Uint8Array(m.data));
      self.postMessage({ id: m.id, json: "true", bufs: [] });
      return;
    }
    if (m.op === "readfile") {
      const data = py.FS.readFile(m.path);
      self.postMessage({ id: m.id, json: "true", bufs: [data.buffer] }, [data.buffer]);
      return;
    }
    if (m.needs === "scipy") await ensureScipy();
    const res = callFn(m.name, JSON.stringify(m.args || {}));
    const json = res.get(0);
    const pyBufs = res.get(1);
    const bufs = [];
    for (let i = 0; i < pyBufs.length; i++) {
      const b = pyBufs.get(i);
      const u8 = b.toJs();          // copy of the bytes
      b.destroy();
      bufs.push(u8.buffer.byteLength === u8.byteLength ? u8.buffer : u8.slice().buffer);
    }
    pyBufs.destroy();
    res.destroy();
    self.postMessage({ id: m.id, json, bufs }, bufs);
  } catch (e) {
    self.postMessage({ id: m.id, error: String(e && e.message || e) });
  }
};
