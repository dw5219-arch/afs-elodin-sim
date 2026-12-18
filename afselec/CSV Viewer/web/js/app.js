// Main window of the web viewer: files, columns, stacked linked graphs, crop, A/B measure, readout.
// The numbers come from afs_core through the Python worker (py()); this file only draws.
import { py, ready, writeFile, onStatus } from "./rpc.js";
import { Plot, XLink, lowerBound, fmtNum, withAlpha, stackCanvases } from "./plot.js";
import {
  h, store, popupMenu, menuBar, dialog, alertBox, confirmBox, promptBox, textDialog, toast, download,
  pickFiles, pickColor, toolWindows, select, checkbox, closeMenus,
} from "./ui.js";
import * as dlg from "./dialogs.js";

const LINE_DASH = [null, [8, 4], [2, 3], [8, 3, 2, 3]];
const DEFAULT_PANEL_H = 220;
const SERIES_MIME = "application/x-afs-series";

export class App {
  constructor() {
    this.C = null;                 // constants from Python
    this.ds = new Map();           // id -> dataset info
    this.times = new Map();        // id -> Float64Array time
    this.cache = new Map();        // "id|col|uw" -> Float64Array values
    this.panels = [];
    this.active = null;
    this.link = new XLink();
    this.crop = null;
    this.cropHistory = [];
    this.mode = "pan";
    this.measure = false;
    this.tAB = { A: null, B: null };
    this.cursorT = null;
    this.segments = [];
    this.flight = null;
    this.events = [];
    this.current = null;           // selected file id
    this.selectedCols = new Set();
    this.dark = store.get("dark", window.matchMedia && matchMedia("(prefers-color-scheme: dark)").matches);
    this.shade = store.get("shade", true);
    this.compare = store.get("compare", true);
    this.autocrop = store.get("autocrop", false);
    this.wheelZooms = store.get("wheelZooms", false);
    this.showOverview = store.get("overview", true);
    this.alignMode = "start";
    this.listeners = { view: new Set(), files: new Set(), cursor: new Set(), ab: new Set() };
    this.nextFileNo = 0;
    this.link.listeners.push(() => this._xChanged());
  }

  get theme() { return this.C.themes[this.dark ? "dark" : "light"]; }
  emit(kind, ...a) { for (const f of this.listeners[kind]) f(...a); }
  on(kind, f) { this.listeners[kind].add(f); return () => this.listeners[kind].delete(f); }

  // ---------------------------------------------------------------------------------------
  // Start-up
  // ---------------------------------------------------------------------------------------
  async start() {
    this._buildDom();
    onStatus((s) => this.setStatus(s));
    try {
      const version = await ready;
      this.C = await py("constants");
      this.version = version;
      document.getElementById("version").textContent = "Python core " + version;
    } catch (e) {
      this.setStatus("");
      document.getElementById("empty").innerHTML = `<h2>Python failed to load</h2><pre>${String(e.message || e)}</pre>`;
      return;
    }
    document.title = this.C.app_name;
    this.applyTheme();
    this._buildMenus();
    this.setStatus("Ready. Open or drop CSV files.");
    document.getElementById("empty").classList.add("ready");
    this._bindKeys();
    this.rebuildFiles();
    this.rebuildColumns();
  }

  setStatus(text) { document.getElementById("status-msg").textContent = text || ""; }

  _buildDom() {
    this.el = {
      menubar: document.getElementById("menubar"),
      toolbar: document.getElementById("toolbar"),
      files: document.getElementById("files"),
      fileTools: document.getElementById("file-tools"),
      timePanel: document.getElementById("time-panel"),
      colFilter: document.getElementById("col-filter"),
      cols: document.getElementById("columns"),
      readout: document.getElementById("readout"),
      graphs: document.getElementById("graphs"),
      stack: document.getElementById("stack"),
      overview: document.getElementById("overview"),
      empty: document.getElementById("empty"),
      mode: document.getElementById("status-mode"),
      cursor: document.getElementById("status-cursor"),
    };
    this.el.colFilter.addEventListener("input", () => this.rebuildColumns());
    // drop files anywhere, series on the empty area / below the graphs
    const dz = document.body;
    dz.addEventListener("dragover", (e) => {
      if (e.dataTransfer.types.includes("Files") || e.dataTransfer.types.includes(SERIES_MIME)) { e.preventDefault(); }
    });
    dz.addEventListener("drop", (e) => {
      if (e.dataTransfer.files.length) { e.preventDefault(); this.openFiles([...e.dataTransfer.files]); return; }
      const keys = e.dataTransfer.getData(SERIES_MIME);
      if (keys && !e.target.closest(".panel")) { e.preventDefault(); this.addSeries(JSON.parse(keys), null); }
    });
    this.el.empty.querySelector("button").addEventListener("click", () => this.openDialog());
    // wheel over the graph list scrolls it (Ctrl+wheel zooms; swapped with View ▸ Mouse wheel zooms)
    this._buildOverview();
    window.addEventListener("beforeunload", (e) => { if (this.ds.size) { e.preventDefault(); e.returnValue = ""; } });
  }

  // ---------------------------------------------------------------------------------------
  // Theme
  // ---------------------------------------------------------------------------------------
  applyTheme() {
    const th = this.theme;
    document.documentElement.classList.toggle("dark", this.dark);
    const r = document.documentElement.style;
    r.setProperty("--bg", th.bg); r.setProperty("--fg", th.fg); r.setProperty("--fg2", th.fg2);
    r.setProperty("--border", th.border); r.setProperty("--active", th.active);
    for (const p of this.panels) { p.plot.opts.theme = th; this.restylePanel(p); }
    if (this.ov) { this.ov.opts.theme = th; this._refreshOverview(); }
    this.refreshShading();
    this.rebuildFiles();
    this.emit("view");
  }

  setDark(on) { this.dark = on; store.set("dark", on); this.applyTheme(); }

  fileColor(info) {
    if (!info) return this.theme.fg2;
    return info.color || this.theme.series[info.slot % this.theme.series.length];
  }

  // ---------------------------------------------------------------------------------------
  // Menus, toolbar, keys
  // ---------------------------------------------------------------------------------------
  _buildMenus() {
    const A = this.actions = {
      open: { label: "Open CSV…", key: "Ctrl+O", run: () => this.openDialog(), tip: "Open one or more CSV logs" },
      loadLayout: { label: "Load layout…", key: "Ctrl+L", run: () => dlg.loadLayoutDialog(this) },
      saveLayout: { label: "Save layout…", key: "Ctrl+S", run: () => dlg.saveLayout(this) },
      png: { label: "Export graphs as PNG…", key: "Ctrl+P", run: () => this.exportPng() },
      csv: { label: "Export data as CSV…", key: "Ctrl+E", run: () => dlg.exportCsvDialog(this) },
      pan: { label: "Pan", key: "P", run: () => this.setMode("pan"), checked: () => this.mode === "pan", tip: "Drag pans the view" },
      zoom: { label: "Zoom select", key: "Z", run: () => this.setMode("zoom"), checked: () => this.mode === "zoom", tip: "Drag across a graph to zoom to that span" },
      cropSel: { label: "Crop select", key: "C", run: () => this.setMode("crop"), checked: () => this.mode === "crop", tip: "Drag across a graph to crop the data to that span" },
      fit: { label: "Fit all", key: "F", run: () => this.fitAll(), tip: "Show all data" },
      fitY: { label: "Fit Y", key: "Y", run: () => this.panels.forEach((p) => p.plot.autoY()) },
      zin: { label: "Zoom in", key: "+", run: () => this.zoom(0.5) },
      zout: { label: "Zoom out", key: "-", run: () => this.zoom(2) },
      back: { label: "View back", key: "Backspace", run: () => this.link.back() },
      fwd: { label: "View forward", key: "Shift+Backspace", run: () => this.link.forward() },
      measure: { label: "Measure (A/B cursors)", key: "M", run: () => this.setMeasure(!this.measure), checked: () => this.measure, tip: "Two draggable cursors with deltas and range statistics" },
      shade: { label: "Flight-state shading", key: "S", run: () => { this.shade = !this.shade; store.set("shade", this.shade); this.refreshShading(); }, checked: () => this.shade },
      overview: { label: "Overview strip", run: () => { this.showOverview = !this.showOverview; store.set("overview", this.showOverview); this._refreshOverview(); }, checked: () => this.showOverview },
      dark: { label: "Dark theme", key: "T", run: () => this.setDark(!this.dark), checked: () => this.dark },
      wheel: { label: "Mouse wheel zooms graphs (Ctrl+wheel scrolls)", run: () => { this.wheelZooms = !this.wheelZooms; store.set("wheelZooms", this.wheelZooms); }, checked: () => this.wheelZooms },
      names: { label: "Apply AFS column names…", key: "Ctrl+Shift+N", run: () => dlg.columnNamesDialog(this), tip: "Name the columns of a CSV saved without a header row" },
      cropView: { label: "Crop to view", key: "Ctrl+K", run: () => this.cropToView(), tip: "Keep only the visible time span" },
      cropAB: { label: "Crop to A–B", key: "Ctrl+Shift+K", run: () => this.cropToAB() },
      cropFlight: { label: "Crop to flight (launch → landing)", key: "Ctrl+Shift+F", run: () => this.cropToFlight(), tip: "Keep only launch to landing" },
      autocrop: { label: "Auto-crop new files to flight", run: () => { this.autocrop = !this.autocrop; store.set("autocrop", this.autocrop); }, checked: () => this.autocrop },
      undoCrop: { label: "Undo crop", key: "Ctrl+Z", run: () => this.undoCrop() },
      resetCrop: { label: "Reset crop", key: "Ctrl+R", run: () => this.resetCrop(), tip: "Show the full flight" },
      derived: { label: "New derived signal…", key: "D", run: () => dlg.derivedDialog(this) },
      newGraph: { label: "New empty graph", key: "G", run: () => this.newPanel("") },
      autoLayout: { label: "Auto layout", run: () => this.autoLayout(null, true) },
      clearGraphs: { label: "Remove all graphs", run: () => this.clearPanels() },
      fitGraphs: { label: "Fit graphs to window", key: "Ctrl+0", run: () => this.fitGraphsToWindow() },
      defaultHeights: { label: "All graphs default height", run: () => this.panels.forEach((p) => this.setPanelHeight(p, DEFAULT_PANEL_H)) },
      taller: { label: "Active graph taller", key: "Ctrl+Shift+ArrowUp", run: () => this.active && this.setPanelHeight(this.active, this.active.height + 60) },
      shorter: { label: "Active graph shorter", key: "Ctrl+Shift+ArrowDown", run: () => this.active && this.setPanelHeight(this.active, this.active.height - 60) },
      analysis: { label: "Analyze signals…", key: "Ctrl+Shift+A", run: () => this.openTool("analysis"), tip: "Statistics, FFT / PSD, spectrogram, histogram, correlation, rolling stats, filters" },
      analysisNew: { label: "New analysis window", run: () => this.openTool("analysis", { newWindow: true }) },
      compare: { label: "Compare flights…", key: "Ctrl+Shift+C", run: () => this.openTool("compare"), tip: "Headline numbers of every open flight side by side" },
      xy: { label: "XY plot…", run: () => this.openTool("xy"), tip: "Plot one column against another (e.g. ground track)" },
      xyNew: { label: "New XY plot window", run: () => this.openTool("xy", { newWindow: true }) },
      roll: { label: "Roll / tab fit…", key: "Ctrl+Shift+R", run: () => this.openTool("roll"), tip: "Fit the fin tabs' roll response for roll_params.h" },
      view3d: { label: "3D flight view…", key: "Ctrl+3", run: () => this.openTool("3d"), tip: "Replay the flight as a 3D rocket" },
      rate: { label: "Sample rate…", key: "Ctrl+Shift+H", run: () => this.openTool("rate"), tip: "How often the log (or one column) got a new sample, at each time: rate, steady stretches, gaps" },
      reset: { label: "Reset (close all files and graphs)…", run: () => this.resetEverything(), tip: "Close every file and remove all graphs; settings are kept" },
      summary: { label: "Flight summary…", run: async () => textDialog("Flight summary", await py("flight_summary"), { filename: "flight_summary.txt" }) },
      colStats: { label: "Column statistics…", run: () => this.columnStats() },
      bring: { label: "Bring tool windows to front", key: "Ctrl+Shift+W", run: () => [...toolWindows].forEach((w) => w.raise()) },
      help: { label: "Mouse & keyboard…", key: "F1", run: () => dlg.helpDialog(this) },
      about: { label: "About this web version…", run: () => dlg.aboutDialog(this) },
    };
    const it = (k, extra = {}) => {
      const a = A[k];
      return { label: a.label, key: a.key ? a.key.replace("Arrow", "") : "", action: a.run, checked: a.checked ? a.checked() : undefined, tip: a.tip, ...extra };
    };
    menuBar(this.el.menubar, [
      { label: "File", items: () => [it("open"), "-", it("loadLayout"), it("saveLayout"), "-", it("png"), it("csv"), "-", it("reset")] },
      { label: "View", items: () => [it("pan"), it("zoom"), it("cropSel"), "-", it("fit"), it("fitY"), it("zin"), it("zout"), it("back"), it("fwd"), "-", it("measure"), it("shade"), it("overview"), it("dark"), it("wheel")] },
      { label: "Data", items: () => [it("names"), "-", it("cropView"), it("cropAB", { disabled: !this.measure }), it("cropFlight"), it("autocrop"), it("undoCrop", { disabled: !this.cropHistory.length }), it("resetCrop", { disabled: !this.crop }), "-", it("derived"), { label: "Jump to event", sub: () => this._eventsMenu() }] },
      { label: "Graphs", items: () => [it("newGraph"), it("autoLayout"), { label: "Add preset graph", sub: () => this._presetsMenu() }, it("clearGraphs"), "-", it("fitGraphs"), it("defaultHeights"), it("taller"), it("shorter")] },
      { label: "Tools", items: () => [it("analysis"), it("analysisNew"), it("compare"), it("xy"), it("xyNew"), it("roll"), it("view3d"), it("rate"), "-", it("summary"), it("colStats")] },
      { label: "Window", items: () => this._windowMenu() },
      { label: "Help", items: () => [it("help"), it("about")] },
    ]);
    const tb = this.el.toolbar;
    tb.innerHTML = "";
    const btn = (k, text) => {
      const a = A[k];
      const b = h("button", { class: "tb", title: (a.tip || a.label) + (a.key ? ` (${a.key})` : ""), onclick: () => { a.run(); this._syncToolbar(); } }, text || a.label.replace("…", ""));
      b.dataset.key = k;
      tb.appendChild(b);
      return b;
    };
    const sep = () => tb.appendChild(h("span", { class: "tb-sep" }));
    btn("open", "Open"); sep();
    btn("pan"); btn("zoom", "Zoom"); btn("cropSel", "Crop"); sep();
    btn("fit"); btn("zin", "Zoom in"); btn("zout", "Zoom out"); btn("back", "Back"); sep();
    btn("measure", "Measure"); sep();
    btn("names", "Column names"); btn("cropView"); btn("cropFlight", "Crop to flight"); btn("undoCrop"); btn("resetCrop"); sep();
    btn("analysis", "Analyze"); btn("compare", "Compare"); btn("roll", "Roll fit"); btn("view3d", "3D view"); btn("rate", "Sample rate");
    tb.appendChild(h("span", { class: "grow" }));
    btn("reset", "Reset");   // far right, away from the everyday buttons
    this._syncToolbar();
  }

  _syncToolbar() {
    for (const b of this.el.toolbar.querySelectorAll("button.tb")) {
      const a = this.actions[b.dataset.key];
      b.classList.toggle("on", !!(a.checked && a.checked()));
    }
    const m = { pan: "Pan", zoom: "Zoom select", crop: "Crop select" }[this.mode];
    this.el.mode.textContent = `${m} mode` + (this.crop ? `  ·  cropped ${this.crop[0].toFixed(3)} → ${this.crop[1].toFixed(3)} s` : "");
  }

  _bindKeys() {
    const map = new Map();
    for (const [k, a] of Object.entries(this.actions)) if (a.key) map.set(a.key.toLowerCase(), a);
    map.set("home", this.actions.fit);
    map.set("=", this.actions.zin);
    map.set("ctrl+=", this.actions.zin);
    map.set("ctrl+-", this.actions.zout);
    map.set("escape", { run: () => this.setMode("pan") });
    map.set("ctrl+arrowleft", { run: () => this.pan(-0.25) });
    map.set("ctrl+arrowright", { run: () => this.pan(0.25) });
    map.set("a", { run: () => this.placeAB("A") });
    map.set("b", { run: () => this.placeAB("B") });
    map.set("pageup", { run: () => this.el.graphs.scrollBy({ top: -this.el.graphs.clientHeight * 0.9 }) });
    map.set("pagedown", { run: () => this.el.graphs.scrollBy({ top: this.el.graphs.clientHeight * 0.9 }) });
    document.addEventListener("keydown", (e) => {
      if (e.target.closest("input, textarea, select, .modal-back") || document.querySelector(".modal-back")) return;
      let k = e.key.length === 1 ? e.key.toLowerCase() : e.key.toLowerCase();
      if (k === "+" || k === "-" || k === "=") { /* keep as is */ } else if (e.shiftKey) k = "shift+" + k;
      if (e.altKey) k = "alt+" + k;
      if (e.ctrlKey || e.metaKey) k = "ctrl+" + k;
      const a = map.get(k);
      if (a) { e.preventDefault(); a.run(); this._syncToolbar(); }
    });
  }

  _windowMenu() {
    const items = [{ label: "Bring all tool windows to front", key: "Ctrl+Shift+W", action: () => [...toolWindows].forEach((w) => w.raise()) }, "-"];
    if (!toolWindows.size) items.push({ label: "(no tool windows open)", disabled: true });
    for (const w of toolWindows) items.push({ label: w.titleEl.textContent + (w.el.classList.contains("minimized") ? "  (minimized)" : ""), action: () => w.raise() });
    if (toolWindows.size) items.push("-", { label: "Close all tool windows", action: () => [...toolWindows].forEach((w) => w.close()) });
    return items;
  }

  _eventsMenu() {
    if (!this.events.length) return [{ label: "(no events found)", disabled: true }];
    return this.events.map(([t, name]) => ({ label: `${t.toFixed(3).padStart(9)} s   ${name}`, action: () => this.centerView(t) }));
  }

  _presetsMenu() {
    const ds = this.currentDs();
    if (!ds) return [{ label: "(open a file first)", disabled: true }];
    const items = [];
    for (const [title, cols] of this.C.presets) {
      const present = cols.filter((c) => ds.columns.includes(c));
      if (present.length) items.push({ label: `${title}  (${present.join(", ")})`, action: () => this.addSeries(present.map((c) => [ds.id, c]), null, title) });
    }
    if (!items.length) items.push({ label: "(no preset matches this file)", disabled: true });
    items.push("-", { label: "All presets", action: () => { for (const [title, cols] of this.C.presets) { const p = cols.filter((c) => ds.columns.includes(c)); if (p.length) this.addSeries(p.map((c) => [ds.id, c]), null, title); } } });
    return items;
  }

  // ---------------------------------------------------------------------------------------
  // Files
  // ---------------------------------------------------------------------------------------
  async openDialog() {
    const files = await pickFiles(".csv,.txt,.log", true);
    if (files.length) this.openFiles(files);
  }

  async openFiles(files) {
    if (!this.C) return;
    const layouts = files.filter((f) => f.name.toLowerCase().endsWith(".json"));
    files = files.filter((f) => !f.name.toLowerCase().endsWith(".json"));
    const opened = [];
    for (const f of files) {
      this.setStatus(`Reading ${f.name}…`);
      try {
        const buf = await f.arrayBuffer();
        const path = `/data/${this.nextFileNo++}__${f.name}`;
        await writeFile(path, buf);
        const used = new Set([...this.ds.values()].map((d) => d.slot));
        let slot = 0;
        while (used.has(slot)) slot++;
        const info = await py("open_file", { path, slot });
        this.ds.set(info.id, info);
        opened.push(info);
        for (const w of info.warnings) toast(w, 6000);
      } catch (e) {
        alertBox("Could not open " + f.name, String(e.message || e));
      }
    }
    this.setStatus(opened.length ? `Opened ${opened.map((d) => d.name).join(", ")}` : "");
    if (opened.length) await this._filesOpened(opened);
    for (const l of layouts) await dlg.loadLayoutFile(this, l);
    return opened;
  }

  async _filesOpened(opened) {
    if (this.alignMode !== "start" && this.alignMode !== "manual") await this.setAlign(this.alignMode, true);
    this.current = opened[opened.length - 1].id;
    this.rebuildFiles();
    this.rebuildColumns();
    const hadGraphs = this.panels.some((p) => p.series.length);
    if (!hadGraphs) {
      this.autoLayout(opened[0], true);
    } else {
      // add the new files to graphs that already show the same columns of a same-format file
      for (const ds of opened) {
        for (const p of this.panels) {
          const cols = [];
          for (const s of p.series) {
            const d = this.ds.get(s.key[0]);
            if (d && d.id !== ds.id && d.signature === ds.signature && !cols.includes(s.key[1])) cols.push(s.key[1]);
          }
          for (const c of cols) if (ds.columns.includes(c)) this.panelAdd(p, [ds.id, c]);
        }
      }
    }
    await this.refreshOverviewData();
    if (this.autocrop) await this.cropToFlight(true);
    else if (!hadGraphs) this.fitAll();
    else this.refreshAll();
    for (const ds of opened) if (ds.headerless) toast(`${ds.name} has no header row: use Data ▸ Apply AFS column names to name its columns.`, 8000);
    this.emit("files");
  }

  currentDs() {
    return this.ds.get(this.current) || [...this.ds.values()][0] || null;
  }

  sameFormat(info) { return [...this.ds.values()].filter((d) => d.signature === info.signature); }

  expandCompare(keys) {
    const out = [];
    const has = (k) => out.some((o) => o[0] === k[0] && o[1] === k[1]);
    for (const [id, col] of keys) {
      const ds = this.ds.get(id);
      if (!ds) continue;
      for (const d of this.sameFormat(ds)) {
        const k = [d.id, col];
        if (d.columns.includes(col) && (d.id === id || d.visible) && !has(k)) out.push(k);
      }
    }
    return out;
  }

  seriesLabel(key) {
    const ds = this.ds.get(key[0]);
    if (!ds) return key[1];
    return this.ds.size <= 1 ? key[1] : `${ds.label} · ${key[1]}`;
  }

  async updateInfos(infos) {
    for (const i of infos) {
      const old = this.ds.get(i.id);
      if (old && (old.t0 !== i.t0 || old.offset !== i.offset || old.time_col !== i.time_col || old.time_unit !== i.time_unit || old.zero_start !== i.zero_start)) {
        this.times.delete(i.id);
      }
      if (old && JSON.stringify(old.derived) !== JSON.stringify(i.derived)) {
        for (const k of [...this.cache.keys()]) if (k.startsWith(i.id + "|")) this.cache.delete(k);
      }
      this.ds.set(i.id, i);
    }
  }

  dropCache(id) {
    this.times.delete(id);
    for (const k of [...this.cache.keys()]) if (k.startsWith(id + "|")) this.cache.delete(k);
  }

  async closeFile(id) {
    const ds = this.ds.get(id);
    if (!ds) return;
    await py("close_file", { id });
    this.ds.delete(id);
    this.dropCache(id);
    for (const p of this.panels) p.series = p.series.filter((s) => s.key[0] !== id);
    if (this.current === id) this.current = [...this.ds.keys()][0] ?? null;
    this.rebuildFiles();
    this.rebuildColumns();
    await this.refreshOverviewData();
    this.refreshAll();
    this.emit("files");
  }

  async setFileProps(id, props) {
    const info = await py("set_props", { id, ...props });
    this.ds.set(id, info);
    this.rebuildFiles();
    if ("visible" in props) await this.refreshOverviewData();
    this.refreshAll();
    this.emit("files");
  }

  async setAlign(mode, quiet = false) {
    this.alignMode = mode;
    if (mode === "manual") { this.rebuildFiles(); return; }
    const r = await py("align", { mode });
    for (const d of r.datasets) this.dropCache(d.id);
    await this.updateInfos(r.datasets);
    this.crop = null; this.cropHistory = [];
    this.rebuildFiles();
    await this.refreshOverviewData();
    this.fitAll();
    if (r.warning && !quiet) toast(r.warning, 8000);
    this.emit("files");
  }

  rebuildFiles() {
    if (!this.el || !this.C) return;
    const el = this.el.files;
    el.innerHTML = "";
    const groups = new Map();
    for (const d of this.ds.values()) { if (!groups.has(d.signature)) groups.set(d.signature, groups.size); }
    for (const d of this.ds.values()) {
      const vis = h("input", { type: "checkbox", checked: d.visible, title: "Show / hide this file", onchange: (e) => this.setFileProps(d.id, { visible: e.target.checked }) });
      const sw = h("span", { class: "swatch", style: { background: this.fileColor(d) }, title: "Change color", onclick: async (e) => { e.stopPropagation(); const c = await pickColor(this.fileColor(d)); if (c) this.setFileProps(d.id, { color: c }); } });
      const name = h("span", { class: "file-name", title: `${d.name}\n${d.n.toLocaleString()} rows, ${d.base_columns.length} columns (${d.format})${d.headerless ? "\nno header row" : ""}` }, d.label);
      name.addEventListener("dblclick", async () => { const v = await promptBox("Rename", "Display name", d.label); if (v) this.setFileProps(d.id, { label: v }); });
      const off = h("input", {
        type: "number", step: "0.001", value: +d.offset.toFixed(6), class: "file-offset", title: "Time offset (s): shifts this file in time (switches alignment to Manual)",
        onchange: async (e) => { this.alignMode = "manual"; await this.setTime(d.id, { offset: parseFloat(e.target.value) || 0 }); },
      });
      const fmt = h("span", { class: "file-fmt", title: "Files with the same column layout can be overlaid" }, `${d.format}${groups.size > 1 ? " #" + (groups.get(d.signature) + 1) : ""}`);
      const row = h("div", { class: "file-row" + (d.id === this.current ? " current" : ""), onclick: () => { this.current = d.id; this.rebuildFiles(); this.rebuildColumns(); } },
        vis, sw, name, d.headerless ? h("span", { class: "badge", title: "No header row: Data ▸ Apply AFS column names" }, "no header") : null, fmt, off);
      row.addEventListener("contextmenu", (e) => {
        e.preventDefault();
        popupMenu([
          { label: `Show only ${d.label}`, action: () => this.showOnly(d.id) },
          { label: "Change color…", action: async () => { const c = await pickColor(this.fileColor(d)); if (c) this.setFileProps(d.id, { color: c }); } },
          d.color ? { label: "Reset color", action: () => this.setFileProps(d.id, { color: null }) } : null,
          { label: "Rename…", action: async () => { const v = await promptBox("Rename", "Display name", d.label); if (v) this.setFileProps(d.id, { label: v }); } },
          d.headerless ? { label: "Apply AFS column names…", action: () => dlg.columnNamesDialog(this, d.id) } : null,
          { label: "Close file", action: () => this.closeFile(d.id) },
          "-",
          { label: "Show all", action: () => this.showAll() },
          { label: "Compare table…", action: () => this.openTool("compare") },
          { label: "Open more files…", action: () => this.openDialog() },
        ], e.clientX, e.clientY);
      });
      el.appendChild(row);
    }
    if (!this.ds.size) el.appendChild(h("div", { class: "hint" }, "No files. Open or drop CSV logs."));
    // compare / align controls
    const ft = this.el.fileTools;
    ft.innerHTML = "";
    ft.append(
      checkbox("Overlay same-format files", this.compare, (on) => this.setCompare(on), "Adding a column to a graph adds it from every visible file with the same layout"),
      h("label", { class: "row compact" }, "Align ", select(this.C.align_modes, this.alignMode, (v) => this.setAlign(v))),
    );
    this._buildTimePanel();
  }

  _buildTimePanel() {
    const el = this.el.timePanel;
    el.innerHTML = "";
    const d = this.currentDs();
    if (!d) return;
    const cols = ["", ...d.base_columns];
    el.append(
      h("div", { class: "side-sub" }, `Time axis · ${d.label}`),
      h("label", { class: "row compact" }, "Column ", select(cols.map((c) => [c, c || "(row number)"]), d.time_col || "", (v) => this.setTime(d.id, { time_col: v }))),
      h("label", { class: "row compact" }, "Unit ", select([["auto", `auto (${d.resolved_unit})`], ...this.C.time_units.map((u) => [u, u])], d.time_unit, (v) => this.setTime(d.id, { time_unit: v }))),
      checkbox("Start at zero", d.zero_start, (on) => this.setTime(d.id, { zero_start: on })),
    );
  }

  async setTime(id, props) {
    const info = await py("set_time", { id, ...props });
    this.dropCache(id);
    this.ds.set(id, info);
    this.crop = null; this.cropHistory = [];
    this.rebuildFiles();
    this.rebuildColumns();
    await this.refreshOverviewData();
    this.fitAll();
    this.emit("files");
  }

  async showOnly(id) {
    await Promise.all([...this.ds.values()].map((d) => py("set_props", { id: d.id, visible: d.id === id })));
    await this._reloadInfos();
  }

  async showAll() {
    await Promise.all([...this.ds.values()].map((d) => py("set_props", { id: d.id, visible: true })));
    await this._reloadInfos();
  }

  async _reloadInfos() {
    await this.updateInfos(await py("datasets"));
    this.rebuildFiles();
    await this.refreshOverviewData();
    this.refreshAll();
    this.emit("files");
  }

  setCompare(on) {
    this.compare = on;
    store.set("compare", on);
    if (on) for (const p of this.panels) for (const k of this.expandCompare(p.series.map((s) => s.key))) this.panelAdd(p, k);
    this.refreshAll();
  }

  // ---------------------------------------------------------------------------------------
  // Column tree
  // ---------------------------------------------------------------------------------------
  rebuildColumns() {
    const el = this.el.cols;
    el.innerHTML = "";
    const filt = this.el.colFilter.value.trim().toLowerCase();
    const many = this.ds.size > 1;
    this._colRows = [];
    for (const d of this.ds.values()) {
      if (many && d.id !== this.current && !filt) {
        const head = h("div", { class: "col-file collapsed", onclick: () => { this.current = d.id; this.rebuildFiles(); this.rebuildColumns(); } }, "▸ " + d.label);
        el.appendChild(head);
        continue;
      }
      if (many) el.appendChild(h("div", { class: "col-file" }, "▾ " + d.label));
      for (const c of d.columns) {
        if (filt && !c.toLowerCase().includes(filt)) continue;
        const derived = c in d.derived;
        const key = [d.id, c];
        const unit = d.units[c];
        const row = h("div", {
          class: "col-row" + (derived ? " derived" : "") + (c === d.time_col ? " timecol" : ""),
          draggable: "true",
          title: derived ? `${c} = ${d.derived[c]}` : c === d.time_col ? "time column" : "Double-click: new graph · drag onto a graph · right-click for more",
        }, h("span", { class: "col-name" }, c), unit ? h("span", { class: "col-unit" }, unit) : null);
        row.dataset.key = JSON.stringify(key);
        if (this.selectedCols.has(row.dataset.key)) row.classList.add("sel");
        row.addEventListener("click", (e) => this._colClick(row, e));
        row.addEventListener("dblclick", () => this.addSeries([key], null));
        row.addEventListener("dragstart", (e) => {
          if (!this.selectedCols.has(row.dataset.key)) { this._selectOnly(row); }
          e.dataTransfer.setData(SERIES_MIME, JSON.stringify(this._selectedKeys()));
          e.dataTransfer.effectAllowed = "copy";
        });
        row.addEventListener("contextmenu", (e) => {
          e.preventDefault();
          if (!this.selectedCols.has(row.dataset.key)) this._selectOnly(row);
          this._colMenu(e.clientX, e.clientY);
        });
        el.appendChild(row);
        this._colRows.push(row);
      }
    }
  }

  _selectOnly(row) {
    this.selectedCols = new Set([row.dataset.key]);
    for (const r of this._colRows) r.classList.toggle("sel", r === row);
    this._lastColRow = row;
  }

  _colClick(row, e) {
    if (e.shiftKey && this._lastColRow) {
      const a = this._colRows.indexOf(this._lastColRow), b = this._colRows.indexOf(row);
      const [i, j] = a < b ? [a, b] : [b, a];
      if (!(e.ctrlKey || e.metaKey)) this.selectedCols.clear();
      for (let k = i; k <= j; k++) this.selectedCols.add(this._colRows[k].dataset.key);
      for (const r of this._colRows) r.classList.toggle("sel", this.selectedCols.has(r.dataset.key));
    } else if (e.ctrlKey || e.metaKey) {
      const k = row.dataset.key;
      if (this.selectedCols.has(k)) this.selectedCols.delete(k); else this.selectedCols.add(k);
      row.classList.toggle("sel");
      this._lastColRow = row;
    } else this._selectOnly(row);
  }

  _selectedKeys() { return [...this.selectedCols].map((k) => JSON.parse(k)).filter((k) => this.ds.has(k[0])); }

  _colMenu(x, y) {
    const keys = this._selectedKeys();
    if (!keys.length) return;
    const ds = this.ds.get(keys[0][0]);
    const c = keys[0][1];
    const sameFile = keys.every((k) => k[0] === ds.id);
    const multiFiles = this.sameFormat(ds).length > 1;
    const ref = (col) => (/^[A-Za-z_][A-Za-z0-9_]*$/.test(col) ? col : `col("${col}")`);
    const items = [
      { label: "Add to active graph", action: () => this.addSeries(keys, this.active), disabled: !this.active },
      { label: "Plot in new graph", action: () => this.addSeries(keys, null) },
      { label: "Each in its own graph", action: () => keys.forEach((k) => this.addSeries([k], null)) },
      { label: "Analyze…", action: () => this.openTool("analysis", { keys }) },
    ];
    if (multiFiles) {
      items.push({ label: "Compare across all flights (new graph)", action: () => this.addSeries(keys, null, null, true) });
      items.push({ label: "This file only (new graph)", action: () => this.addSeries(keys, null, null, false) });
    }
    items.push("-");
    if (sameFile && keys.length > 1) items.push({ label: `Magnitude of ${keys.length} columns…`, action: () => dlg.derivedDialog(this, ds.id, "mag_" + keys.map((k) => k[1]).join("_").slice(0, 40).replace(/[^A-Za-z0-9_]/g, "_"), `mag(${keys.map((k) => ref(k[1])).join(", ")})`) });
    if (keys.length === 1) {
      const sc = c.replace(/[^A-Za-z0-9_]/g, "_");
      items.push(
        { label: "Derivative d/dt…", action: () => dlg.derivedDialog(this, ds.id, `d_${sc}`, `ddt(${ref(c)})`) },
        { label: "Smoothed…", action: () => dlg.derivedDialog(this, ds.id, `${sc}_smooth`, `smooth(${ref(c)}, 25)`) },
        { label: "Low-pass filtered…", action: () => dlg.derivedDialog(this, ds.id, `${sc}_lp`, `lowpass(${ref(c)}, 5)`) },
        { label: "Negated…", action: () => dlg.derivedDialog(this, ds.id, `neg_${sc}`, `-${ref(c)}`) },
        { label: "Use as time column", action: () => this.setTime(ds.id, { time_col: c }), disabled: !ds.base_columns.includes(c) },
      );
      if (c in ds.derived) {
        items.push("-",
          { label: "Edit derived signal…", action: () => dlg.derivedDialog(this, ds.id, c, ds.derived[c]) },
          { label: "Delete derived signal", action: () => this.deleteDerived(ds.id, c) });
      }
    }
    items.push("-", { label: "New derived signal…", action: () => dlg.derivedDialog(this, ds.id) });
    popupMenu(items, x, y);
  }

  async setDerived(ids, name, expr) {
    const infos = await py("set_derived", { ids, name, expr });
    for (const id of ids) for (const k of [...this.cache.keys()]) if (k.startsWith(`${id}|${name}|`)) this.cache.delete(k);
    await this.updateInfos(infos);
    this.rebuildColumns();
    this.refreshAll();
    this.emit("files");
  }

  async deleteDerived(id, name) {
    const ids = this.sameFormat(this.ds.get(id)).map((d) => d.id);
    const infos = await py("remove_derived", { ids, name });
    await this.updateInfos(infos);
    for (const p of this.panels) p.series = p.series.filter((s) => s.key[1] !== name || !ids.includes(s.key[0]));
    this.rebuildColumns();
    this.refreshAll();
    this.emit("files");
  }

  // ---------------------------------------------------------------------------------------
  // Series data
  // ---------------------------------------------------------------------------------------
  async getSeries(key, unwrap) {
    const [id, col] = key;
    const ds = this.ds.get(id);
    if (!ds || !ds.columns.includes(col)) return null;
    const uw = unwrap && ds.angles.includes(col);
    const ck = `${id}|${col}|${uw ? 1 : 0}`;
    let y = this.cache.get(ck);
    let t = this.times.get(id);
    if (!y || !t) {
      const r = await py("series", { id, col, unwrap: uw, with_t: !t });
      if (r.t) { t = r.t; this.times.set(id, t); }
      y = r.y;
      this.cache.set(ck, y);
    }
    return { t, y };
  }

  // slice to the crop
  cropped(t, y) {
    if (!this.crop) return { t, y };
    const i0 = lowerBound(t, this.crop[0]), i1 = lowerBound(t, this.crop[1] + 1e-12);
    return { t: t.subarray(i0, i1), y: y.subarray(i0, i1) };
  }

  valueAt(key, t, unwrap) {
    const [id, col] = key;
    const ds = this.ds.get(id);
    if (!ds || t === null || t === undefined) return NaN;
    const uw = unwrap && ds.angles.includes(col);
    const tt = this.times.get(id), y = this.cache.get(`${id}|${col}|${uw ? 1 : 0}`);
    if (!tt || !y || !tt.length) return NaN;
    if (t < tt[0] || t > tt[tt.length - 1]) return NaN;
    let i = Math.min(lowerBound(tt, t), tt.length - 1);
    if (i > 0 && Math.abs(tt[i - 1] - t) < Math.abs(tt[i] - t)) i--;
    return y[i];
  }

  // ---------------------------------------------------------------------------------------
  // Graph panels
  // ---------------------------------------------------------------------------------------
  newPanel(title = "", height = DEFAULT_PANEL_H) {
    this.el.empty.style.display = "none";
    const p = { title, series: [], unwrap: false, logY: false, height, nAxes: 1 };
    const titleEl = h("span", { class: "panel-title", title: "Double-click to rename" }, title || "(empty graph)");
    titleEl.addEventListener("dblclick", () => this.renamePanel(p));
    const b = (text, tip, fn, cls = "") => h("button", { class: "pbtn " + cls, title: tip, onclick: (e) => { e.stopPropagation(); fn(e); } }, text);
    p.unwrapBtn = b("↻ unwrap", "Unwrap angles: remove the ±180° / ±π jumps so rotations accumulate", () => { p.unwrap = !p.unwrap; this.refreshPanel(p); });
    p.logBtn = b("log", "Logarithmic Y axis", () => { p.logY = !p.logY; p.plot.axes.forEach((a) => { a.log = p.logY; a.range = null; }); this.restylePanel(p); p.plot.draw(); });
    const head = h("div", { class: "panel-head" },
      titleEl,
      b("Series ▾", "Series in this graph: visibility, color, axis, remove", (e) => this._seriesMenu(p, e), "series-btn"),
      h("span", { class: "grow" }),
      p.unwrapBtn, p.logBtn,
      b("fit Y", "Autoscale Y (double-click the graph does the same)", () => p.plot.autoY()),
      b("▲", "Move graph up", () => this.movePanel(p, -1)),
      b("▼", "Move graph down", () => this.movePanel(p, 1)),
      b("−", "Shorter", () => this.setPanelHeight(p, p.height - 60)),
      b("+", "Taller", () => this.setPanelHeight(p, p.height + 60)),
      b("×", "Remove graph", () => this.removePanel(p), "close"),
    );
    const body = h("div", { class: "panel-plot" });
    const grip = h("div", { class: "panel-grip", title: "Drag to resize; double-click for the default height" });
    const el = h("div", { class: "panel" }, head, body, grip);
    p.el = el; p.titleEl = titleEl; p.body = body;
    this.el.stack.appendChild(el);
    p.plot = new Plot(body, { link: this.link, theme: this.theme, mode: this.mode, legend: true, rightReserve: 0 });
    this._wirePlot(p);
    this.setPanelHeight(p, height);
    // drop series on a graph
    el.addEventListener("dragover", (e) => { if (e.dataTransfer.types.includes(SERIES_MIME)) { e.preventDefault(); el.classList.add("drop"); } });
    el.addEventListener("dragleave", () => el.classList.remove("drop"));
    el.addEventListener("drop", (e) => {
      el.classList.remove("drop");
      const keys = e.dataTransfer.getData(SERIES_MIME);
      if (keys) { e.preventDefault(); e.stopPropagation(); this.addSeries(JSON.parse(keys), p); }
    });
    el.addEventListener("mousedown", () => this.setActive(p));
    grip.addEventListener("dblclick", () => this.setPanelHeight(p, DEFAULT_PANEL_H));
    grip.addEventListener("mousedown", (e) => {
      e.preventDefault();
      const y0 = e.clientY, h0 = p.height;
      const move = (ev) => this.setPanelHeight(p, h0 + ev.clientY - y0);
      const up = () => { window.removeEventListener("mousemove", move); window.removeEventListener("mouseup", up); };
      window.addEventListener("mousemove", move);
      window.addEventListener("mouseup", up);
    });
    this.panels.push(p);
    this.setActive(p);
    this._relayout();
    if (this.measure) this._placeABLines(p);
    this.refreshShading();
    return p;
  }

  _wirePlot(p) {
    const plot = p.plot;
    plot.on("hover", (x) => {
      if (x === null) return;
      this.setCursor(x);
    });
    plot.on("crop", (a, b) => this.applyCrop(a, b));
    plot.on("activate", () => this.setActive(p));
    plot.on("vline", (v, x) => { this.tAB[v.id] = x; for (const q of this.panels) for (const l of q.plot.vlines) if (l.id === v.id) l.x = x; this.link.redraw(); this._abChanged(); });
    plot.on("wheel", (e) => {
      const zoom = this.wheelZooms ? !e.ctrlKey : e.ctrlKey;
      if (!zoom) return false;   // let the graph list scroll
      return true;
    });
    plot.on("context", (e) => this._seriesMenu(p, e));
    plot.on("dblclick", () => { this.fitAll(); return false; });
  }

  setActive(p) {
    if (this.active === p) return;
    this.active = p;
    for (const q of this.panels) q.el.classList.toggle("active", q === p);
  }

  setPanelHeight(p, hgt) {
    p.height = Math.max(90, Math.min(1400, hgt));
    p.body.style.height = p.height + "px";
  }

  fitGraphsToWindow() {
    if (!this.panels.length) return;
    const avail = this.el.graphs.clientHeight - (this.showOverview ? this.el.overview.offsetHeight : 0) - 8;
    const per = Math.max(90, Math.floor(avail / this.panels.length) - 36);
    this.panels.forEach((p) => this.setPanelHeight(p, per));
  }

  async renamePanel(p) {
    const v = await promptBox("Rename graph", "Title", p.title);
    if (v !== null) { p.title = v; p.titleEl.textContent = v || "(untitled)"; }
  }

  removePanel(p) {
    const i = this.panels.indexOf(p);
    if (i < 0) return;
    this.panels.splice(i, 1);
    p.plot.destroy();
    p.el.remove();
    if (this.active === p) { this.active = null; if (this.panels.length) this.setActive(this.panels[this.panels.length - 1]); }
    this._relayout();
    if (!this.panels.length) this.el.empty.style.display = "";
    this._seriesChanged();
  }

  clearPanels() { for (const p of [...this.panels]) this.removePanel(p); }

  movePanel(p, d) {
    const i = this.panels.indexOf(p), j = i + d;
    if (j < 0 || j >= this.panels.length) return;
    this.panels.splice(i, 1);
    this.panels.splice(j, 0, p);
    for (const q of this.panels) this.el.stack.appendChild(q.el);
    this._relayout();
    p.el.scrollIntoView({ block: "nearest" });
  }

  _relayout() {
    // all graphs reserve the same right-axis space so their time axes line up
    const n = Math.max(0, ...this.panels.map((p) => p.plot.axes.length - 1));
    this.panels.forEach((p, i) => {
      p.plot.opts.rightReserve = n;
      p.plot.opts.xlabel = i === this.panels.length - 1 ? "Time (s)" : "";
    });
    this.link.redraw();
  }

  async addSeries(keys, panel = null, title = null, expand = null) {
    keys = keys.filter((k) => this.ds.has(k[0]) && this.ds.get(k[0]).columns.includes(k[1]));
    if (!keys.length) return null;
    if (expand === null ? this.compare : expand) keys = this.expandCompare(keys);
    if (!panel || !this.panels.includes(panel)) {
      panel = this.newPanel(title || (keys.length === 1 ? keys[0][1] : ""));
      setTimeout(() => panel.el.scrollIntoView({ block: "nearest" }), 0);
    }
    const first = !this.panels.some((p) => p !== panel && p.series.length) && !panel.series.length;
    for (const k of keys) this.panelAdd(panel, k);
    this.setActive(panel);
    await this.refreshPanel(panel);
    if (first) this.fitAll();
    this._seriesChanged();
    return panel;
  }

  panelAdd(p, key, opts = {}) {
    if (p.series.some((s) => s.key[0] === key[0] && s.key[1] === key[1])) return;
    let slot = opts.slot;
    if (slot === undefined || slot === null) {
      const used = new Set(p.series.map((s) => s.slot));
      slot = 0;
      while (used.has(slot)) slot++;
    }
    p.series.push({ key, slot, color: opts.color || null, visible: opts.visible !== false, axis: Math.max(0, opts.axis | 0) });
    if (!p.title) { p.title = key[1]; p.titleEl.textContent = key[1]; }
  }

  comparing(p) { return new Set(p.series.map((s) => s.key[0])).size > 1; }

  seriesStyle(p, s) {
    const th = this.theme;
    if (this.comparing(p)) {
      const cols = [...new Set(p.series.map((x) => x.key[1]))];
      const dash = LINE_DASH[cols.indexOf(s.key[1]) % LINE_DASH.length];
      return { color: s.color || this.fileColor(this.ds.get(s.key[0])), dash };
    }
    return { color: s.color || th.series[s.slot % th.series.length], dash: s.slot >= th.series.length ? LINE_DASH[1] : null };
  }

  axisName(p, k) { return k === 0 ? "left" : `right ${k}`; }

  async refreshPanel(p) {
    const gen = (p._gen = (p._gen || 0) + 1);
    const data = await Promise.all(p.series.map((s) => this.getSeries(s.key, p.unwrap)));
    if (gen !== p._gen) return;
    // renumber used right axes 1, 2, …
    const used = [...new Set(p.series.filter((s) => s.axis > 0).map((s) => s.axis))].sort((a, b) => a - b);
    const remap = new Map(used.map((a, i) => [a, i + 1]));
    for (const s of p.series) s.axis = remap.get(s.axis) || 0;
    const nAxes = 1 + used.length;
    while (p.plot.axes.length < nAxes) p.plot.axes.push({ label: "", log: p.logY, range: null });
    p.plot.axes.length = nAxes;
    p.plot.series = p.series.map((s, i) => {
      const d = data[i];
      const ds = this.ds.get(s.key[0]);
      if (!d) return { x: null, y: null, visible: false };
      const c = this.cropped(d.t, d.y);
      const st = this.seriesStyle(p, s);
      return { x: c.t, y: c.y, color: st.color, dash: st.dash, width: 1.6, axis: s.axis, visible: s.visible && ds && ds.visible, name: this.seriesLabel(s.key) + (p.unwrap && ds.angles.includes(s.key[1]) ? " ↻" : "") };
    });
    this.restylePanel(p);
    this._relayout();
  }

  restylePanel(p) {
    const th = this.theme;
    p.plot.opts.theme = th;
    const multi = p.plot.axes.length > 1;
    for (let k = 0; k < p.plot.axes.length; k++) {
      const ss = p.series.filter((s) => s.axis === k);
      const units = new Set(ss.map((s) => this.ds.get(s.key[0])?.units[s.key[1]] || ""));
      let unit = units.size === 1 ? [...units][0] : "";
      const angles = ss.some((s) => this.ds.get(s.key[0])?.angles.includes(s.key[1]));
      if (p.unwrap && angles) unit = unit ? `${unit} (unwrapped)` : "(angles unwrapped)";
      if (multi && !unit && ss.length) unit = [...new Set(ss.map((s) => s.key[1]))].join(", ");
      const ax = p.plot.axes[k];
      ax.label = unit;
      ax.color = multi && ss.length === 1 ? this.seriesStyle(p, ss[0]).color : null;
      ax.log = p.logY;
      const stateCols = ["flight_state", "state"];
      ax.ticks = ss.length && ss.every((s) => stateCols.includes(s.key[1])) && !p.logY ? Object.entries(this.C.state_names).map(([v, n]) => [+v, n]) : null;
    }
    const hasAngle = p.series.some((s) => this.ds.get(s.key[0])?.angles.includes(s.key[1]));
    p.unwrapBtn.style.display = hasAngle || p.unwrap ? "" : "none";
    p.unwrapBtn.classList.toggle("on", p.unwrap);
    p.logBtn.classList.toggle("on", p.logY);
    p.titleEl.textContent = p.title || "(empty graph)";
    p.plot.draw();
  }

  _seriesMenu(p, e) {
    const items = [];
    if (!p.series.length) items.push({ label: "(empty: drag columns here)", disabled: true });
    for (const s of p.series) {
      const sub = [
        { label: "Visible", checked: s.visible, action: () => { s.visible = !s.visible; this.refreshPanel(p); this._seriesChanged(); } },
        { label: "Analyze…", action: () => this.openTool("analysis", { keys: [s.key] }) },
        { label: "Change color…", action: async () => { const c = await pickColor(this.seriesStyle(p, s).color); if (c) { s.color = c; this.refreshPanel(p); } } },
        s.color ? { label: "Reset color", action: () => { s.color = null; this.refreshPanel(p); } } : null,
        { label: `Y axis: ${this.axisName(p, s.axis)}`, sub: () => {
          const n = p.plot.axes.length;
          const out = [];
          for (let k = 0; k <= n; k++) out.push({ label: k < n ? this.axisName(p, k) : "New axis on the right", checked: k === s.axis, action: () => { s.axis = k; p.plot.axes.forEach((a) => (a.range = null)); this.refreshPanel(p); } });
          return out;
        } },
        { label: "Plot alone in a new graph", action: () => this.addSeries([s.key], null, null, false) },
        { label: "Remove", action: () => { p.series = p.series.filter((x) => x !== s); this.refreshPanel(p); this._seriesChanged(); } },
      ];
      items.push({ label: this.seriesLabel(s.key), sub });
    }
    items.push("-");
    if (p.series.length > 1) {
      items.push({ label: "One Y axis per unit", action: () => {
        const units = [...new Set(p.series.map((s) => this.ds.get(s.key[0])?.units[s.key[1]] || ""))];
        for (const s of p.series) s.axis = units.indexOf(this.ds.get(s.key[0])?.units[s.key[1]] || "");
        p.plot.axes.forEach((a) => (a.range = null));
        this.refreshPanel(p);
      } });
      if (p.series.some((s) => s.axis > 0)) items.push({ label: "Put everything on one Y axis", action: () => { for (const s of p.series) s.axis = 0; p.plot.axes.forEach((a) => (a.range = null)); this.refreshPanel(p); } });
    }
    if (p.series.length) items.push({ label: "Analyze this graph…", action: () => this.openTool("analysis", { keys: p.series.map((s) => s.key) }) });
    items.push({ label: "Rename graph…", action: () => this.renamePanel(p) });
    items.push({ label: "Remove all series", action: () => { p.series = []; this.refreshPanel(p); this._seriesChanged(); } });
    items.push({ label: "Save this graph as PNG…", action: () => p.plot.canvas.toBlob((b) => download(`${p.title || "graph"}.png`, b)) });
    const r = e.currentTarget && e.currentTarget.getBoundingClientRect ? e.currentTarget.getBoundingClientRect() : null;
    popupMenu(items, e.clientX ?? r.left, e.clientY ?? r.bottom);
  }

  async autoLayout(info = null, clear = false) {
    const ds = info || this.currentDs();
    if (!ds) return;
    if (clear) this.clearPanels();
    const made = await py("presets", { id: ds.id, max_graphs: this.C.auto_layout_max });
    for (const [title, cols] of made) await this.addSeries(cols.map((c) => [ds.id, c]), null, title);
    if (!made.length) for (const c of ds.columns.filter((c) => c !== ds.time_col).slice(0, 3)) await this.addSeries([[ds.id, c]], null);
    this.fitAll();
    this.el.graphs.scrollTop = 0;
  }

  async refreshAll() {
    await Promise.all(this.panels.map((p) => this.refreshPanel(p)));
    this.refreshShading();
    this._refreshOverview();
    this._seriesChanged();
  }

  _seriesChanged() {
    clearTimeout(this._statsTimer);
    this._statsTimer = setTimeout(() => this.updateStats(), 120);
    this._refreshOverview();
    this.emit("view");
  }

  // ---------------------------------------------------------------------------------------
  // View: fit, zoom, pan, crop
  // ---------------------------------------------------------------------------------------
  dataExtent() {
    if (this.crop) return this.crop.slice();
    let lo = Infinity, hi = -Infinity;
    for (const d of this.ds.values()) {
      if (!d.visible) continue;
      lo = Math.min(lo, d.t0); hi = Math.max(hi, d.t1);
    }
    return hi > lo ? [lo, hi] : null;
  }

  fitAll() {
    const e = this.dataExtent();
    if (e) this.link.set(e[0], e[1]);
    for (const p of this.panels) for (const a of p.plot.axes) a.range = null;
    this.link.redraw();
  }

  xRange() { return this.panels.length || this.ds.size ? this.link.range.slice() : null; }

  zoom(k) {
    const [a, b] = this.link.range, c = (a + b) / 2, w = (b - a) * k / 2;
    this.link.set(c - w, c + w);
  }

  pan(f) {
    const [a, b] = this.link.range, d = (b - a) * f;
    this.link.set(a + d, b + d);
  }

  centerView(t) {
    const [a, b] = this.link.range, w = (b - a) / 2;
    this.link.set(t - w, t + w);
    this.setCursor(t);
  }

  setX(a, b) { this.link.set(a, b); }

  setMode(m) {
    this.mode = m;
    for (const p of this.panels) p.plot.opts.mode = m;
    this._syncToolbar();
  }

  applyCrop(a, b) {
    if (!(b > a)) return;
    if (this.crop) this.cropHistory.push(this.crop);
    else this.cropHistory.push(null);
    this.crop = [a, b];
    this._cropChanged();
    this.setMode("pan");
  }

  cropToView() { const [a, b] = this.link.range; this.applyCrop(a, b); }
  cropToAB() { if (this.measure) this.applyCrop(Math.min(this.tAB.A, this.tAB.B), Math.max(this.tAB.A, this.tAB.B)); }

  async cropToFlight(quiet = false) {
    if (!this.flight) await this.refreshOverviewData();
    if (!this.flight) { if (!quiet) toast("No launch found in the visible files (needs flight_state, accelerometers or altitude)", 6000); return; }
    this.applyCrop(this.flight[0], this.flight[1]);
    toast(`Cropped to flight ${this.flight[0].toFixed(2)} → ${this.flight[1].toFixed(2)} s`);
  }

  undoCrop() {
    if (!this.cropHistory.length) return;
    this.crop = this.cropHistory.pop();
    this._cropChanged();
  }

  resetCrop() {
    if (!this.crop) return;
    this.cropHistory.push(this.crop);
    this.crop = null;
    this._cropChanged();
  }

  async _cropChanged() {
    await this.refreshAll();
    this.fitAll();
    this._syncToolbar();
    this.emit("view");
  }

  _xChanged() {
    clearTimeout(this._statsTimer);
    this._statsTimer = setTimeout(() => this.updateStats(), 150);
    this._refreshOverviewRegion();
    clearTimeout(this._viewTimer);
    this._viewTimer = setTimeout(() => this.emit("view"), 120);
  }

  // ---------------------------------------------------------------------------------------
  // Shading, events, overview
  // ---------------------------------------------------------------------------------------
  async refreshOverviewData() {
    if (!this.ds.size) { this.segments = []; this.flight = null; this.events = []; this.refreshShading(); return; }
    const r = await py("overview", {});
    this.segments = r.segments; this.flight = r.flight; this.events = r.events;
    this.refreshShading();
  }

  refreshShading() {
    if (!this.C) return;
    const th = this.theme;
    const bands = [];
    if (this.shade) {
      for (const [a, b, s] of this.segments) {
        const slot = this.C.state_shade_slot[String(s)];
        if (slot === undefined) continue;
        let x0 = a, x1 = b;
        if (this.crop) { x0 = Math.max(x0, this.crop[0]); x1 = Math.min(x1, this.crop[1]); if (x1 <= x0) continue; }
        bands.push({ x0, x1, color: withAlpha(th.series[slot], this.dark ? 0.16 : 0.1) });
      }
    }
    for (const p of this.panels) p.plot.bands = bands;
    this.link.redraw();
  }

  _buildOverview() {
    const el = this.el.overview;
    this.ovSel = null;
    this.ov = null;
    el.addEventListener("mousedown", (e) => {
      if (!this.ov || !this.ov.F) return;
      const r = el.getBoundingClientRect();
      const F = this.ov.F;
      const x = F.invX(e.clientX - r.left);
      const [a, b] = this.link.range;
      const inside = x >= a && x <= b;
      const nearA = Math.abs(F.X(a) - (e.clientX - r.left)) < 6, nearB = Math.abs(F.X(b) - (e.clientX - r.left)) < 6;
      const start = { x, a, b };
      e.preventDefault(); e.stopPropagation();
      this.link.set(a, b);
      const move = (ev) => {
        const xx = F.invX(ev.clientX - r.left);
        if (nearA) this.link.set(Math.min(xx, start.b - 1e-6), start.b, { record: false });
        else if (nearB) this.link.set(start.a, Math.max(xx, start.a + 1e-6), { record: false });
        else if (inside) this.link.set(start.a + xx - start.x, start.b + xx - start.x, { record: false });
        else { const w = (start.b - start.a) / 2; this.link.set(xx - w, xx + w, { record: false }); }
      };
      if (!inside && !nearA && !nearB) move(e);
      const up = () => { window.removeEventListener("mousemove", move); window.removeEventListener("mouseup", up); };
      window.addEventListener("mousemove", move);
      window.addEventListener("mouseup", up);
    }, true);
  }

  async _refreshOverview() {
    const el = this.el.overview;
    const first = this.panels.find((p) => p.series.length);
    const show = this.showOverview && first && this.C;
    el.style.display = show ? "" : "none";
    if (!show) return;
    if (!this.ov) {
      this.ov = new Plot(el, { theme: this.theme, legend: false, showX: false, cursor: false, panY: false });
      this.ov.opts.mode = "none";
    }
    const s = first.series.find((x) => x.visible) || first.series[0];
    const d = await this.getSeries(s.key, first.unwrap);
    if (!d) return;
    const c = this.cropped(d.t, d.y);
    this.ov.series = [{ x: c.t, y: c.y, color: this.seriesStyle(first, s).color, width: 1 }];
    this.ov.xAuto = true;
    this._refreshOverviewRegion();
  }

  _refreshOverviewRegion() {
    if (!this.ov) return;
    const [a, b] = this.link.range;
    this.ov.bands = [{ x0: a, x1: b, color: withAlpha(this.theme.active, 0.22) }];
    this.ov.vlines = [{ x: a, color: this.theme.active }, { x: b, color: this.theme.active }];
    this.ov.draw();
  }

  // ---------------------------------------------------------------------------------------
  // Cursor, A/B measure, readout, statistics
  // ---------------------------------------------------------------------------------------
  setCursor(t) {
    this.cursorT = t;
    for (const p of this.panels) p.plot.cursorX = t;
    this.link.redraw();
    if (!this._roRaf) this._roRaf = requestAnimationFrame(() => { this._roRaf = 0; this.updateReadout(); });
    this.emit("cursor", t);
  }

  setTimeMarker(t) {   // from the 3D replay
    this.setCursor(t);
  }

  _placeABLines(p) {
    const th = this.theme;
    p.plot.vlines = this.measure ? ["A", "B"].map((w) => ({ id: w, x: this.tAB[w], label: w, color: th.fg, width: 1.5, draggable: true })) : [];
  }

  setMeasure(on) {
    this.measure = on;
    if (on) {
      const [a, b] = this.link.range, span = b - a;
      for (const [w, f] of [["A", 1 / 3], ["B", 2 / 3]]) if (this.tAB[w] === null || !(this.tAB[w] >= a && this.tAB[w] <= b)) this.tAB[w] = a + f * span;
    }
    for (const p of this.panels) this._placeABLines(p);
    this.link.redraw();
    this._syncToolbar();
    this._abChanged();
  }

  placeAB(w) {
    if (this.cursorT === null) return;
    this.tAB[w] = this.cursorT;
    if (!this.measure) this.setMeasure(true);
    for (const p of this.panels) this._placeABLines(p);
    this.link.redraw();
    this._abChanged();
  }

  _abChanged() {
    clearTimeout(this._statsTimer);
    this._statsTimer = setTimeout(() => this.updateStats(), 100);
    this.updateReadout();
    this.emit("ab");
  }

  statsRange() {
    if (this.measure) return [[Math.min(this.tAB.A, this.tAB.B), Math.max(this.tAB.A, this.tAB.B)], "A–B"];
    if (this.panels.length) return [this.link.range.slice(), "visible"];
    return [[-Infinity, Infinity], "all"];
  }

  // range for tools: "Visible range" | "Crop range" | "A–B range" | "Whole file"
  rangeFor(name) {
    if (name.startsWith("Visible")) return this.link.range.slice();
    if (name.startsWith("Crop")) return this.crop ? this.crop.slice() : [-Infinity, Infinity];
    if (name.startsWith("A")) return this.measure ? [Math.min(this.tAB.A, this.tAB.B), Math.max(this.tAB.A, this.tAB.B)] : this.link.range.slice();
    return [-Infinity, Infinity];
  }

  _rows() {
    const out = [];
    for (const p of this.panels) for (const s of p.series) {
      const ds = this.ds.get(s.key[0]);
      if (s.visible && ds && ds.visible) out.push([p, s]);
    }
    return out;
  }

  async updateStats() {
    let [[a, b]] = this.statsRange();
    if (this.crop) { a = Math.max(a, this.crop[0]); b = Math.min(b, this.crop[1]); }
    const rows = this._rows();
    const keys = rows.map(([p, s]) => [s.key[0], s.key[1], p.unwrap && this.ds.get(s.key[0]).angles.includes(s.key[1])]);
    if (!keys.length) { this._stats = []; this.updateReadout(); return; }
    try {
      const st = await py("range_stats", { keys, a: Number.isFinite(a) ? a : null, b: Number.isFinite(b) ? b : null });
      this._stats = new Map(keys.map((k, i) => [JSON.stringify(k), st[i]]));
    } catch { this._stats = new Map(); }
    this.updateReadout();
  }

  _stateAt(t) {
    if (t === null) return null;
    for (const [a, b, s] of this.segments) if (t >= a && t <= b) return this.C.state_names[String(s)] || String(s);
    return null;
  }

  updateReadout() {
    const el = this.el.readout;
    const rows = this._rows();
    const ab = this.measure;
    const [[ra, rb], label] = this.statsRange();
    const t = this.cursorT;
    const st = this._stateAt(t);
    this.el.cursor.textContent = t === null ? "" : `t = ${t.toFixed(4)} s` + (st ? `  ·  ${st}` : "") + (ab ? `  ·  A ${this.tAB.A.toFixed(4)}  B ${this.tAB.B.toFixed(4)}  Δt ${(this.tAB.B - this.tAB.A).toFixed(4)} s` : "");
    const head = ["Series", "Cursor", ...(ab ? ["A", "B", "B − A"] : []), "Min", "Max", "Mean", "Std"];
    const tbl = h("table", { class: "readout" }, h("thead", {}, h("tr", {}, head.map((x) => h("th", {}, x)))));
    const body = h("tbody");
    let lastPanel = null;
    for (const [p, s] of rows) {
      if (p !== lastPanel && this.panels.length > 1) {
        body.appendChild(h("tr", { class: "grp" }, h("td", { colspan: head.length }, p.title || "(graph)")));
        lastPanel = p;
      }
      const ds = this.ds.get(s.key[0]);
      const uw = p.unwrap && ds.angles.includes(s.key[1]);
      const unit = ds.units[s.key[1]];
      const vc = this.valueAt(s.key, t, uw);
      const va = ab ? this.valueAt(s.key, this.tAB.A, uw) : NaN, vb = ab ? this.valueAt(s.key, this.tAB.B, uw) : NaN;
      const stv = (this._stats && this._stats.get && this._stats.get(JSON.stringify([s.key[0], s.key[1], uw]))) || [NaN, NaN, NaN, NaN];
      const color = this.seriesStyle(p, s).color;
      body.appendChild(h("tr", {},
        h("td", { class: "name" }, h("span", { class: "swatch small", style: { background: color } }), this.seriesLabel(s.key) + (unit ? ` [${unit}]` : "") + (uw ? " ↻" : "")),
        h("td", {}, fmtNum(vc)),
        ab ? [h("td", {}, fmtNum(va)), h("td", {}, fmtNum(vb)), h("td", {}, fmtNum(vb - va))] : null,
        stv.map((v) => h("td", {}, fmtNum(v)))));
    }
    tbl.appendChild(body);
    el.innerHTML = "";
    el.append(h("div", { class: "side-sub" }, `Statistics over the ${label} range` + (Number.isFinite(ra) ? `: ${ra.toFixed(3)} → ${rb.toFixed(3)} s` : "")), tbl);
  }

  async columnStats() {
    const ds = this.currentDs();
    if (!ds) return;
    const [[a, b], label] = this.statsRange();
    let aa = a, bb = b;
    if (this.crop) { aa = Math.max(aa, this.crop[0]); bb = Math.min(bb, this.crop[1]); }
    const txt = await py("column_stats", { id: ds.id, a: Number.isFinite(aa) ? aa : null, b: Number.isFinite(bb) ? bb : null, label });
    textDialog("Column statistics", txt, { filename: `${ds.short}_column_stats.txt` });
  }

  // ---------------------------------------------------------------------------------------
  // PNG export, tools
  // ---------------------------------------------------------------------------------------
  exportPng() {
    if (!this.panels.length) return;
    const c = stackCanvases(this.panels.map((p) => p.plot.canvas), this.theme.bg);
    c.toBlob((b) => download(`${this.currentDs()?.short || "graphs"}_graphs.png`, b));
  }

  /** Remove every open file and graph (and the tool windows that show them); settings are kept. */
  async resetEverything() {
    if (!this.ds.size && !this.panels.length) return;
    const ok = await confirmBox("Reset", "Close every file and remove all graphs? Your settings are kept, and files on your computer are not touched.", "Reset");
    if (!ok) return;
    for (const w of [...toolWindows]) w.close();
    this.clearPanels();
    for (const id of [...this.ds.keys()]) await this.closeFile(id);
    this.crop = null;
    this.cropHistory = [];
    await this._cropChanged();
    toast("Closed all files and graphs");
  }

  async openTool(kind, opts = {}) {
    if (!this.ds.size && kind !== "help") { toast("Open a CSV file first."); return; }
    if (kind === "3d") {
      const m = await import("./view3d.js");
      return m.open3d(this, opts);
    }
    const tools = await import("./tools.js");
    return tools.openTool(this, kind, opts);
  }
}
