// Tool windows: Compare flights, XY plot, Sample rate, Signal analysis, Roll / tab fit.
// Each asks Python (afs_core) for its numbers and draws them.
import { py } from "./rpc.js";
import { Plot, makeCmap, withAlpha, fmtNum } from "./plot.js";
import { h, ToolWindow, select, checkbox, numInput, download, copyText, toast, dialog, store, textDialog, alertBox } from "./ui.js";

const open = { analysis: [], xy: [], compare: null, roll: null, rate: null };

export function openTool(app, kind, opts = {}) {
  if (kind === "compare") {
    if (open.compare) { open.compare.win.raise(); open.compare.refresh(); return open.compare; }
    return (open.compare = new CompareWindow(app));
  }
  if (kind === "rate") {
    if (open.rate) { open.rate.win.raise(); return open.rate; }
    return (open.rate = new SampleRateWindow(app));
  }
  if (kind === "roll") {
    if (open.roll) { open.roll.win.raise(); return open.roll; }
    return (open.roll = new RollFitWindow(app));
  }
  if (kind === "xy") {
    if (open.xy.length && !opts.newWindow) { const w = open.xy[open.xy.length - 1]; w.win.raise(); return w; }
    const w = new XYWindow(app);
    open.xy.push(w);
    return w;
  }
  if (kind === "analysis") {
    if (open.analysis.length && !opts.newWindow) {
      const w = open.analysis[open.analysis.length - 1];
      w.win.raise();
      if (opts.keys) w.focusKeys(opts.keys);
      return w;
    }
    const w = new AnalysisWindow(app, opts.keys || []);
    open.analysis.push(w);
    return w;
  }
}

function debounce(fn, ms) {
  let t = 0;
  const f = (...a) => { clearTimeout(t); t = setTimeout(() => fn(...a), ms); };
  f.now = (...a) => { clearTimeout(t); fn(...a); };
  return f;
}

const num = (v) => (Number.isFinite(v) ? v : null);

// Base: a tool window that follows the main window and restyles with the theme
class Tool {
  constructor(app, title, size, key) {
    this.app = app;
    this.plots = [];
    this.win = new ToolWindow(title, { ...size, key, onClose: () => this.closed() });
    this.offs = [app.on("view", () => this.onView()), app.on("files", () => this.onFiles()), app.on("ab", () => this.onView())];
  }
  plot(parent, opts = {}) {
    const p = new Plot(parent, { theme: this.app.theme, ...opts });
    this.plots.push(p);
    return p;
  }
  restyle() { for (const p of this.plots) { p.opts.theme = this.app.theme; p.draw(); } }
  onView() { this.restyle(); }
  onFiles() {}
  closed() { for (const f of this.offs) f(); for (const p of this.plots) p.destroy(); }
}

// ---------------------------------------------------------------------------------------------
// Compare flights
// ---------------------------------------------------------------------------------------------
class CompareWindow extends Tool {
  constructor(app) {
    super(app, "Compare flights", { width: 760, height: 560 }, "compare");
    this.wrap = h("div", { class: "table-wrap" });
    this.info = h("div", { class: "tool-info" });
    const bar = h("div", { class: "tool-row" },
      h("span", { class: "muted" }, "Headline numbers of every open file (event times use the current alignment)."),
      h("span", { class: "grow" }),
      h("button", { onclick: () => this.refresh() }, "Refresh"),
      h("button", { onclick: async () => download("compare_flights.csv", await py("compare_csv", { ids: this.ids(), align_mode: this.app.alignMode }), "text/csv") }, "Download CSV"));
    this.win.body.append(bar, this.wrap, this.info);
    this.refresh();
  }
  ids() { return [...this.app.ds.keys()]; }
  async refresh() {
    const ids = this.ids();
    if (!ids.length) { this.wrap.innerHTML = ""; this.info.textContent = "No files open."; return; }
    const t = await py("compare_table", { ids, align_mode: this.app.alignMode });
    const heads = [...ids.map((i) => this.app.ds.get(i).label), ...t.extra];
    const tbl = h("table", { class: "grid" }, h("thead", {}, h("tr", {}, h("th", {}, "Metric"), heads.map((x, j) => h("th", {},
      j < ids.length ? h("span", { class: "swatch small", style: { background: this.app.fileColor(this.app.ds.get(ids[j])) } }) : null, x)))));
    const tb = h("tbody");
    t.row_labels.forEach((lab, r) => tb.appendChild(h("tr", {}, h("td", {}, lab), t.cells[r].map((c, j) => h("td", { class: t.bold[r][j] ? "b" : "" }, c)))));
    tbl.appendChild(tb);
    this.wrap.innerHTML = "";
    this.wrap.appendChild(tbl);
    this.info.textContent = t.info;
  }
  onFiles() { this.refresh(); }
  closed() { super.closed(); open.compare = null; }
}

// ---------------------------------------------------------------------------------------------
// XY plot
// ---------------------------------------------------------------------------------------------
class XYWindow extends Tool {
  constructor(app) {
    super(app, "XY plot", { width: 760, height: 640 }, "xy");
    this.fileSel = h("select");
    this.xSel = h("select"); this.ySel = h("select");
    this.rangeSel = select(["Visible range", "Crop range", "A–B range", "Whole file"], "Visible range", () => this.schedule());
    this.overlay = checkbox("All same-format files", true, () => this.schedule());
    this.equal = checkbox("Equal aspect", true, (on) => { this.p.opts.equal = on; this.p.fitAll(); });
    this.colorT = checkbox("Color by time", false, () => this.schedule());
    this.follow = checkbox("Follow the main view", true);
    for (const s of [this.xSel, this.ySel]) s.addEventListener("change", () => this.schedule());
    this.fileSel.addEventListener("change", () => this.fillCols(true));
    const swap = h("button", { title: "Swap X and Y", onclick: () => { const x = this.xSel.value; this.xSel.value = this.ySel.value; this.ySel.value = x; this.schedule(); } }, "⇄");
    const bar = h("div", { class: "tool-row" }, "File", this.fileSel, "X", this.xSel, swap, "Y", this.ySel, "Rows", this.rangeSel, this.overlay, this.equal, this.colorT, this.follow,
      h("button", { onclick: () => this.p.canvas.toBlob((b) => download("xy.png", b)) }, "PNG"));
    const area = h("div", { class: "tool-plot" });
    this.info = h("div", { class: "tool-info" });
    this.win.body.append(bar, area, this.info);
    this.p = this.plot(area, { boxZoom: true, equal: true, legend: true, cursor: false, legendPos: "tl" });
    this.p.on("dblclick", () => { this.p.fitAll(); return false; });
    this.schedule = debounce(() => this.refresh(), 150);
    this.fillFiles();
    this.fillCols(true);
  }
  fillFiles() {
    const cur = this.fileSel.value;
    this.fileSel.innerHTML = "";
    for (const d of this.app.ds.values()) this.fileSel.appendChild(h("option", { value: d.id, selected: String(d.id) === cur }, d.label));
    if (!cur && this.app.current !== null) this.fileSel.value = this.app.current;
  }
  async fillCols(defaults) {
    const ds = this.app.ds.get(+this.fileSel.value);
    if (!ds) return;
    const keep = [this.xSel.value, this.ySel.value];
    for (const s of [this.xSel, this.ySel]) { s.innerHTML = ""; for (const c of ds.columns) s.appendChild(h("option", { value: c }, c)); }
    if (defaults) {
      const [x, y, eq] = await py("xy_defaults", { id: ds.id });
      this.xSel.value = x; this.ySel.value = y;
      this.equal.input.checked = eq; this.p.opts.equal = eq;
    } else if (ds.columns.includes(keep[0]) && ds.columns.includes(keep[1])) { this.xSel.value = keep[0]; this.ySel.value = keep[1]; }
    this.refresh(true);
  }
  async refresh(fit = false) {
    const ds = this.app.ds.get(+this.fileSel.value);
    if (!ds) return;
    const ids = this.overlay.input.checked ? this.app.sameFormat(ds).filter((d) => d.visible || d.id === ds.id).map((d) => d.id) : [ds.id];
    const [a, b] = this.app.rangeFor(this.rangeSel.value);
    const r = await py("xy_data", { ids, xc: this.xSel.value, yc: this.ySel.value, a: num(a), b: num(b), color_by_time: this.colorT.input.checked });
    const th = this.app.theme;
    const series = [];
    const ramp = makeCmap(this.app.C.seq_blue.slice(1));
    for (const tr of r.traces) {
      const d = this.app.ds.get(tr.id);
      const color = this.app.fileColor(d);
      if (tr.scatter) {
        const [x, y, f] = tr.scatter;
        const colors = Array.from(f, (v) => { const k = Math.round(v * 255) * 3; return `rgb(${ramp[k]},${ramp[k + 1]},${ramp[k + 2]})`; });
        series.push({ x, y, type: "scatter", size: 1.6, colors, sorted: false, name: `${d.label} (color = time)` });
      } else {
        series.push({ x: tr.x, y: tr.y, color, width: 1.6, sorted: false, name: r.traces.length > 1 ? d.label : `${this.ySel.value} vs ${this.xSel.value}` });
      }
      if (tr.start) series.push({ x: [tr.start[0]], y: [tr.start[1]], type: "scatter", size: 5, color, sorted: false, outline: th.bg, legend: false });
      if (tr.end) series.push({ x: [tr.end[0]], y: [tr.end[1]], type: "scatter", symbol: "s", size: 4.5, color, sorted: false, outline: th.bg, legend: false });
    }
    this.p.series = series;
    this.p.opts.xlabel = this.xSel.value + (ds.units[this.xSel.value] ? ` [${ds.units[this.xSel.value]}]` : "");
    this.p.axes[0].label = this.ySel.value + (ds.units[this.ySel.value] ? ` [${ds.units[this.ySel.value]}]` : "");
    if (fit || !this._fitted) { this.p.fitAll(); this._fitted = true; } else this.p.draw();
    this.info.textContent = r.info;
    this.win.setTitle(`XY plot · ${this.ySel.value} vs ${this.xSel.value}`);
  }
  onView() {
    this.restyle();
    if (this.follow.input.checked && this.rangeSel.value !== "Whole file") this.schedule();
  }
  onFiles() { this.fillFiles(); this.fillCols(false); }
  closed() { super.closed(); open.xy.splice(open.xy.indexOf(this), 1); }
}

// ---------------------------------------------------------------------------------------------
// Sample rate: how often the log (or one column) got a new sample, at each time
// ---------------------------------------------------------------------------------------------
class SampleRateWindow extends Tool {
  constructor(app) {
    super(app, "Sample rate", { width: 1180, height: 760 }, "rate");
    this.fileSel = h("select", { onchange: () => this.fillSources() });
    this.srcSel = h("select", { onchange: () => this.schedule() });
    this.rangeSel = select(["Visible range", "Crop range", "A–B range", "Whole file"], "Whole file", () => this.schedule());
    this.winSel = h("select", { onchange: () => this.schedule(), title: "The rolling rate counts the samples in a centered window this long" });
    this.inst = checkbox("Each interval (1/dt)", true, () => this.schedule(), "Also draw the rate between every pair of consecutive samples");
    this.follow = checkbox("Follow the main view", true);
    const bar = h("div", { class: "tool-row" }, "File", this.fileSel, "Samples of", this.srcSel, "Rows", this.rangeSel, "Window (s)", this.winSel, this.inst, this.follow,
      h("span", { class: "grow" }), h("button", { onclick: () => this.p.canvas.toBlob((b) => download("sample_rate.png", b)) }, "PNG"));
    const top = h("div", { class: "tool-plot", style: { flex: "2.4" } });
    const bottom = h("div", { class: "tool-plot", style: { flex: "1" } });
    this.summary = h("div", { class: "table-wrap", style: { flex: "1.3" } });
    this.gaps = h("div", { class: "table-wrap", style: { flex: "1" } });
    const side = h("div", { class: "tool-left", style: { width: "420px", borderRight: "none", borderLeft: "1px solid var(--border)" } },
      this.summary, h("div", { class: "side-sub", style: { padding: "4px 10px 0" } }, "Gaps, longest first (click one to show it in the graphs)"), this.gaps);
    this.info = h("div", { class: "tool-info" });
    this.win.body.append(bar, h("div", { class: "tool-split" }, h("div", { class: "tool-main" }, top, bottom), side), this.info);
    this.p = this.plot(top, { boxZoom: true, xlabel: "Time (s)", cursor: false, legendPos: "tr" });
    this.p.axes[0].label = "Sample rate (Hz)";
    this.hp = this.plot(bottom, { boxZoom: true, xlabel: "Interval between samples (ms)", cursor: false, legend: false });
    this.hp.axes[0].label = "Count";
    this.schedule = debounce(() => this.refresh(), 150);
    this.init();
  }
  async init() {
    this.fillFiles();
    await this.fillSources(true);
  }
  fillFiles() {
    const cur = this.fileSel.value;
    this.fileSel.innerHTML = "";
    for (const d of this.app.ds.values()) this.fileSel.appendChild(h("option", { value: d.id, selected: String(d.id) === cur }, d.label));
    if (!cur && this.app.current !== null) this.fileSel.value = this.app.current;
  }
  async fillSources(first = false) {
    const ds = this.app.ds.get(+this.fileSel.value);
    if (!ds) { this.refresh(); return; }
    const keep = this.srcSel.value;
    const r = await py("rate_sources", { id: ds.id });
    this.srcSel.innerHTML = "";
    for (const c of r.sources) this.srcSel.appendChild(h("option", { value: c }, c));
    if (keep && r.sources.includes(keep)) this.srcSel.value = keep;
    if (first) {
      this.winSel.innerHTML = "";
      for (const w of r.windows) this.winSel.appendChild(h("option", { value: w, selected: w === r.window }, w));
    }
    this.refresh(true);
  }
  async refresh(fit = true) {
    const ds = this.app.ds.get(+this.fileSel.value);
    if (!ds || !this.srcSel.value) {
      this.p.series = []; this.hp.series = []; this.p.draw(); this.hp.draw();
      this.summary.innerHTML = ""; this.gaps.innerHTML = ""; this.info.textContent = "Open a file first.";
      return;
    }
    const [a, b] = this.app.rangeFor(this.rangeSel.value);
    const gen = (this._gen = (this._gen || 0) + 1);
    const r = await py("rate_data", { id: ds.id, source: this.srcSel.value, a: num(a), b: num(b), window: +this.winSel.value || 0.5 });
    if (gen !== this._gen) return;
    this.r = r;
    const th = this.app.theme;
    const series = [];
    if (this.inst.input.checked && r.t.length) series.push({ x: r.t, y: r.rate, color: withAlpha(th.series[0], 0.4), width: 1, name: "each interval (1/dt)" });
    if (r.roll_t.length) series.push({ x: r.roll_t, y: r.roll_rate, color: th.series[1], width: 2.2, name: `samples per second (${this.winSel.value} s window)` });
    r.segments.forEach(([t0, t1, hz], k) => {
      if (Number.isFinite(hz)) series.push({ x: [t0, t1], y: [hz, hz], color: th.fg, width: 1.2, dash: true, name: "steady-rate stretches", legend: k === 0 });
    });
    this.p.series = series;
    if (fit) this.p.fitAll(); else this.p.draw();
    if (fit && r.yrange) { this.p.axes[0].range = r.yrange.slice(); this.p.draw(); }
    this.hp.series = r.hist_counts.length ? [{ x: r.hist_edges, y: r.hist_counts, type: "step", color: th.series[0], fill: withAlpha(th.series[0], 0.3), width: 1.5, sorted: false }] : [];
    this.hp.fitAll();
    const tb = h("tbody");
    for (const [k, v] of r.summary) tb.appendChild(h("tr", {}, h("td", {}, k), h("td", {}, v)));
    this.summary.innerHTML = "";
    this.summary.appendChild(h("table", { class: "grid", style: { width: "100%" } }, tb));
    this.gaps.innerHTML = "";
    if (r.gaps.length) {
      const gb = h("tbody");
      r.gaps.forEach(([t0, t1, len, missed]) => gb.appendChild(h("tr", { class: "click", title: "Show this gap in the graphs", onclick: () => this.showGap(t0, t1) },
        h("td", {}, t0.toFixed(4)), h("td", {}, t1.toFixed(4)), h("td", {}, len), h("td", {}, `~${missed}`))));
      this.gaps.appendChild(h("table", { class: "grid", style: { width: "100%" } },
        h("thead", {}, h("tr", {}, h("th", {}, "From (s)"), h("th", {}, "To (s)"), h("th", {}, "Length"), h("th", {}, "Missed"))), gb));
    } else this.gaps.appendChild(h("div", { class: "muted" }, "No gaps."));
    this.info.textContent = r.info;
    this.win.setTitle(`Sample rate · ${ds.label}`);
  }
  showGap(t0, t1) {
    const pad = Math.max(10 * (t1 - t0), 0.25);
    this.app.setX(t0 - pad, t1 + pad);
  }
  onView() {
    this.restyle();
    if (this.follow.input.checked && this.rangeSel.value !== "Whole file") this.schedule();
  }
  onFiles() { this.fillFiles(); this.fillSources(); }
  closed() { super.closed(); open.rate = null; }
}

// ---------------------------------------------------------------------------------------------
// Signal analysis
// ---------------------------------------------------------------------------------------------
const TABS = [["stats", "Statistics"], ["spectrum", "Spectrum (FFT)"], ["spectrogram", "Spectrogram"], ["histogram", "Histogram"],
  ["correlation", "Correlation"], ["rolling", "Rolling stats"], ["filter", "Filter"]];

class AnalysisWindow extends Tool {
  constructor(app, keys) {
    super(app, "Signal analysis", { width: 1180, height: 760 }, "analysis");
    const A = app.C.analysis;
    this.keys = [];
    this.checked = new Set();
    this.tab = store.get("analysis.tab", "stats");
    this.schedule = debounce(() => this.refresh(), 250);

    // left: signals and range
    this.sigList = h("div", { class: "sig-list" });
    this.rangeSel = select(A.ranges, "Visible range", () => this.schedule());
    this.unwrap = checkbox("Unwrap angles (±180° jumps)", false, () => this.schedule());
    this.follow = checkbox("Follow the main view", true, null, "Recompute when you zoom, pan, crop or move the A/B cursors");
    this.rangeLbl = h("div", { class: "muted small", style: { padding: "4px 6px" } });
    const left = h("div", { class: "tool-left" },
      h("div", { style: { padding: "6px 6px 0", fontWeight: 600 } }, "Signals ", h("span", { class: "muted small" }, "(tick to analyze)")),
      this.sigList,
      h("div", { class: "hbox", style: { padding: "4px 6px" } },
        h("button", { title: "Analyze any column of any open file", onclick: () => this.addColumn() }, "Add column…"),
        h("button", { title: "Add every series that is plotted", onclick: () => this.fromGraphs() }, "From graphs"),
        h("button", { title: "Remove unticked signals", onclick: () => { this.keys = this.keys.filter((k) => this.checked.has(this.kid(k))); this.renderList(); } }, "Drop unticked")),
      h("div", { class: "form", style: { padding: "4px 6px", flex: "none" } }, h("label", { class: "row" }, h("span", { class: "row-label" }, "Range"), this.rangeSel), this.unwrap, this.follow,
        h("button", { onclick: () => this.refresh() }, "Recompute")),
      this.rangeLbl);

    // right: tabs
    this.tabsEl = h("div", { class: "tabs" });
    this.pages = {};
    const main = h("div", { class: "tool-main" }, this.tabsEl);
    for (const [k, label] of TABS) {
      const t = h("div", { class: "tab" + (k === this.tab ? " on" : ""), onclick: () => this.setTab(k) }, label);
      t.dataset.k = k;
      this.tabsEl.appendChild(t);
      const page = h("div", { class: "tab-page" + (k === this.tab ? " on" : "") });
      this.pages[k] = page;
      main.appendChild(page);
    }
    this.win.body.appendChild(h("div", { class: "tool-split" }, left, main));
    this.buildStats(A); this.buildSpectrum(A); this.buildSpectrogram(A); this.buildHistogram(A);
    this.buildCorrelation(A); this.buildRolling(A); this.buildFilter(A);
    this.addKeys(keys, true);
    if (!this.keys.length) this.fromGraphs();
    this.refresh();
  }

  kid(k) { return `${k[0]}|${k[1]}`; }
  color(k) { const th = this.app.theme; const i = this.keys.findIndex((x) => this.kid(x) === this.kid(k)); return th.series[(i < 0 ? this.keys.length : i) % th.series.length]; }
  label(k) { return this.app.seriesLabel(k); }
  selected() { return this.keys.filter((k) => this.checked.has(this.kid(k)) && this.app.ds.has(k[0]) && this.app.ds.get(k[0]).columns.includes(k[1])); }

  addKeys(keys, check = true) {
    for (const k of keys) {
      if (!this.app.ds.has(k[0]) || this.keys.some((x) => this.kid(x) === this.kid(k))) continue;
      this.keys.push(k);
      if (check) this.checked.add(this.kid(k));
    }
    this.renderList();
  }
  focusKeys(keys) {
    this.addKeys(keys, true);
    this.checked = new Set(keys.map((k) => this.kid(k)));
    this.renderList();
  }
  fromGraphs() { this.addKeys(this.app.panels.flatMap((p) => p.series.map((s) => s.key)), !this.keys.length); }
  async addColumn() {
    const opts = [];
    for (const d of this.app.ds.values()) for (const c of d.columns) if (c !== d.time_col) opts.push([`${d.id}|${c}`, this.app.ds.size > 1 ? `${d.label} · ${c}` : c]);
    const inp = h("input", { type: "search", list: "an-cols", placeholder: "Type to search…", style: { width: "100%" } });
    const dl = h("datalist", { id: "an-cols" }, opts.map(([, t]) => h("option", { value: t })));
    const v = await dialog({ title: "Add column", body: h("div", {}, inp, dl), buttons: [{ label: "Cancel", value: null }, { label: "Add", primary: true, value: () => inp.value }] });
    const hit = opts.find(([, t]) => t === v);
    if (hit) { const [id, ...c] = hit[0].split("|"); this.addKeys([[+id, c.join("|")]]); }
  }
  renderList() {
    this.sigList.innerHTML = "";
    for (const k of this.keys) {
      const ds = this.app.ds.get(k[0]);
      if (!ds) continue;
      const cb = h("input", { type: "checkbox", checked: this.checked.has(this.kid(k)), onchange: () => { if (cb.checked) this.checked.add(this.kid(k)); else this.checked.delete(this.kid(k)); this.signalsChanged(); } });
      const unit = ds.units[k[1]];
      this.sigList.appendChild(h("label", {}, cb, h("span", { class: "swatch small", style: { background: this.color(k) } }), this.label(k) + (unit ? `  [${unit}]` : "")));
    }
    this.signalsChanged();
  }
  signalsChanged() {
    const sel = this.selected();
    for (const s of [this.sgSel, this.caSel, this.cbSel, this.roSel, this.fiSel]) {
      if (!s) continue;
      const prev = s.value;
      s.innerHTML = "";
      sel.forEach((k, i) => s.appendChild(h("option", { value: i }, this.label(k))));
      const keep = sel.findIndex((k) => this.kid(k) === prev.split("#")[1]);
      s.value = keep >= 0 ? keep : 0;
      [...s.options].forEach((o, i) => (o.value = `${i}#${this.kid(sel[i])}`));
      if (keep >= 0) s.selectedIndex = keep;
    }
    if (this.cbSel && this.cbSel.options.length > 1 && this.cbSel.selectedIndex === this.caSel.selectedIndex) this.cbSel.selectedIndex = 1;
    this.schedule();
  }
  pick(selEl) { const sel = this.selected(); const i = selEl.selectedIndex; return i >= 0 && i < sel.length ? sel[i] : null; }
  keyArgs(keys) { return keys.map((k) => [k[0], k[1], this.unwrap.input.checked]); }
  span() {
    let name = this.rangeSel.value;
    if (name.startsWith("A") && !this.app.measure) name = "Visible range";
    return this.app.rangeFor(name);
  }
  setTab(k) {
    this.tab = k;
    store.set("analysis.tab", k);
    for (const t of this.tabsEl.children) t.classList.toggle("on", t.dataset.k === k);
    for (const [kk, p] of Object.entries(this.pages)) p.classList.toggle("on", kk === k);
    this.refresh();
  }
  onView() {
    this.restyle();
    if (this.follow.input.checked && this.rangeSel.value !== "Whole file") this.schedule();
  }
  onFiles() { this.keys = this.keys.filter((k) => this.app.ds.has(k[0])); this.renderList(); }
  closed() { super.closed(); open.analysis.splice(open.analysis.indexOf(this), 1); }

  async call(tab, keys, opts) {
    const [a, b] = this.span();
    this.rangeLbl.textContent = "Analyzing: " + (Number.isFinite(a) && Number.isFinite(b) ? `${a.toFixed(3)} → ${b.toFixed(3)} s (Δ ${(b - a).toFixed(3)} s)` : "whole file");
    return py("analysis", { tab, keys: this.keyArgs(keys), a: num(a), b: num(b), opts });
  }

  async refresh() {
    const fn = { stats: this.updStats, spectrum: this.updSpectrum, spectrogram: this.updSpectrogram, histogram: this.updHistogram, correlation: this.updCorrelation, rolling: this.updRolling, filter: this.updFilter }[this.tab];
    const gen = (this._gen = (this._gen || 0) + 1);
    try { await fn.call(this, gen); } catch (e) { this.app.setStatus("Analysis failed: " + e.message); console.warn(e); }
  }

  ctl(onchange) { return () => { onchange && onchange(); this.schedule(); }; }
  bar(...items) { return h("div", { class: "tool-row" }, ...items); }

  // ---- statistics
  buildStats() {
    this.thr = h("input", { type: "text", placeholder: "optional, e.g. 300", style: { width: "140px" }, title: "Adds time above, fraction above, crossings, first/last time above", onchange: () => this.schedule() });
    this.stWrap = h("div", { class: "table-wrap" });
    this.pages.stats.append(this.bar("Threshold", this.thr, h("span", { class: "grow" }),
      h("button", { onclick: () => copyText(this.statsRows().map((r) => r.join("\t")).join("\n")).then(() => toast("Copied")) }, "Copy"),
      h("button", { onclick: () => download("analysis_stats.csv", this.statsRows().map((r) => r.map((c) => `"${String(c).replace(/"/g, '""')}"`).join(",")).join("\n"), "text/csv") }, "Save CSV")),
    this.stWrap);
  }
  statsRows() {
    const r = this._stats;
    if (!r) return [];
    return [["", ...r.keys.map((k) => this.label(k))], ...r.table.names.map((n, i) => [n, ...r.table.columns.map((c) => c[i])])];
  }
  async updStats(gen) {
    const keys = this.selected();
    const r = await this.call("stats", keys, { threshold: this.thr.value });
    if (gen !== this._gen) return;
    this._stats = { keys, table: r.table };
    const tbl = h("table", { class: "grid" }, h("thead", {}, h("tr", {}, h("th", {}, ""), keys.map((k) => h("th", {}, h("span", { class: "swatch small", style: { background: this.color(k) } }), this.label(k))))));
    const tb = h("tbody");
    r.table.names.forEach((n, i) => tb.appendChild(h("tr", {}, h("td", {}, n), r.table.columns.map((c) => h("td", {}, c[i])))));
    tbl.appendChild(tb);
    this.stWrap.innerHTML = "";
    this.stWrap.appendChild(keys.length ? tbl : h("div", { class: "muted" }, "Tick signals on the left."));
  }

  // ---- spectrum
  buildSpectrum(A) {
    const s = this.schedule;
    this.spMode = select(A.spectrum_modes, A.spectrum_modes[0], s);
    this.spWin = select(A.windows, "Hann", s);
    this.spDet = select(A.detrend, "Linear", s);
    this.spSeg = select(A.welch_segments, "4096", s);
    this.spSeg.title = "Welch segment length (samples): longer = finer frequency resolution, noisier";
    this.spDb = checkbox("dB", false, s);
    this.spLogx = checkbox("Log frequency", false, s);
    const area = h("div", { class: "tool-plot" });
    this.spPeaks = h("div", { class: "peaks" });
    this.spInfo = h("div", { class: "tool-info" });
    this.pages.spectrum.append(this.bar(this.spMode, "Window", this.spWin, "Detrend", this.spDet, "Segment", this.spSeg, this.spDb, this.spLogx), area, this.spPeaks, this.spInfo);
    this.spPlot = this.plot(area, { boxZoom: true, xlabel: "Frequency (Hz)", cursor: false, legendPos: "tr" });
  }
  async updSpectrum(gen) {
    const welch = this.spMode.selectedIndex === 1;
    this.spSeg.disabled = !welch;
    const r = await this.call("spectrum", this.selected(), { welch, window: this.spWin.value, detrend: this.spDet.value, nperseg: +this.spSeg.value, db: this.spDb.input.checked, logx: this.spLogx.input.checked });
    if (gen !== this._gen) return;
    const th = this.app.theme;
    const series = [];
    for (const c of r.curves) {
      const k = this.keys.find((x) => `${x[0]}:${x[1]}` === c.key);
      const color = this.color(k);
      series.push({ x: c.f, y: c.Y, color, width: 1.5, name: c.label });
      if (c.peaks_f.length) series.push({ x: c.peaks_f, y: c.peaks_Y, type: "scatter", size: 4, color, outline: th.bg, sorted: false, legend: false });
    }
    this.spPlot.opts.xlog = this.spLogx.input.checked;
    this.spPlot.series = series;
    this.spPlot.axes[0].label = r.ylabel;
    this.spPlot.fitAll();
    const tbl = h("table", { class: "grid" }, h("thead", {}, h("tr", {}, ["Signal", "Freq (Hz)", "Period (s)", "Amplitude"].map((x) => h("th", {}, x)))));
    const tb = h("tbody");
    for (const pk of r.peaks) {
      const k = this.keys.find((x) => `${x[0]}:${x[1]}` === pk.key);
      tb.appendChild(h("tr", {}, h("td", {}, h("span", { class: "swatch small", style: { background: this.color(k) } }), pk.label), h("td", {}, pk.freq), h("td", {}, pk.period), h("td", {}, pk.amp)));
    }
    tbl.appendChild(tb);
    this.spPeaks.innerHTML = "";
    if (r.peaks.length) this.spPeaks.appendChild(tbl);
    this.spInfo.textContent = r.info;
  }

  // ---- spectrogram
  buildSpectrogram(A) {
    const s = this.schedule;
    this.sgSel = h("select", { onchange: s });
    this.sgSeg = select(A.spectrogram_windows, "256", s);
    this.sgSeg.title = "Window length (samples): longer = finer frequency, coarser time";
    this.sgOv = select(A.spectrogram_overlaps, "75%", s);
    this.sgWin = select(A.windows, "Hann", s);
    this.sgFmax = numInput(0, { min: 0, step: "any", width: 80, onchange: s });
    this.sgFmax.title = "Upper frequency shown (0 = Nyquist)";
    const area = h("div", { class: "tool-plot" });
    this.sgBar = h("canvas", { class: "colorbar", width: 14, height: 200, title: "Drag up/down near the top or bottom to change contrast; double-click resets" });
    this.sgInfo = h("div", { class: "tool-info" });
    this.pages.spectrogram.append(this.bar("Signal", this.sgSel, "Window", this.sgSeg, "Overlap", this.sgOv, this.sgWin, "Max freq (Hz)", this.sgFmax),
      h("div", { style: { flex: 1, display: "flex", minHeight: 0 } }, area, this.sgBar), this.sgInfo);
    this.sgPlot = this.plot(area, { boxZoom: true, xlabel: "Time (s)", cursor: false, legend: false });
    this.sgPlot.axes[0].label = "Frequency (Hz)";
    // colour bar: drag the top half to move the upper level, the bottom half for the lower one
    this.sgBar.addEventListener("mousedown", (e) => {
      const im = this.sgPlot.image;
      if (!im) return;
      const r = this.sgBar.getBoundingClientRect();
      const top = e.clientY - r.top < r.height / 2;
      const y0 = e.clientY, lv = im.levels.slice(), span = this._sgFull[1] - this._sgFull[0];
      const move = (ev) => {
        const d = -(ev.clientY - y0) / r.height * span;
        im.levels = top ? [lv[0], Math.max(lv[0] + 0.1, lv[1] + d)] : [Math.min(lv[1] - 0.1, lv[0] + d), lv[1]];
        this.drawColorbar(); this.sgPlot.draw();
      };
      const up = () => { removeEventListener("mousemove", move); removeEventListener("mouseup", up); };
      addEventListener("mousemove", move); addEventListener("mouseup", up);
    });
    this.sgBar.addEventListener("dblclick", () => { if (this.sgPlot.image) { this.sgPlot.image.levels = this._sgFull.slice(); this.drawColorbar(); this.sgPlot.draw(); } });
  }
  cmap() { const ramp = this.app.dark ? this.app.C.seq_blue.slice().reverse() : this.app.C.seq_blue; return makeCmap(ramp); }
  drawColorbar() {
    const c = this.sgBar, g = c.getContext("2d"), im = this.sgPlot.image;
    c.height = Math.max(50, c.clientHeight);
    const cm = this.cmap(), n = cm.length / 3;
    for (let y = 0; y < c.height; y++) {
      const k = Math.round((1 - y / (c.height - 1)) * (n - 1)) * 3;
      g.fillStyle = `rgb(${cm[k]},${cm[k + 1]},${cm[k + 2]})`;
      g.fillRect(0, y, c.width, 1);
    }
    if (im) c.title = `Power ${im.levels[0].toFixed(1)} … ${im.levels[1].toFixed(1)} dB. Drag near the top or bottom to change contrast; double-click resets.`;
  }
  async updSpectrogram(gen) {
    const k = this.pick(this.sgSel);
    const r = await this.call("spectrogram", k ? [k] : [], { nperseg: +this.sgSeg.value, overlap: this.sgOv.value, window: this.sgWin.value, fmax: +this.sgFmax.value || 0 });
    if (gen !== this._gen) return;
    if (r.error) { this.sgPlot.image = null; this.sgPlot.draw(); this.sgInfo.textContent = r.error; return; }
    const [rows, cols] = r.S.shape;
    this._sgFull = r.levels.slice();
    this.sgPlot.image = { data: r.S, rows, cols, x0: r.x0, y0: r.y0, w: r.width, h: r.height, levels: r.levels.slice(), cmap: this.cmap() };
    this.sgPlot.ownX = r.xrange.slice(); this.sgPlot.xAuto = false;
    this.sgPlot.axes[0].range = r.yrange.slice();
    this.sgPlot.draw();
    this.drawColorbar();
    this.sgInfo.textContent = r.info;
  }

  // ---- histogram
  buildHistogram(A) {
    const s = this.schedule;
    this.hiBins = select(A.hist_bins, "Auto", s);
    this.hiDensity = checkbox("Normalize (probability density)", false, s);
    this.hiFit = checkbox("Normal fit", true, s);
    const area = h("div", { class: "tool-plot" });
    this.hiInfo = h("div", { class: "tool-info" });
    this.pages.histogram.append(this.bar("Bins", this.hiBins, this.hiDensity, this.hiFit), area, this.hiInfo);
    this.hiPlot = this.plot(area, { boxZoom: true, cursor: false, legendPos: "tr" });
  }
  async updHistogram(gen) {
    const r = await this.call("histogram", this.selected(), { bins: this.hiBins.value, density: this.hiDensity.input.checked, normal_fit: this.hiFit.input.checked });
    if (gen !== this._gen) return;
    const series = [];
    for (const c of r.curves) {
      const k = this.keys.find((x) => `${x[0]}:${x[1]}` === c.key);
      const color = this.color(k);
      series.push({ x: c.edges, y: c.counts, type: "step", color, fill: withAlpha(color, 0.24), width: 1.5, name: c.label, sorted: false });
      if (c.fit_x) series.push({ x: c.fit_x, y: c.fit_y, color, width: 2, dash: true, legend: false });
    }
    this.hiPlot.series = series;
    this.hiPlot.opts.xlabel = r.xlabel;
    this.hiPlot.axes[0].label = r.ylabel;
    this.hiPlot.fitAll();
    this.hiInfo.textContent = r.info;
  }

  // ---- correlation
  buildCorrelation() {
    const s = this.schedule;
    this.coWrap = h("div", { class: "table-wrap", style: { flex: "none", maxHeight: "40%" } });
    this.caSel = h("select", { onchange: s }); this.cbSel = h("select", { onchange: s });
    this.coLag = numInput(2, { min: 0.001, step: "any", width: 70, onchange: s });
    const area = h("div", { class: "tool-plot" });
    this.coInfo = h("div", { class: "tool-info" });
    this.pages.correlation.append(
      h("div", { class: "tool-row" }, h("b", {}, "Correlation matrix"), h("span", { class: "muted" }, " (Pearson r, on a common time grid over the overlap; blue = move together, red = move opposite)")),
      this.coWrap, this.bar(h("b", {}, "Cross-correlation"), "A", this.caSel, "B", this.cbSel, "Max lag ± (s)", this.coLag), area, this.coInfo);
    this.coPlot = this.plot(area, { boxZoom: true, xlabel: "Lag (s)", cursor: false, legend: false });
    this.coPlot.axes[0].label = "Correlation r";
  }
  async updCorrelation(gen) {
    const keys = this.selected();
    const r = await this.call("correlation", keys, { a: Math.max(0, this.caSel.selectedIndex), b: Math.max(0, this.cbSel.selectedIndex), max_lag: +this.coLag.value || 2 });
    if (gen !== this._gen) return;
    const [pos, mid, neg] = this.app.C.diverging[this.app.dark ? "dark" : "light"];
    const blend = (a, b, f) => { const pa = parseInt(a.slice(1), 16), pb = parseInt(b.slice(1), 16); const c = [16, 8, 0].map((s) => Math.round(((pa >> s) & 255) * (1 - f) + ((pb >> s) & 255) * f)); return `rgb(${c.join(",")})`; };
    const tbl = h("table", { class: "grid" }, h("thead", {}, h("tr", {}, h("th", {}, ""), r.labels.map((l) => h("th", {}, l)))));
    const tb = h("tbody");
    r.matrix.forEach((row, i) => tb.appendChild(h("tr", {}, h("td", {}, r.labels[i]), row.map((v, j) => {
      const fin = Number.isFinite(v);
      return h("td", { style: fin ? { background: blend(mid, v >= 0 ? pos : neg, Math.abs(v) * 0.85), color: Math.abs(v) > 0.6 ? "#fff" : "", textAlign: "center" } : { textAlign: "center" } }, r.cells[i][j]);
    }))));
    tbl.appendChild(tb);
    this.coWrap.innerHTML = "";
    this.coWrap.appendChild(keys.length ? tbl : h("div", { class: "muted" }, "Tick signals on the left."));
    const x = r.xcorr;
    this.coInfo.textContent = x.info;
    const th = this.app.theme;
    this.coPlot.series = x.x ? [{ x: x.x, y: x.r, color: th.series[0], width: 2 }] : [];
    this.coPlot.vlines = x.x ? [{ x: 0, color: th.fg2, dash: true }, ...(x.marker !== null ? [{ x: x.marker, color: th.series[1], width: 1.5 }] : [])] : [];
    this.coPlot.fitAll();
    if (x.yrange) { this.coPlot.axes[0].range = x.yrange.slice(); this.coPlot.draw(); }
  }

  // ---- rolling
  buildRolling(A) {
    const s = this.schedule;
    this.roSel = h("select", { onchange: s });
    this.roWin = numInput(1, { min: 0.001, step: "any", width: 70, onchange: s });
    this.roWin.title = "Centered time window (s)";
    this.roChecks = Object.fromEntries(A.rolling_stats.map((st) => [st, checkbox(st === "rms" ? "RMS" : st[0].toUpperCase() + st.slice(1), st === "mean" || st === "std", s)]));
    this.roOrig = checkbox("Show original", true, s);
    const add = h("button", { title: "Creates derived signals (rolling_mean(...), ...) and plots them in a new graph", onclick: () => this.toGraphs("rolling", this.pick(this.roSel), { window: +this.roWin.value, stats: this.roStats() }) }, "Add checked to graphs");
    const area = h("div", { class: "tool-plot" });
    this.pages.rolling.append(this.bar("Signal", this.roSel, "Window (s)", this.roWin, ...Object.values(this.roChecks), this.roOrig, h("span", { class: "grow" }), add), area);
    this.roPlot = this.plot(area, { boxZoom: true, xlabel: "Time (s)", cursor: false, legendPos: "tr" });
  }
  roStats() { return Object.entries(this.roChecks).filter(([, c]) => c.input.checked).map(([k]) => k); }
  async updRolling(gen) {
    const k = this.pick(this.roSel);
    const r = await this.call("rolling", k ? [k] : [], { window: +this.roWin.value || 1, stats: this.roStats() });
    if (gen !== this._gen) return;
    const th = this.app.theme, order = Object.keys(this.roChecks);
    const series = [];
    if (r.t && this.roOrig.input.checked) series.push({ x: r.t, y: r.y, color: withAlpha(th.fg2, 0.45).replace(/^rgba/, "rgba"), width: 1, name: `${k[1]} (original)` });
    for (const c of r.curves || []) series.push({ x: r.t, y: c.y, color: th.series[order.indexOf(c.stat) % th.series.length], width: 2, name: c.name });
    this.roPlot.series = series;
    this.roPlot.axes[0].label = r.unit || "";
    this.roPlot.fitAll();
  }

  // ---- filter
  buildFilter() {
    const s = this.schedule;
    this.fiSel = h("select", { onchange: s });
    this.fiKind = select(this.app.C.filter_kinds.map(([t, k]) => [k, t]), "lowpass", () => { this.fiBand(); s(); });
    this.fiF1 = numInput(5, { min: 0.0001, step: "any", width: 80, onchange: s });
    this.fiF2 = numInput(10, { min: 0.0001, step: "any", width: 80, onchange: s });
    this.fiTo = h("span", {}, "to");
    const add = h("button", { title: "Creates a derived signal (fft_lowpass(...), ...) and plots it", onclick: () => this.toGraphs("filter", this.pick(this.fiSel), this.fiOpts()) }, "Add filtered signal to graphs");
    const a1 = h("div", { class: "tool-plot" }), a2 = h("div", { class: "tool-plot" });
    this.fiInfo = h("div", { class: "tool-info" });
    this.pages.filter.append(this.bar("Signal", this.fiSel, this.fiKind, "Cutoff (Hz)", this.fiF1, this.fiTo, this.fiF2, h("span", { class: "grow" }), add), a1, a2, this.fiInfo);
    this.fiPlot = this.plot(a1, { boxZoom: true, xlabel: "Time (s)", cursor: false, legendPos: "tr" });
    this.fsPlot = this.plot(a2, { boxZoom: true, xlog: true, xlabel: "Frequency (Hz)", cursor: false, legendPos: "tr" });
    this.fsPlot.axes[0].label = "Amplitude (dB)";
    this.fiBand();
  }
  fiBand() { const band = ["bandpass", "bandstop"].includes(this.fiKind.value); this.fiF2.style.display = this.fiTo.style.display = band ? "" : "none"; }
  fiOpts() { return { kind: this.fiKind.value, f1: +this.fiF1.value || 5, f2: +this.fiF2.value || 10 }; }
  async updFilter(gen) {
    const k = this.pick(this.fiSel);
    const r = await this.call("filter", k ? [k] : [], this.fiOpts());
    if (gen !== this._gen) return;
    const th = this.app.theme, dim = withAlpha(th.fg2, 0.45);
    if (!r.t) { this.fiPlot.series = []; this.fsPlot.series = []; this.fiPlot.draw(); this.fsPlot.draw(); this.fiInfo.textContent = r.error || ""; return; }
    this.fiPlot.series = [{ x: r.t, y: r.y, color: dim, width: 1, name: "original" }, { x: r.t, y: r.yf, color: th.series[0], width: 2, name: "filtered" }];
    this.fiPlot.axes[0].label = r.unit || "";
    this.fiPlot.fitAll();
    if (r.error) { this.fsPlot.series = []; this.fsPlot.draw(); this.fiInfo.textContent = r.error; return; }
    this.fsPlot.series = r.spectra.map(([name, f, dB], i) => ({ x: f, y: dB, color: i ? th.series[0] : dim, width: i ? 1.5 : 1, name }));
    this.fsPlot.vlines = r.cutoffs.map((fc) => ({ x: fc, color: th.series[1], width: 1.5, dash: true }));
    this.fsPlot.fitAll();
    this.fsPlot.axes[0].range = r.yrange.slice();
    this.fsPlot.draw();
    this.fiInfo.textContent = r.info;
  }

  async toGraphs(tab, k, opts) {
    if (!k) return;
    const items = await py("analysis_derived", { tab, key: [k[0], k[1], this.unwrap.input.checked], opts });
    if (!items.length) return;
    const ds = this.app.ds.get(k[0]);
    const ids = this.app.sameFormat(ds).map((d) => d.id);
    try {
      for (const [name, expr] of items) await this.app.setDerived(ids, name, expr);
    } catch (e) { alertBox("Derived signal", e.message); return; }
    const title = tab === "rolling" ? `${k[1]} rolling ${opts.window} s` : `${k[1]} ${opts.kind}`;
    await this.app.addSeries([[k[0], k[1]], ...items.map(([n]) => [k[0], n])], null, title, false);
    toast(`Added ${items.map(([n]) => n).join(", ")}`);
  }
}

// ---------------------------------------------------------------------------------------------
// Roll / tab fit
// ---------------------------------------------------------------------------------------------
class RollFitWindow extends Tool {
  constructor(app) {
    super(app, "Roll / tab fit", { width: 1280, height: 860 }, "roll");
    this.R = null;
    this.win.body.appendChild(h("div", { class: "status-line" }, "Loading scipy for the fit (first time only)…"));
    this.init();
  }
  async init() {
    const C = (this.C = await py("roll_constants", {}, { needs: "scipy" }));
    const pick = await py("roll_pick", { cropped: !!this.app.crop }, { needs: "scipy" });
    this.win.body.innerHTML = "";
    this.fileSel = h("select", { onchange: async () => { this.rangeSel.value = await py("roll_default_range", { id: +this.fileSel.value, cropped: !!this.app.crop }, { needs: "scipy" }); this.refit(); } });
    this.rangeSel = select(C.ranges, pick.range || "all", () => this.refit());
    this.qmin = numInput(50, { min: 0, step: 10, width: 70, onchange: () => this.refit() });
    this.qmin.title = "Rows below this dynamic pressure are left out (tabs do little at low speed)";
    this.status = h("div", { class: "status-line" });
    this.fillFiles(pick.id);
    const btn = (t, tip, fn) => h("button", { title: tip, onclick: fn }, t);
    const bar = h("div", { class: "tool-row" }, "File", this.fileSel, "Rows", this.rangeSel, "Min qbar (Pa)", this.qmin,
      btn("Fit", "Fit again", () => this.refit()), h("span", { class: "grow" }),
      btn("roll_params.h", "Download the C header with the fitted constants for the flight software", () => this.save("header")),
      btn("Report", "Download the text report", () => this.save("report")),
      btn("CSV", "Download the fitted parameters and the per-doublet / per-step points", () => this.save("csv")),
      btn("Copy report", "Copy the report to the clipboard", () => this.save("copy")));
    // plots
    this.grid = h("div", { class: "roll-grid" });
    this.grid.style.gridTemplateRows = C.row_stretch.map((s) => `minmax(${s * 45}px, ${s}fr)`).join(" ");
    this.rp = {};
    for (const [key, row, col, title, xl, yl, span] of C.plots) {
      const cell = h("div", { class: "cell", style: { gridRow: row + 1, gridColumn: `${col + 1} / span ${span}` } });
      this.grid.appendChild(cell);
      const p = this.plot(cell, { title, xlabel: xl, boxZoom: key !== "rate" && key !== "tab", cursor: false, legendPos: "tr" });
      p.axes[0].label = yl;
      p.defaultTitle = title;
      this.rp[key] = p;
    }
    // rate and tab share a time axis
    this.rp.rate.on("xchange", (r) => { this.rp.tab.ownX = r.slice(); this.rp.tab.xAuto = false; this.rp.tab.draw(); });
    this.rp.tab.on("xchange", (r) => { this.rp.rate.ownX = r.slice(); this.rp.rate.xAuto = false; this.rp.rate.draw(); });
    // right side: results, calculator, report
    this.params = h("div", { class: "table-wrap", style: { flex: "none", maxHeight: "40%" } });
    this.cV = numInput(40, { min: 1, step: 1, width: 70 }); this.cD = numInput(2, { step: 0.5, width: 70 });
    this.cW = numInput(360, { step: 30, width: 70 }); this.cRho = numInput(1.15, { min: 0.05, max: 2, step: 0.01, width: 70 });
    this.cRho.title = "Air density for qbar = ½·ρ·V² (set from the data after each fit)";
    for (const i of [this.cV, this.cD, this.cW, this.cRho]) i.addEventListener("input", () => this.calc());
    this.calcOut = h("div", { class: "calc-out" });
    this.reportEl = h("pre", { class: "text-out", style: { flex: 1, maxHeight: "none" } });
    const side = h("div", { class: "tool-left", style: { width: "380px", borderRight: "none", borderLeft: "1px solid var(--border)" } },
      h("div", { class: "side-sub", style: { padding: "6px 10px 0" } }, "Fitted parameters"), this.params,
      h("div", { class: "calc" }, h("div", { class: "side-sub" }, "Calculator"),
        h("div", { class: "hbox" }, "Speed (m/s)", this.cV, "Tab (°)", this.cD), h("div", { class: "hbox" }, "Wanted rate (deg/s)", this.cW, "ρ (kg/m³)", this.cRho), this.calcOut),
      h("details", { style: { padding: "0 10px 8px", display: "flex", flexDirection: "column", minHeight: 0 } }, h("summary", {}, "Report"), this.reportEl));
    this.win.body.append(bar, this.status, h("div", { class: "tool-split" }, h("div", { class: "tool-main" }, this.grid), side));
    this.refit();
  }
  fillFiles(sel) {
    this.fileSel.innerHTML = "";
    for (const d of this.app.ds.values()) if (d.columns.includes("tab_deg")) this.fileSel.appendChild(h("option", { value: d.id, selected: d.id === sel }, d.label));
    if (!this.fileSel.options.length) for (const d of this.app.ds.values()) this.fileSel.appendChild(h("option", { value: d.id }, d.label));
  }
  span() {
    const k = this.rangeSel.value;
    if (k === "crop") return this.app.crop ? this.app.crop.slice() : [null, null];
    if (k === "visible") return this.app.link.range.slice();
    if (k === "ab") return this.app.measure ? [Math.min(this.app.tAB.A, this.app.tAB.B), Math.max(this.app.tAB.A, this.app.tAB.B)] : null;
    return [null, null];
  }
  async refit() {
    const id = +this.fileSel.value;
    const mode = this.rangeSel.value;
    const span = this.span();
    if (mode === "ab" && !span) { this.showError("Turn on the A/B cursors (View ▸ Measure) to fit between them."); return; }
    this.status.textContent = "Fitting… (searching servo delay and lag)";
    await new Promise((r) => setTimeout(r, 20));
    try {
      const r = await py("roll_fit", { id, mode, a: span ? num(span[0]) : null, b: span ? num(span[1]) : null, min_qbar: +this.qmin.value || 0 }, { needs: "scipy" });
      this.R = r;
      this.status.innerHTML = r.status;
      if (Number.isFinite(r.rho)) this.cRho.value = r.rho.toFixed(3);
      this.cV.value = Math.round((r.V[0] + r.V[1]) / 2);
      this.draw();
      this.fillParams();
      this.reportEl.textContent = r.report;
      this.calc();
    } catch (e) {
      this.R = null;
      this.showError(e.message);
    }
  }
  showError(msg) {
    this.status.innerHTML = `<span class="red">${msg.replace(/</g, "&lt;")}</span>`;
    for (const p of Object.values(this.rp || {})) { p.series = []; p.opts.title = p.defaultTitle; p.draw(); }
    if (this.params) this.params.innerHTML = "";
  }
  draw() {
    const th = this.app.theme;
    for (const [key, d] of Object.entries(this.R.plots)) {
      const p = this.rp[key];
      p.opts.title = d.title || p.defaultTitle;
      p.series = d.items.map((it) => {
        const color = it.color === "fg2" ? th.fg2 : th.series[it.color % th.series.length];
        if (it.type === "points") return { x: it.x, y: it.y, type: "scatter", size: 4, color, outline: th.bg, sorted: false, name: it.name };
        return { x: it.x, y: it.y, color, width: it.width, dash: it.dash, name: it.name, sorted: key === "rate" || key === "tab" };
      });
      p.axes[0].range = null;
      p.fitAll();
      if (d.yrange) { p.axes[0].range = d.yrange.slice(); p.draw(); }
    }
  }
  fillParams() {
    const rows = this.R.params;
    const tbl = h("table", { class: "grid" });
    const tb = h("tbody");
    for (const r of rows) tb.appendChild(h("tr", {}, (Array.isArray(r) ? r : Object.values(r)).map((c) => h("td", {}, String(c)))));
    tbl.appendChild(tb);
    this.params.innerHTML = "";
    this.params.appendChild(tbl);
  }
  async calc() {
    if (!this.R) { this.calcOut.innerHTML = ""; return; }
    this.calcOut.innerHTML = await py("roll_calc", { V: +this.cV.value, d: +this.cD.value, want: +this.cW.value, rho: +this.cRho.value }, { needs: "scipy" });
  }
  async save(what) {
    if (!this.R) { toast("Run the fit first."); return; }
    const o = await py("roll_outputs", {}, { needs: "scipy" });
    const base = this.app.ds.get(+this.fileSel.value)?.short || "roll";
    if (what === "header") { download("roll_params.h", o.header, "text/x-c"); toast("Downloaded roll_params.h: copy it to Code/MainSoftware/Main/roll_params.h"); }
    if (what === "report") download(`${base}_roll_fit.txt`, o.report);
    if (what === "copy") { await copyText(o.report); toast("Report copied"); }
    if (what === "csv") { download(`${base}_roll_fit_params.csv`, "﻿" + o.params_csv, "text/csv"); download(`${base}_roll_fit_points.csv`, "﻿" + o.points_csv, "text/csv"); }
  }
  onFiles() { const cur = +this.fileSel?.value; if (this.fileSel) this.fillFiles(cur); }
  onView() {
    this.restyle();
    if (this.R && ["visible", "ab", "crop"].includes(this.rangeSel?.value)) {
      clearTimeout(this._t);
      this._t = setTimeout(() => this.refit(), 600);
    }
  }
  closed() { super.closed(); open.roll = null; }
}

export { fmtNum, textDialog };
