// Small canvas plotting library for the web viewer.
//
// Each series has its own x array (files sampled at different rates overlay without resampling).
// Long sorted series are drawn with per-pixel min/max decimation, so a 100k-point column redraws
// quickly. Plots can share an x range (XLink), have several Y axes (axis 0 on the left, the others
// stacked on the right), log axes, shaded bands, vertical / horizontal lines (optionally draggable),
// scatter markers, step / stem curves, a heatmap image and an equal-aspect mode.

const DPR = () => window.devicePixelRatio || 1;
export const AXIS_W = 64;          // width of one Y axis gutter

// ---------------------------------------------------------------------------------------------
// Number formatting and ticks
// ---------------------------------------------------------------------------------------------
export function niceStep(span, n) {
  const raw = span / Math.max(1, n);
  const p = Math.pow(10, Math.floor(Math.log10(raw)));
  const m = raw / p;
  return (m < 1.5 ? 1 : m < 3.5 ? 2 : m < 7.5 ? 5 : 10) * p;
}

export function fmtTick(v, step) {
  if (v === 0) return "0";
  const a = Math.abs(v);
  if (a >= 1e6 || a < 1e-4) return v.toExponential(Math.max(0, Math.min(6, -Math.floor(Math.log10(step)) + Math.floor(Math.log10(a)))));
  const dec = Math.max(0, Math.min(10, -Math.floor(Math.log10(step) + 1e-9)));
  return v.toFixed(dec);
}

export function fmtNum(v, digits = 6) {
  if (v === null || v === undefined || !Number.isFinite(v)) return "—";
  let s = v.toPrecision(digits);
  if (s.includes("e")) {
    const [m, e] = s.split("e");
    s = (m.includes(".") ? m.replace(/\.?0+$/, "") : m) + "e" + e;
  } else if (s.includes(".")) {
    s = s.replace(/\.?0+$/, "");
  }
  return s;
}

function linTicks(lo, hi, px, minPx = 60) {
  const span = hi - lo;
  if (!(span > 0) || !Number.isFinite(span)) return { ticks: [], step: 1 };
  const step = niceStep(span, Math.max(2, px / minPx));
  const out = [];
  const k0 = Math.ceil(lo / step), k1 = Math.floor(hi / step + 1e-9);
  if (!(k1 - k0 < 500) || !Number.isFinite(k0)) return { ticks: [], step };   // range too small for its magnitude
  for (let k = k0; k <= k1; k++) { const v = k * step; out.push(Math.abs(v) < step * 1e-9 ? 0 : v); }
  return { ticks: out, step };
}

function logTicks(lo, hi) {      // lo, hi are log10 values
  const out = [];
  const d0 = Math.floor(lo), d1 = Math.ceil(hi);
  if (!Number.isFinite(d0) || !Number.isFinite(d1) || d1 - d0 > 400) return out;
  const many = d1 - d0 > 8;
  for (let d = d0; d <= d1; d++) {
    for (const m of many ? [1] : [1, 2, 5]) {
      const v = Math.log10(m) + d;
      if (v >= lo - 1e-9 && v <= hi + 1e-9) out.push({ v, major: m === 1, label: m === 1 ? fmtPow(d) : (d1 - d0 <= 2 ? fmtNum(m * 10 ** d, 3) : "") });
    }
  }
  return out;
}

function fmtPow(d) {
  if (d >= -3 && d <= 4) return fmtNum(10 ** d, 6);
  return "1e" + d;
}

// first index with x[i] >= v (x sorted ascending, NaNs not expected in time arrays)
export function lowerBound(x, v) {
  let lo = 0, hi = x.length;
  while (lo < hi) {
    const m = (lo + hi) >> 1;
    if (x[m] < v) lo = m + 1; else hi = m;
  }
  return lo;
}

// ---------------------------------------------------------------------------------------------
// Shared x range of linked plots, with a view history for Back / Forward
// ---------------------------------------------------------------------------------------------
export class XLink {
  constructor() {
    this.range = [0, 1];
    this.plots = new Set();
    this.listeners = [];
    this.history = [];
    this.future = [];
    this._raf = 0;
  }
  set(a, b, { record = true } = {}) {
    if (!(b > a)) { const c = (a + b) / 2 || 0; a = c - 0.5; b = c + 0.5; }
    if (record) {
      const last = this.history[this.history.length - 1];
      if (!last || Math.abs(last[0] - this.range[0]) + Math.abs(last[1] - this.range[1]) > 0) {
        this.history.push(this.range.slice());
        if (this.history.length > 100) this.history.shift();
      }
      this.future = [];
    }
    this.range = [a, b];
    this.redraw();
    for (const f of this.listeners) f(this.range);
  }
  back() {
    if (!this.history.length) return;
    this.future.push(this.range.slice());
    this.set(...this.history.pop(), { record: false });
  }
  forward() {
    if (!this.future.length) return;
    this.history.push(this.range.slice());
    this.set(...this.future.pop(), { record: false });
  }
  redraw() {
    if (this._raf) return;
    this._raf = requestAnimationFrame(() => {
      this._raf = 0;
      for (const p of this.plots) p.draw();
    });
  }
}

// ---------------------------------------------------------------------------------------------
// Colormaps for heatmaps
// ---------------------------------------------------------------------------------------------
function hexRgb(h) {
  const n = parseInt(h.slice(1), 16);
  return [(n >> 16) & 255, (n >> 8) & 255, n & 255];
}
export function makeCmap(stops, n = 256) {
  const rgb = stops.map(hexRgb);
  const out = new Uint8ClampedArray(n * 3);
  for (let i = 0; i < n; i++) {
    const f = (i / (n - 1)) * (rgb.length - 1);
    const k = Math.min(rgb.length - 2, Math.floor(f)), u = f - k;
    for (let c = 0; c < 3; c++) out[i * 3 + c] = rgb[k][c] * (1 - u) + rgb[k + 1][c] * u;
  }
  return out;
}

export function withAlpha(color, a) {
  const [r, g, b] = hexRgb(color);
  return `rgba(${r},${g},${b},${a})`;
}

// ---------------------------------------------------------------------------------------------
// Plot
// ---------------------------------------------------------------------------------------------
export class Plot {
  constructor(parent, opts = {}) {
    this.opts = Object.assign({
      title: "", xlabel: "", theme: null, link: null, xlog: false, equal: false, legend: true,
      mode: "pan", boxZoom: false, rightReserve: null, showX: true, cursor: true, legendPos: "tl",
      panY: true,
    }, opts);
    this.el = document.createElement("div");
    this.el.className = "plot";
    this.canvas = document.createElement("canvas");
    this.el.appendChild(this.canvas);
    parent.appendChild(this.el);
    this.ctx = this.canvas.getContext("2d");
    this.series = [];
    this.axes = [{ label: "", log: false, range: null }];
    this.bands = [];
    this.vlines = [];
    this.hlines = [];
    this.texts = [];
    this.image = null;
    this.ownX = [0, 1];
    this.xAuto = true;
    this.yRange = null;           // second axis for boxZoom / equal plots: [lo, hi] when not auto
    this.hoverX = null;
    this.hoverPx = null;
    this.cursorX = null;          // shared crosshair position (set by the app)
    this.handlers = {};
    this.w = 10; this.h = 10;
    if (this.opts.link) this.opts.link.plots.add(this);
    this._bind();
    this._ro = new ResizeObserver(() => this._resize());
    this._ro.observe(this.el);
  }

  on(name, fn) { this.handlers[name] = fn; return this; }
  emit(name, ...a) { const f = this.handlers[name]; return f ? f(...a) : undefined; }

  destroy() {
    this._ro.disconnect();
    if (this.opts.link) this.opts.link.plots.delete(this);
    this.el.remove();
  }

  _resize() {
    const r = this.el.getBoundingClientRect();
    const d = DPR();
    this.w = Math.max(10, r.width); this.h = Math.max(10, r.height);
    this.canvas.width = Math.round(this.w * d);
    this.canvas.height = Math.round(this.h * d);
    this.canvas.style.width = this.w + "px";
    this.canvas.style.height = this.h + "px";
    this.draw();
  }

  // ---- ranges --------------------------------------------------------------------------
  get xrange() { return this.opts.link ? this.opts.link.range : this.ownX; }
  setX(a, b, record = true) {
    if (this.opts.link) this.opts.link.set(a, b, { record });
    else { this.ownX = [a, b]; this.xAuto = false; this.draw(); this.emit("xchange", this.ownX); }
  }
  layout() {
    const nRight = Math.max(this.axes.length - 1, this.opts.rightReserve ?? 0);
    const top = this.opts.title ? 20 : 8;
    const bottom = this.opts.showX ? (this.opts.xlabel ? 34 : 22) : 6;
    const left = AXIS_W;
    const right = nRight > 0 ? nRight * AXIS_W : 12;
    return { left, top, right: this.w - right, bottom: this.h - bottom, nRight };
  }
  _xt(v) { return this.opts.xlog ? (v > 0 ? Math.log10(v) : NaN) : v; }
  _yt(ax, v) { return this.axes[ax].log ? (v > 0 ? Math.log10(v) : NaN) : v; }

  // data extents (transformed) of the series on one axis within the visible x range
  dataYRange(ax, xr = null) {
    let lo = Infinity, hi = -Infinity;
    const [xa, xb] = xr || (this.opts.boxZoom && this.xAuto ? [-Infinity, Infinity] : this.xrange);
    const log = this.axes[ax].log;
    for (const s of this.series) {
      if ((s.axis || 0) !== ax || s.visible === false || s.noAuto) continue;
      const x = s.x, y = s.y;
      if (!y) continue;
      let i0 = 0, i1 = y.length;
      if (s.sorted !== false && x && (s.type || "line") !== "bars" && Number.isFinite(xa) && !this.opts.xlog) {
        i0 = Math.max(0, lowerBound(x, xa) - 1);
        i1 = Math.min(y.length, lowerBound(x, xb) + 1);
      }
      for (let i = i0; i < i1; i++) {
        let v = y[i];
        if (s.sorted === false && x) { const xv = x[i]; if (!(xv >= xa && xv <= xb) && Number.isFinite(xa)) continue; }
        if (log) v = v > 0 ? Math.log10(v) : NaN;
        if (v < lo) lo = v;
        if (v > hi) hi = v;
      }
      if (s.type === "bars" || s.type === "step") { if (!log) { lo = Math.min(lo, 0); } }
    }
    for (const h of this.hlines) if ((h.axis || 0) === ax && h.autoInclude) { lo = Math.min(lo, h.y); hi = Math.max(hi, h.y); }
    if (this.image && ax === 0) { lo = Math.min(lo, this.image.y0); hi = Math.max(hi, this.image.y0 + this.image.h); }
    if (!(hi >= lo)) return null;
    return [lo, hi];
  }
  dataXRange() {
    let lo = Infinity, hi = -Infinity;
    for (const s of this.series) {
      if (s.visible === false || !s.x) continue;
      const x = s.x;
      if (s.sorted !== false) {
        for (let i = 0; i < x.length; i++) { const v = this._xt(x[i]); if (Number.isFinite(v)) { lo = Math.min(lo, v); break; } }
        for (let i = x.length - 1; i >= 0; i--) { const v = this._xt(x[i]); if (Number.isFinite(v)) { hi = Math.max(hi, v); break; } }
      } else {
        for (let i = 0; i < x.length; i++) { const v = this._xt(x[i]); if (v < lo) lo = v; if (v > hi) hi = v; }
      }
    }
    if (this.image) { lo = Math.min(lo, this.image.x0); hi = Math.max(hi, this.image.x0 + this.image.w); }
    return hi >= lo ? [lo, hi] : null;
  }
  // the y range drawn on an axis (transformed)
  yrangeOf(ax) {
    const a = this.axes[ax];
    if (a.range) return a.range;
    const r = this.dataYRange(ax);
    if (!r) return a.log ? [0, 1] : [0, 1];
    let [lo, hi] = r;
    if (hi === lo) { const d = Math.abs(lo) * 0.05 || 0.5; lo -= d; hi += d; }
    const pad = (hi - lo) * 0.05;
    return [lo - pad, hi + pad];
  }
  autoX() {
    const r = this.dataXRange();
    if (!r) return;
    this.xAuto = true;
    if (this.opts.link) this.opts.link.set(r[0], r[1]);
    else { this.ownX = r; this.draw(); }
  }
  autoY() { for (const a of this.axes) a.range = null; this.draw(); this.emit("ychange"); }
  fitAll() {
    for (const a of this.axes) a.range = null;
    if (!this.opts.link) { const r = this.dataXRange(); if (r) { this.ownX = r; } this.xAuto = true; }
    this.draw();
  }

  // equal aspect: widen x or y so one unit is the same length on both
  _equalize(L, xr, yr) {
    const pw = L.right - L.left, ph = L.bottom - L.top;
    const sx = (xr[1] - xr[0]) / pw, sy = (yr[1] - yr[0]) / ph;
    if (sx > sy) { const c = (yr[0] + yr[1]) / 2, h = sx * ph / 2; yr = [c - h, c + h]; }
    else { const c = (xr[0] + xr[1]) / 2, w = sy * pw / 2; xr = [c - w, c + w]; }
    return [xr, yr];
  }

  // pixel transforms for the current frame
  _frame() {
    const L = this.layout();
    let xr = this.xrange.slice();
    if (!this.opts.link && this.xAuto) {
      const r = this.dataXRange();
      if (r) { const p = (r[1] - r[0]) * 0.03 || 0.5; xr = [r[0] - p, r[1] + p]; this.ownX = xr; }
    }
    if (this.opts.xlog && this.opts.link) xr = xr.map((v) => Math.log10(Math.max(v, 1e-12)));
    const yrs = this.axes.map((_, i) => this.yrangeOf(i));
    if (this.opts.equal && yrs.length) {
      [xr, yrs[0]] = this._equalize(L, xr, yrs[0]);
    }
    const sx = (L.right - L.left) / (xr[1] - xr[0] || 1);
    const F = {
      L, xr, yrs,
      X: (v) => L.left + (v - xr[0]) * sx,
      Y: (ax, v) => { const yr = yrs[ax]; return L.bottom - (v - yr[0]) * (L.bottom - L.top) / (yr[1] - yr[0] || 1); },
      invX: (px) => xr[0] + (px - L.left) / sx,
      invY: (ax, py) => { const yr = yrs[ax]; return yr[0] + (L.bottom - py) * (yr[1] - yr[0]) / (L.bottom - L.top); },
    };
    this.F = F;
    return F;
  }

  // ---- drawing -------------------------------------------------------------------------
  draw() {
    const ctx = this.ctx, th = this.opts.theme || { bg: "#fff", fg: "#000", fg2: "#555", border: "#ccc", series: ["#2a78d6"] };
    const d = DPR();
    ctx.setTransform(d, 0, 0, d, 0, 0);
    ctx.fillStyle = th.bg;
    ctx.fillRect(0, 0, this.w, this.h);
    const F = this._frame();
    const { L } = F;
    ctx.font = "11px system-ui, sans-serif";

    // bands (state shading) behind everything
    ctx.save();
    ctx.beginPath(); ctx.rect(L.left, L.top, L.right - L.left, L.bottom - L.top); ctx.clip();
    for (const b of this.bands) {
      const x0 = F.X(this._xt(b.x0)), x1 = F.X(this._xt(b.x1));
      ctx.fillStyle = b.color;
      ctx.fillRect(Math.max(L.left, x0), L.top, Math.min(L.right, x1) - Math.max(L.left, x0), L.bottom - L.top);
    }
    if (this.image) this._drawImage(F);
    ctx.restore();

    // grid + axes
    const xt = this.opts.xlog ? logTicks(F.xr[0], F.xr[1]).map((t) => ({ v: t.v, label: t.label, major: t.major }))
      : (() => { const r = linTicks(F.xr[0], F.xr[1], L.right - L.left, 80); return r.ticks.map((v) => ({ v, label: fmtTick(v, r.step), major: true })); })();
    ctx.strokeStyle = th.border;
    ctx.lineWidth = 1;
    ctx.globalAlpha = this.image ? 0 : 0.7;
    ctx.beginPath();
    for (const t of xt) { const x = Math.round(F.X(t.v)) + 0.5; if (x >= L.left && x <= L.right) { ctx.moveTo(x, L.top); ctx.lineTo(x, L.bottom); } }
    const y0t = this._yTicks(F, 0);
    for (const t of y0t) { const y = Math.round(F.Y(0, t.v)) + 0.5; if (y >= L.top && y <= L.bottom) { ctx.moveTo(L.left, y); ctx.lineTo(L.right, y); } }
    ctx.stroke();
    ctx.globalAlpha = 1;
    ctx.strokeRect(L.left + 0.5, L.top + 0.5, L.right - L.left, L.bottom - L.top);

    ctx.fillStyle = th.fg2;
    if (this.opts.showX) {
      ctx.textAlign = "center"; ctx.textBaseline = "top";
      let lastR = -1e9;
      for (const t of xt) {
        const x = F.X(t.v);
        if (x < L.left - 1 || x > L.right + 1 || !t.label) continue;
        const w = ctx.measureText(t.label).width;
        if (x - w / 2 < lastR + 6) continue;
        ctx.fillText(t.label, x, L.bottom + 4);
        lastR = x + w / 2;
      }
      if (this.opts.xlabel) { ctx.fillText(this.opts.xlabel, (L.left + L.right) / 2, L.bottom + 19); }
    }
    for (let ax = 0; ax < this.axes.length; ax++) this._drawYAxis(F, ax, ax === 0 ? y0t : this._yTicks(F, ax));
    if (this.opts.title) {
      ctx.fillStyle = th.fg; ctx.textAlign = "left"; ctx.textBaseline = "top";
      ctx.font = "600 12px system-ui, sans-serif";
      ctx.fillText(this.opts.title, L.left + 2, 4);
      ctx.font = "11px system-ui, sans-serif";
    }

    // data
    ctx.save();
    ctx.beginPath(); ctx.rect(L.left, L.top, L.right - L.left, L.bottom - L.top); ctx.clip();
    for (const h of this.hlines) {
      if ((h.axis || 0) >= this.axes.length) continue;
      const y = F.Y(h.axis || 0, this._yt(h.axis || 0, h.y));
      ctx.strokeStyle = h.color || th.fg2; ctx.lineWidth = h.width || 1;
      ctx.setLineDash(h.dash ? [5, 4] : []);
      ctx.beginPath(); ctx.moveTo(L.left, y); ctx.lineTo(L.right, y); ctx.stroke();
    }
    ctx.setLineDash([]);
    for (const s of this.series) if (s.visible !== false && s.y && (s.axis || 0) < this.axes.length) this._drawSeries(F, s, th);
    for (const v of this.vlines) {
      const x = F.X(this._xt(v.x));
      if (!(x >= L.left - 2 && x <= L.right + 2)) continue;
      ctx.strokeStyle = v.color || th.fg2; ctx.lineWidth = v.width || 1;
      ctx.setLineDash(v.dash ? [5, 4] : []);
      ctx.beginPath(); ctx.moveTo(Math.round(x) + 0.5, L.top); ctx.lineTo(Math.round(x) + 0.5, L.bottom); ctx.stroke();
      ctx.setLineDash([]);
      if (v.label) {
        ctx.fillStyle = v.color || th.fg2; ctx.textAlign = "left"; ctx.textBaseline = "top";
        ctx.font = "600 11px system-ui, sans-serif";
        ctx.fillText(v.label, x + 3, L.top + 2);
        ctx.font = "11px system-ui, sans-serif";
      }
    }
    for (const t of this.texts) {
      ctx.fillStyle = t.color || th.fg; ctx.textAlign = t.align || "left"; ctx.textBaseline = "bottom";
      ctx.fillText(t.text, F.X(this._xt(t.x)) + 4, F.Y(t.axis || 0, this._yt(t.axis || 0, t.y)) - 3);
    }
    // crosshair
    const cx = this.cursorX;
    if (cx !== null && this.opts.cursor && Number.isFinite(cx)) {
      const x = Math.round(F.X(this._xt(cx))) + 0.5;
      ctx.strokeStyle = th.fg2; ctx.globalAlpha = 0.6; ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(x, L.top); ctx.lineTo(x, L.bottom); ctx.stroke();
      ctx.globalAlpha = 1;
    }
    // drag selection
    if (this._sel) {
      const s = this._sel;
      ctx.fillStyle = withAlpha(th.active || "#2a78d6", 0.15);
      ctx.strokeStyle = th.active || "#2a78d6";
      if (s.box) {
        const x0 = Math.min(s.x0, s.x1), y0 = Math.min(s.y0, s.y1);
        ctx.fillRect(x0, y0, Math.abs(s.x1 - s.x0), Math.abs(s.y1 - s.y0));
        ctx.strokeRect(x0 + 0.5, y0 + 0.5, Math.abs(s.x1 - s.x0), Math.abs(s.y1 - s.y0));
      } else {
        const x0 = Math.min(s.x0, s.x1);
        ctx.fillRect(x0, L.top, Math.abs(s.x1 - s.x0), L.bottom - L.top);
      }
    }
    ctx.restore();
    if (this.opts.legend) this._drawLegend(F, th);
    this.emit("drawn", F);
  }

  _yTicks(F, ax) {
    const yr = F.yrs[ax], L = F.L;
    if (this.axes[ax].ticks) return this.axes[ax].ticks.map(([v, label]) => ({ v, label, major: true }));
    if (this.axes[ax].log) return logTicks(yr[0], yr[1]);
    const r = linTicks(yr[0], yr[1], L.bottom - L.top, 34);
    return r.ticks.map((v) => ({ v, label: fmtTick(v, r.step), major: true }));
  }

  _drawYAxis(F, ax, ticks) {
    const ctx = this.ctx, L = F.L, th = this.opts.theme || {};
    const a = this.axes[ax];
    const right = ax > 0;
    const xBase = right ? L.right + (ax - 1) * AXIS_W : L.left;
    ctx.strokeStyle = a.color || th.border;
    if (right) { ctx.beginPath(); ctx.moveTo(xBase + 0.5 + (ax > 1 ? 0 : 0), L.top); ctx.lineTo(xBase + 0.5, L.bottom); ctx.stroke(); }
    ctx.fillStyle = a.color || th.fg2;
    ctx.textBaseline = "middle";
    ctx.textAlign = right ? "left" : "right";
    let last = -1e9;
    for (const t of ticks) {
      const y = F.Y(ax, t.v);
      if (y < L.top - 1 || y > L.bottom + 1 || !t.label) continue;
      if (Math.abs(y - last) < 13) continue;
      last = y;
      let s = t.label;
      while (s.length > 2 && ctx.measureText(s).width > AXIS_W - 22) s = s.slice(0, -1);
      ctx.fillText(s, right ? xBase + 5 : xBase - 5, y);
    }
    if (a.label) {
      ctx.save();
      ctx.translate(right ? xBase + AXIS_W - 7 : 7, (L.top + L.bottom) / 2);
      ctx.rotate(right ? Math.PI / 2 : -Math.PI / 2);
      ctx.textAlign = "center"; ctx.textBaseline = "middle";
      let s = a.label;
      const maxw = L.bottom - L.top - 4;
      while (s.length > 3 && ctx.measureText(s).width > maxw) s = s.slice(0, -2) + "…";
      ctx.fillText(s, 0, 0);
      ctx.restore();
    }
  }

  _drawSeries(F, s, th) {
    const ctx = this.ctx, L = F.L;
    const ax = s.axis || 0;
    const x = s.x, y = s.y, n = y.length;
    const color = s.color || th.series[0];
    const type = s.type || "line";
    const xlog = this.opts.xlog, ylog = this.axes[ax].log;
    const X = (v) => F.X(xlog ? (v > 0 ? Math.log10(v) : NaN) : v);
    const Y = (v) => F.Y(ax, ylog ? (v > 0 ? Math.log10(v) : NaN) : v);
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = s.width ?? 1.5;
    ctx.setLineDash(s.dash ? (s.dash === true ? [6, 4] : s.dash) : []);
    ctx.lineJoin = "round";
    if (type === "scatter") {
      const r = s.size ?? 3;
      const step = n > 60000 ? Math.ceil(n / 60000) : 1;
      for (let i = 0; i < n; i += step) {
        const px = X(x[i]), py = Y(y[i]);
        if (!Number.isFinite(px) || !Number.isFinite(py)) continue;
        if (s.colors) ctx.fillStyle = s.colors[i];
        if (s.symbol === "s") ctx.fillRect(px - r, py - r, 2 * r, 2 * r);
        else if (s.symbol === "+") { ctx.beginPath(); ctx.moveTo(px - r, py); ctx.lineTo(px + r, py); ctx.moveTo(px, py - r); ctx.lineTo(px, py + r); ctx.stroke(); }
        else { ctx.beginPath(); ctx.arc(px, py, r, 0, 2 * Math.PI); ctx.fill(); }
        if (s.outline) { ctx.strokeStyle = s.outline; ctx.lineWidth = 1; if (s.symbol === "s") ctx.strokeRect(px - r, py - r, 2 * r, 2 * r); else { ctx.beginPath(); ctx.arc(px, py, r, 0, 2 * Math.PI); ctx.stroke(); } }
      }
      return;
    }
    if (type === "step") {          // histogram: x = edges (n + 1), y = counts (n)
      ctx.beginPath();
      let started = false;
      const base = Y(ylog ? 10 ** F.yrs[ax][0] : 0);
      for (let i = 0; i < n; i++) {
        const xa = X(x[i]), xb = X(x[i + 1]), py = Y(y[i]);
        if (!Number.isFinite(py)) continue;
        if (!started) { ctx.moveTo(xa, base); started = true; }
        ctx.lineTo(xa, py); ctx.lineTo(xb, py);
      }
      if (started) ctx.lineTo(X(x[n]), base);
      if (s.fill) { ctx.fillStyle = s.fill; ctx.fill(); }
      ctx.stroke();
      return;
    }
    // lines: decimate sorted series to min/max per pixel column
    let i0 = 0, i1 = n;
    const sorted = s.sorted !== false && !xlog;
    if (sorted) {
      i0 = Math.max(0, lowerBound(x, F.xr[0]) - 1);
      i1 = Math.min(n, lowerBound(x, F.xr[1]) + 2);
    }
    const count = i1 - i0;
    ctx.beginPath();
    if (sorted && count > 3 * (L.right - L.left)) {
      let col = null, mn = 0, mx = 0, first = 0, lastv = 0, pen = false;
      const flush = () => {
        if (col === null) return;
        if (!pen) { ctx.moveTo(col, first); pen = true; } else ctx.lineTo(col, first);
        ctx.lineTo(col, mn); ctx.lineTo(col, mx); ctx.lineTo(col, lastv);
      };
      for (let i = i0; i < i1; i++) {
        const py = Y(y[i]);
        if (!Number.isFinite(py)) { flush(); col = null; if (s.breakNaN !== false) pen = false; continue; }
        const c = Math.round(X(x[i]));
        if (c !== col) {
          flush();
          col = c; mn = mx = first = lastv = py;
        } else {
          if (py < mn) mn = py;
          if (py > mx) mx = py;
          lastv = py;
        }
      }
      flush();
    } else {
      let pen = false;
      for (let i = i0; i < i1; i++) {
        const px = X(x[i]), py = Y(y[i]);
        if (!Number.isFinite(px) || !Number.isFinite(py)) { pen = false; continue; }
        if (!pen) { ctx.moveTo(px, py); pen = true; } else ctx.lineTo(px, py);
      }
    }
    ctx.stroke();
    ctx.setLineDash([]);
    if (s.markers) {
      const r = 3;
      for (let i = i0; i < i1; i++) {
        const px = X(x[i]), py = Y(y[i]);
        if (Number.isFinite(px) && Number.isFinite(py)) { ctx.beginPath(); ctx.arc(px, py, r, 0, 2 * Math.PI); ctx.fill(); }
      }
    }
  }

  _drawImage(F) {
    const im = this.image;
    if (!im._canvas || im._levels !== im.levels.join() || im._cmap !== im.cmap) {
      // rows = x (time slices), cols = y (frequency) like the desktop S[frame, freq]
      const c = document.createElement("canvas");
      c.width = im.rows; c.height = im.cols;
      const g = c.getContext("2d");
      const img = g.createImageData(im.rows, im.cols);
      const [lo, hi] = im.levels;
      const cm = im.cmap, n = cm.length / 3;
      for (let r = 0; r < im.rows; r++) {
        for (let k = 0; k < im.cols; k++) {
          const v = im.data[r * im.cols + k];
          let f = (v - lo) / (hi - lo || 1);
          f = f < 0 ? 0 : f > 1 ? 1 : f;
          const ci = Math.round(f * (n - 1)) * 3;
          const p = ((im.cols - 1 - k) * im.rows + r) * 4;
          img.data[p] = cm[ci]; img.data[p + 1] = cm[ci + 1]; img.data[p + 2] = cm[ci + 2]; img.data[p + 3] = 255;
        }
      }
      g.putImageData(img, 0, 0);
      im._canvas = c; im._levels = im.levels.join(); im._cmap = im.cmap;
    }
    const x0 = F.X(im.x0), x1 = F.X(im.x0 + im.w), y0 = F.Y(0, im.y0 + im.h), y1 = F.Y(0, im.y0);
    this.ctx.imageSmoothingEnabled = false;
    this.ctx.drawImage(im._canvas, x0, y0, x1 - x0, y1 - y0);
  }

  _drawLegend(F, th) {
    const items = this.series.filter((s) => s.name && s.legend !== false);
    if (!items.length) return;
    const ctx = this.ctx, L = F.L;
    ctx.font = "11px system-ui, sans-serif";
    const w = Math.min(L.right - L.left - 10, Math.max(...items.map((s) => ctx.measureText(s.name).width)) + 34);
    const h = items.length * 15 + 6;
    let x = L.left + 6, y = L.top + 6;
    if (this.opts.legendPos === "tr") x = L.right - w - 6;
    ctx.fillStyle = withAlpha(th.bg.length === 7 ? th.bg : "#ffffff", 0.82);
    ctx.fillRect(x, y, w, h);
    ctx.strokeStyle = th.border; ctx.strokeRect(x + 0.5, y + 0.5, w, h);
    ctx.textAlign = "left"; ctx.textBaseline = "middle";
    items.forEach((s, i) => {
      const yy = y + 10 + i * 15;
      ctx.strokeStyle = s.color; ctx.fillStyle = s.color; ctx.lineWidth = 2;
      ctx.globalAlpha = s.visible === false ? 0.35 : 1;
      if (s.type === "scatter") { ctx.beginPath(); ctx.arc(x + 14, yy, 3, 0, 7); ctx.fill(); }
      else { ctx.setLineDash(s.dash ? [5, 3] : []); ctx.beginPath(); ctx.moveTo(x + 5, yy); ctx.lineTo(x + 23, yy); ctx.stroke(); ctx.setLineDash([]); }
      ctx.fillStyle = th.fg;
      let t = s.name;
      while (t.length > 4 && ctx.measureText(t).width > w - 34) t = t.slice(0, -2) + "…";
      ctx.fillText(t, x + 28, yy);
      ctx.globalAlpha = 1;
    });
  }

  // ---- mouse ---------------------------------------------------------------------------
  _region(px, py) {
    const L = this.layout();
    if (px < L.left && py >= L.top && py <= L.bottom) return { kind: "y", ax: 0 };
    if (px > L.right && py >= L.top && py <= L.bottom) {
      const ax = 1 + Math.floor((px - L.right) / AXIS_W);
      return ax < this.axes.length ? { kind: "y", ax } : { kind: "none" };
    }
    if (py > L.bottom && px >= L.left && px <= L.right) return { kind: "x" };
    if (px >= L.left && px <= L.right && py >= L.top && py <= L.bottom) return { kind: "plot" };
    return { kind: "none" };
  }

  _nearVLine(px) {
    if (!this.F) return null;
    for (const v of this.vlines) {
      if (!v.draggable) continue;
      if (Math.abs(this.F.X(this._xt(v.x)) - px) < 6) return v;
    }
    return null;
  }

  _bind() {
    const c = this.canvas;
    const pos = (e) => { const r = c.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; };
    c.addEventListener("contextmenu", (e) => {
      e.preventDefault();
      const [px, py] = pos(e);
      this.emit("context", e, this.F ? this.F.invX(px) : null, this._region(px, py));
    });
    c.addEventListener("mousedown", (e) => {
      if (e.button !== 0) return;
      const [px, py] = pos(e);
      this.emit("activate");
      const reg = this._region(px, py);
      const v = reg.kind === "plot" ? this._nearVLine(px) : null;
      if (v) { this._drag = { kind: "vline", v }; e.preventDefault(); return; }
      const F = this.F || this._frame();
      const mode = this.opts.mode;
      if (reg.kind === "plot" && (mode === "zoom" || mode === "crop" || e.shiftKey && mode === "pan")) {
        this._sel = { x0: px, x1: px, y0: py, y1: py, box: this.opts.boxZoom && mode === "zoom", mode: mode === "pan" ? "zoom" : mode };
      } else if (reg.kind === "plot" || reg.kind === "x" || reg.kind === "y") {
        this._drag = { kind: "pan", reg, px, py, xr: F.xr.slice(), yrs: F.yrs.map((r) => r.slice()), F };
      }
      e.preventDefault();
      const move = (ev) => this._onDrag(ev, pos(ev));
      const up = (ev) => {
        window.removeEventListener("mousemove", move);
        window.removeEventListener("mouseup", up);
        this._onUp(ev, pos(ev));
      };
      window.addEventListener("mousemove", move);
      window.addEventListener("mouseup", up);
    });
    c.addEventListener("mousemove", (e) => {
      const [px, py] = pos(e);
      if (!this.F) return;
      const reg = this._region(px, py);
      c.style.cursor = this._nearVLine(px) && reg.kind === "plot" ? "ew-resize" : reg.kind === "plot" && this.opts.mode !== "pan" ? "crosshair" : "default";
      const x = this.F.invX(px);
      const xv = this.opts.xlog ? 10 ** x : x;
      this.hoverPx = [px, py];
      this.emit("hover", reg.kind === "plot" ? xv : null, reg.kind === "plot" ? this.axes.map((_, i) => this.F.invY(i, py)) : null, px, py);
    });
    c.addEventListener("mouseleave", () => { this.hoverPx = null; this.emit("hover", null, null); });
    c.addEventListener("dblclick", (e) => {
      const [px, py] = pos(e);
      const reg = this._region(px, py);
      if (this.emit("dblclick", reg) === false) return;
      if (reg.kind === "y") { this.axes[reg.ax].range = null; this.draw(); }
      else if (this.opts.link) this.autoY();
      else this.fitAll();
    });
    c.addEventListener("wheel", (e) => {
      if (this.emit("wheel", e) === false) return;
      e.preventDefault();
      const [px, py] = pos(e);
      const F = this.F || this._frame();
      const reg = this._region(px, py);
      const k = Math.exp(Math.sign(e.deltaY) * Math.min(Math.abs(e.deltaY), 120) / 400);
      const zoomY = (ax) => {
        const yr = F.yrs[ax], c0 = F.invY(ax, py);
        this.axes[ax].range = [c0 - (c0 - yr[0]) * k, c0 + (yr[1] - c0) * k];
      };
      if (reg.kind === "y") { zoomY(reg.ax); this.draw(); return; }
      if (reg.kind !== "plot" && reg.kind !== "x") return;
      if (e.shiftKey && reg.kind === "plot") { this.axes.forEach((_, i) => zoomY(i)); this.draw(); return; }
      const c0 = F.invX(px);
      let a = c0 - (c0 - F.xr[0]) * k, b = c0 + (F.xr[1] - c0) * k;
      if (this.opts.boxZoom || this.opts.equal) { if (reg.kind === "plot") this.axes.forEach((_, i) => zoomY(i)); }
      if (this.opts.xlog && this.opts.link) { a = 10 ** a; b = 10 ** b; }
      this.setX(a, b, false);
      if (!this.opts.link) this.draw();
    }, { passive: false });
  }

  _onDrag(e, [px, py]) {
    const d = this._drag;
    if (this._sel) { this._sel.x1 = px; this._sel.y1 = py; this.draw(); return; }
    if (!d) return;
    if (d.kind === "vline") {
      const F = this.F;
      let x = F.invX(px);
      if (this.opts.xlog) x = 10 ** x;
      d.v.x = x;
      this.emit("vline", d.v, x);
      this.draw();
      return;
    }
    const F = d.F, L = F.L;
    const dx = (px - d.px) * (d.xr[1] - d.xr[0]) / (L.right - L.left);
    if (d.reg.kind === "y") {
      const yr = d.yrs[d.reg.ax], dy = (py - d.py) * (yr[1] - yr[0]) / (L.bottom - L.top);
      this.axes[d.reg.ax].range = [yr[0] + dy, yr[1] + dy];
      this.draw();
      return;
    }
    if (Math.abs(px - d.px) > 0 || Math.abs(py - d.py) > 0) this._moved = true;
    let a = d.xr[0] - dx, b = d.xr[1] - dx;
    if (this.opts.xlog && this.opts.link) { a = 10 ** a; b = 10 ** b; }
    if (d.reg.kind === "plot" && this.opts.panY && Math.abs(py - d.py) > 2) {
      this.axes.forEach((ax, i) => {
        const yr = d.yrs[i], dy = (py - d.py) * (yr[1] - yr[0]) / (L.bottom - L.top);
        ax.range = [yr[0] + dy, yr[1] + dy];
      });
    }
    if (!d.recorded && this.opts.link) { this.opts.link.set(...this.opts.link.range); d.recorded = true; }
    this.setX(a, b, false);
    if (!this.opts.link) this.draw();
  }

  _onUp(e, [px, py]) {
    const s = this._sel;
    this._sel = null;
    const d = this._drag;
    this._drag = null;
    if (d && d.kind === "vline") { this.emit("vlineDone", d.v); return; }
    if (d && d.kind === "pan" && !this._moved && d.reg.kind === "plot") {
      const F = this.F;
      let x = F.invX(px);
      if (this.opts.xlog) x = 10 ** x;
      this.emit("click", x, e, F.invY(0, py));
    }
    this._moved = false;
    if (!s) return;
    const F = this.F;
    if (Math.abs(s.x1 - s.x0) < 4 && (!s.box || Math.abs(s.y1 - s.y0) < 4)) { this.draw(); return; }
    let a = F.invX(Math.min(s.x0, s.x1)), b = F.invX(Math.max(s.x0, s.x1));
    const lin = (v) => (this.opts.xlog ? 10 ** v : v);
    if (s.mode === "crop") { this.emit("crop", lin(a), lin(b)); this.draw(); return; }
    if (this.opts.link) { a = lin(a); b = lin(b); }
    if (s.box) {
      const ylo = F.invY(0, Math.max(s.y0, s.y1)), yhi = F.invY(0, Math.min(s.y0, s.y1));
      this.axes[0].range = [ylo, yhi];
      for (let i = 1; i < this.axes.length; i++) this.axes[i].range = [F.invY(i, Math.max(s.y0, s.y1)), F.invY(i, Math.min(s.y0, s.y1))];
    }
    this.setX(a, b, true);
    if (!this.opts.link) this.draw();
    this.emit("zoomed", lin(a), lin(b));
  }

  // PNG of the canvas
  toCanvas() { return this.canvas; }
}

// Draw several canvases stacked into one image (for "Export graphs as PNG")
export function stackCanvases(canvases, bg) {
  const w = Math.max(...canvases.map((c) => c.width));
  const h = canvases.reduce((s, c) => s + c.height, 0);
  const out = document.createElement("canvas");
  out.width = w; out.height = h;
  const g = out.getContext("2d");
  g.fillStyle = bg; g.fillRect(0, 0, w, h);
  let y = 0;
  for (const c of canvases) { g.drawImage(c, 0, y); y += c.height; }
  return out;
}
