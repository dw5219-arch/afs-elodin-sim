// DOM helpers: element builder, popup menus, modal dialogs, floating tool windows, downloads, settings.

export function h(tag, attrs = {}, ...kids) {
  const el = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs || {})) {
    if (v === null || v === undefined || v === false) continue;
    if (k === "class") el.className = v;
    else if (k === "style" && typeof v === "object") Object.assign(el.style, v);
    else if (k.startsWith("on") && typeof v === "function") el.addEventListener(k.slice(2), v);
    else if (k === "html") el.innerHTML = v;
    else if (k in el && typeof v !== "string") el[k] = v;
    else el.setAttribute(k, v === true ? "" : v);
  }
  for (const c of kids.flat(Infinity)) {
    if (c === null || c === undefined || c === false) continue;
    el.appendChild(c instanceof Node ? c : document.createTextNode(String(c)));
  }
  return el;
}

export function esc(s) {
  return String(s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" })[c]);
}

// ---------------------------------------------------------------------------------------------
// Settings (localStorage)
// ---------------------------------------------------------------------------------------------
const PREFIX = "afsviewer.";
export const store = {
  get(k, dflt) {
    try { const v = localStorage.getItem(PREFIX + k); return v === null ? dflt : JSON.parse(v); } catch { return dflt; }
  },
  set(k, v) { try { localStorage.setItem(PREFIX + k, JSON.stringify(v)); } catch { /* storage full / blocked */ } },
};

// ---------------------------------------------------------------------------------------------
// Popup menus. items: [{label, action, checked, disabled, sub: [...], key, tip} | "-"]
// ---------------------------------------------------------------------------------------------
let openMenus = [];
export function closeMenus(level = 0) {
  while (openMenus.length > level) openMenus.pop().remove();
}
document.addEventListener("mousedown", (e) => {
  if (!e.target.closest(".menu") && !e.target.closest(".menubar-item")) closeMenus();
});
window.addEventListener("blur", () => closeMenus());
document.addEventListener("keydown", (e) => { if (e.key === "Escape" && openMenus.length) { closeMenus(); e.stopPropagation(); } }, true);

export function popupMenu(items, x, y, level = 0) {
  closeMenus(level);
  if (typeof items === "function") items = items();
  const m = h("div", { class: "menu" });
  for (const it of items) {
    if (it === "-") { m.appendChild(h("div", { class: "menu-sep" })); continue; }
    if (!it) continue;
    const row = h("div", {
      class: "menu-item" + (it.disabled ? " disabled" : "") + (it.sub ? " has-sub" : ""),
      title: it.tip || "",
    },
    h("span", { class: "menu-check" }, it.checked === undefined ? "" : it.checked ? "✓" : ""),
    h("span", { class: "menu-label" }, it.label),
    h("span", { class: "menu-key" }, it.sub ? "▸" : it.key || ""));
    if (!it.disabled) {
      if (it.sub) {
        const openSub = () => {
          const r = row.getBoundingClientRect();
          popupMenu(it.sub, r.right - 2, r.top - 4, level + 1);
        };
        row.addEventListener("mouseenter", openSub);
        row.addEventListener("click", openSub);
      } else {
        row.addEventListener("mouseenter", () => closeMenus(level + 1));
        row.addEventListener("click", () => { closeMenus(); it.action && it.action(); });
      }
    }
    m.appendChild(row);
  }
  document.body.appendChild(m);
  const r = m.getBoundingClientRect();
  m.style.left = Math.max(0, Math.min(x, window.innerWidth - r.width - 4)) + "px";
  m.style.top = Math.max(0, Math.min(y, window.innerHeight - r.height - 4)) + "px";
  openMenus.push(m);
  return m;
}

// Menu bar: [{label, items: () => [...]}]
export function menuBar(el, menus) {
  el.innerHTML = "";
  let active = false;
  for (const mdef of menus) {
    const b = h("div", { class: "menubar-item" }, mdef.label);
    const open = () => {
      const r = b.getBoundingClientRect();
      popupMenu(mdef.items, r.left, r.bottom);
      openMenus[0].addEventListener("remove", () => {});
    };
    b.addEventListener("mousedown", (e) => {
      e.preventDefault();
      if (openMenus.length && active === b) { closeMenus(); active = false; return; }
      active = b; open();
    });
    b.addEventListener("mouseenter", () => { if (openMenus.length && active && active !== b) { active = b; open(); } });
    el.appendChild(b);
  }
}

// ---------------------------------------------------------------------------------------------
// Modal dialogs
// ---------------------------------------------------------------------------------------------
export function dialog({ title, body, buttons = [{ label: "OK", value: true, primary: true }], width, onOpen, cls }) {
  return new Promise((resolve) => {
    const back = h("div", { class: "modal-back" });
    const box = h("div", { class: "modal" + (cls ? " " + cls : ""), style: width ? { width: width + "px" } : {} });
    const close = (v) => { back.remove(); document.removeEventListener("keydown", key, true); resolve(v); };
    const btns = h("div", { class: "modal-buttons" }, buttons.map((b) => h("button", {
      class: b.primary ? "primary" : "",
      onclick: async () => {
        if (b.validate) { const ok = await b.validate(); if (!ok) return; }
        close(typeof b.value === "function" ? b.value() : b.value);
      },
    }, b.label)));
    box.append(h("div", { class: "modal-title" }, title), h("div", { class: "modal-body" }, body), btns);
    back.appendChild(box);
    document.body.appendChild(back);
    const key = (e) => {
      if (e.key === "Escape") { e.stopPropagation(); close(null); }
      if (e.key === "Enter" && e.target.tagName !== "TEXTAREA" && e.target.tagName !== "BUTTON") {
        const p = buttons.find((b) => b.primary);
        if (p) { e.preventDefault(); btns.querySelector("button.primary").click(); }
      }
    };
    document.addEventListener("keydown", key, true);
    if (onOpen) onOpen(box, close);
    const first = box.querySelector("input, select, textarea");
    if (first) setTimeout(() => first.focus(), 0);
  });
}

export function alertBox(title, text) {
  return dialog({ title, body: h("div", { class: "msg" }, text) });
}

export function confirmBox(title, text, ok = "OK") {
  return dialog({ title, body: h("div", { class: "msg" }, text), buttons: [{ label: "Cancel", value: false }, { label: ok, value: true, primary: true }] });
}

export async function promptBox(title, label, value = "") {
  const inp = h("input", { type: "text", value, style: { width: "100%" } });
  const r = await dialog({
    title, body: h("div", {}, h("label", {}, label), inp),
    buttons: [{ label: "Cancel", value: null }, { label: "OK", value: () => inp.value, primary: true }],
  });
  return r;
}

export function textDialog(title, text, { filename } = {}) {
  const pre = h("pre", { class: "text-out" }, text);
  return dialog({
    title, body: pre, width: 820, buttons: [
      { label: "Copy", value: undefined, validate: async () => { await copyText(text); toast("Copied"); return false; } },
      ...(filename ? [{ label: "Download", validate: () => { download(filename, text); return false; } }] : []),
      { label: "Close", value: true, primary: true },
    ],
  });
}

export async function copyText(text) {
  try { await navigator.clipboard.writeText(text); } catch {
    const t = h("textarea", { value: text }); document.body.appendChild(t); t.select(); document.execCommand("copy"); t.remove();
  }
}

// ---------------------------------------------------------------------------------------------
// Toasts / downloads / files
// ---------------------------------------------------------------------------------------------
export function toast(text, ms = 3500, kind = "") {
  const t = h("div", { class: "toast " + kind }, text);
  document.body.appendChild(t);
  setTimeout(() => t.classList.add("gone"), ms);
  setTimeout(() => t.remove(), ms + 400);
}

export function download(name, data, type = "text/plain") {
  const blob = data instanceof Blob ? data : new Blob([data], { type });
  const a = h("a", { href: URL.createObjectURL(blob), download: name });
  document.body.appendChild(a);
  a.click();
  setTimeout(() => { URL.revokeObjectURL(a.href); a.remove(); }, 1000);
}

export function pickFiles(accept = ".csv,.txt", multiple = true) {
  return new Promise((resolve) => {
    const inp = h("input", { type: "file", accept, multiple, style: { display: "none" } });
    inp.addEventListener("change", () => { resolve([...inp.files]); inp.remove(); });
    document.body.appendChild(inp);
    inp.click();
  });
}

export function pickColor(initial) {
  return new Promise((resolve) => {
    const inp = h("input", { type: "color", value: initial || "#2a78d6", style: { position: "fixed", left: "-100px" } });
    let done = false;
    inp.addEventListener("change", () => { done = true; resolve(inp.value); inp.remove(); });
    inp.addEventListener("blur", () => setTimeout(() => { if (!done) { resolve(null); inp.remove(); } }, 300));
    document.body.appendChild(inp);
    inp.click();
  });
}

// ---------------------------------------------------------------------------------------------
// Floating tool windows (Compare, XY, Analysis, Roll fit, 3D)
// ---------------------------------------------------------------------------------------------
export const toolWindows = new Set();
let zTop = 100;

export class ToolWindow {
  constructor(title, { width = 760, height = 520, onClose, key } = {}) {
    this.baseTitle = title;
    this.onCloseCb = onClose;
    this.key = key;
    const saved = key ? store.get("win." + key, null) : null;
    const n = toolWindows.size;
    this.el = h("div", { class: "toolwin" });
    this.titleEl = h("span", { class: "toolwin-title" }, title);
    this.minBtn = h("button", { class: "toolwin-btn", title: "Minimize", onclick: () => this.minimize() }, "–");
    this.maxBtn = h("button", { class: "toolwin-btn", title: "Maximize", onclick: () => this.toggleMax() }, "□");
    const closeBtn = h("button", { class: "toolwin-btn close", title: "Close", onclick: () => this.close() }, "×");
    this.bar = h("div", { class: "toolwin-bar" }, this.titleEl, h("span", { class: "grow" }), this.minBtn, this.maxBtn, closeBtn);
    this.body = h("div", { class: "toolwin-body" });
    this.grip = h("div", { class: "toolwin-grip" });
    this.el.append(this.bar, this.body, this.grip);
    const W = window.innerWidth, H = window.innerHeight;
    const g = saved || { x: 80 + 30 * n, y: 70 + 30 * n, w: width, h: height };
    g.w = Math.min(g.w, W - 20); g.h = Math.min(g.h, H - 20);
    g.x = Math.max(0, Math.min(g.x, W - 120)); g.y = Math.max(0, Math.min(g.y, H - 60));
    Object.assign(this.el.style, { left: g.x + "px", top: g.y + "px", width: g.w + "px", height: g.h + "px" });
    document.body.appendChild(this.el);
    toolWindows.add(this);
    this.raise();
    this.el.addEventListener("mousedown", () => this.raise(), true);
    this._dragging(this.bar, (dx, dy, s) => {
      this.el.style.left = Math.max(-s.w + 80, Math.min(W - 60, s.x + dx)) + "px";
      this.el.style.top = Math.max(0, Math.min(window.innerHeight - 30, s.y + dy)) + "px";
    });
    this._dragging(this.grip, (dx, dy, s) => {
      this.el.style.width = Math.max(320, s.w + dx) + "px";
      this.el.style.height = Math.max(200, s.h + dy) + "px";
    });
    this.bar.addEventListener("dblclick", (e) => { if (!e.target.closest("button")) this.toggleMax(); });
  }
  _dragging(handle, fn) {
    handle.addEventListener("mousedown", (e) => {
      if (e.button !== 0 || e.target.closest("button") || this.el.classList.contains("max")) return;
      e.preventDefault();
      const s = { x: this.el.offsetLeft, y: this.el.offsetTop, w: this.el.offsetWidth, h: this.el.offsetHeight, mx: e.clientX, my: e.clientY };
      const move = (ev) => fn(ev.clientX - s.mx, ev.clientY - s.my, s);
      const up = () => { window.removeEventListener("mousemove", move); window.removeEventListener("mouseup", up); this._save(); };
      window.addEventListener("mousemove", move);
      window.addEventListener("mouseup", up);
    });
  }
  _save() {
    if (this.key && !this.el.classList.contains("max")) {
      store.set("win." + this.key, { x: this.el.offsetLeft, y: this.el.offsetTop, w: this.el.offsetWidth, h: this.el.offsetHeight });
    }
  }
  setTitle(t) { this.titleEl.textContent = t; }
  raise() { this.el.style.zIndex = ++zTop; this.el.classList.remove("minimized"); }
  minimize() { this.el.classList.toggle("minimized"); }
  toggleMax() { this.el.classList.toggle("max"); this.el.classList.remove("minimized"); }
  close() {
    this._save();
    toolWindows.delete(this);
    this.el.remove();
    if (this.onCloseCb) this.onCloseCb();
  }
}

// labelled form row
export function row(label, ...controls) {
  return h("label", { class: "row" }, h("span", { class: "row-label" }, label), ...controls);
}

export function select(options, value, onchange) {
  const s = h("select", { onchange: () => onchange && onchange(s.value) },
    options.map((o) => {
      const [v, t] = Array.isArray(o) ? o : [o, o];
      return h("option", { value: v, selected: String(v) === String(value) }, t);
    }));
  return s;
}

export function checkbox(label, checked, onchange, tip) {
  const c = h("input", { type: "checkbox", checked: !!checked, onchange: () => onchange && onchange(c.checked) });
  const l = h("label", { class: "check", title: tip || "" }, c, " ", label);
  l.input = c;
  return l;
}

export function numInput(value, { min, max, step = "any", width = 80, onchange } = {}) {
  const i = h("input", { type: "number", value, min, max, step, style: { width: width + "px" } });
  i.addEventListener("change", () => onchange && onchange(parseFloat(i.value)));
  return i;
}
