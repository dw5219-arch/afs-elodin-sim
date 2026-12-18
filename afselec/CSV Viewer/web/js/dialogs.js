// Dialogs of the main window: derived signal, CSV export, AFS column names, layouts, help.
import { py } from "./rpc.js";
import { h, dialog, alertBox, toast, download, pickFiles, store, select, checkbox, popupMenu, promptBox, textDialog } from "./ui.js";

// ---------------------------------------------------------------------------------------------
// Derived signal
// ---------------------------------------------------------------------------------------------
export async function derivedDialog(app, id = null, name = "", expr = "") {
  const ds = app.ds.get(id ?? app.current) || app.currentDs();
  if (!ds) { toast("Open a file first."); return; }
  const editing = !!name && name in ds.derived;
  const nameIn = h("input", { type: "text", value: name, placeholder: "e.g. accel_mag", style: { width: "100%" } });
  const exprIn = h("textarea", { rows: 3, style: { width: "100%" }, placeholder: "e.g. mag(imu_ax_g, imu_ay_g, imu_az_g)" }, expr);
  const same = app.sameFormat(ds);
  const fileSel = select([...app.ds.values()].map((d) => [d.id, d.label]), ds.id);
  const allCb = checkbox(`Add to every file with the same columns (${same.length})`, true);
  const err = h("div", { class: "err" });
  const cols = h("div", { class: "derived-cols" });
  const fillCols = () => {
    const d = app.ds.get(+fileSel.value);
    cols.innerHTML = "";
    for (const c of d.columns) cols.appendChild(h("span", { class: "chip", title: "Insert", onclick: () => {
      const ref = /^[A-Za-z_][A-Za-z0-9_]*$/.test(c) ? c : `col("${c}")`;
      const p = exprIn.selectionStart ?? exprIn.value.length;
      exprIn.value = exprIn.value.slice(0, p) + ref + exprIn.value.slice(exprIn.selectionEnd ?? p);
      exprIn.focus();
    } }, c));
  };
  fileSel.addEventListener("change", fillCols);
  fillCols();
  const body = h("div", { class: "form" },
    app.ds.size > 1 ? h("label", { class: "row" }, h("span", { class: "row-label" }, "File"), fileSel) : null,
    h("label", {}, "Name"), nameIn,
    h("label", {}, "Expression"), exprIn,
    same.length > 1 ? allCb : null,
    err,
    h("details", {}, h("summary", {}, "Columns (click to insert)"), cols),
    h("div", { class: "help", html: app.C.derived_help }));
  await dialog({
    title: "Derived signal", body, width: 640,
    buttons: [{ label: "Cancel", value: null }, {
      label: "Add", primary: true, value: true,
      validate: async () => {
        const d = app.ds.get(+fileSel.value);
        const ids = same.length > 1 && allCb.input.checked ? app.sameFormat(d).map((x) => x.id) : [d.id];
        try {
          await app.setDerived(ids, nameIn.value.trim(), exprIn.value.trim());
          // a new signal goes on a graph right away (editing keeps the graphs as they are)
          if (!editing) await app.addSeries([[d.id, nameIn.value.trim()]], null, null, ids.length > 1);
          return true;
        } catch (e) { err.textContent = e.message; return false; }
      },
    }],
  });
}

// ---------------------------------------------------------------------------------------------
// Export CSV: pick file, rows, and exactly which columns (with groups)
// ---------------------------------------------------------------------------------------------
export async function exportCsvDialog(app) {
  let ds = app.currentDs();
  if (!ds) { toast("Open a file first."); return; }
  const ranges = [app.crop ? "Crop range" : "Whole file", "Visible range", ...(app.measure ? ["A–B range"] : [])];
  const fileSel = select([...app.ds.values()].map((d) => [d.id, d.label]), ds.id);
  const rangeSel = select(ranges, ranges[0]);
  const groupsEl = h("div", { class: "groups" });
  const onlyCb = checkbox("Clicking a group replaces the selection", store.get("export.groupReplaces", false), (on) => store.set("export.groupReplaces", on),
    "On: a group click selects just that group (plus the time column). Off: groups add to / remove from the selection.");
  const filt = h("input", { type: "search", placeholder: "Filter columns…", style: { width: "100%" } });
  const list = h("div", { class: "checklist" });
  const timeCb = checkbox("Add a time_s column (seconds, as plotted) first", store.get("export.addTime", true), (on) => store.set("export.addTime", on));
  const count = h("span", { class: "muted" });
  let checked = new Set();
  let groups = [];
  const userGroups = () => store.get("export.userGroups", {});

  const plotted = () => new Set(app.panels.flatMap((p) => p.series.filter((s) => s.key[0] === ds.id).map((s) => s.key[1])));
  const renderList = () => {
    list.innerHTML = "";
    const f = filt.value.trim().toLowerCase();
    for (const c of ds.columns) {
      if (f && !c.toLowerCase().includes(f)) continue;
      const cb = h("input", { type: "checkbox", checked: checked.has(c), onchange: () => { if (cb.checked) checked.add(c); else checked.delete(c); syncGroups(); } });
      list.appendChild(h("label", { class: "check" + (c in ds.derived ? " derived" : "") }, cb, " ", c, ds.units[c] ? h("span", { class: "muted" }, `  ${ds.units[c]}`) : null));
    }
    syncGroups();
  };
  const syncGroups = () => {
    for (const g of groups) {
      const n = g.cols.filter((c) => checked.has(c)).length;
      g.box.checked = n === g.cols.length;
      g.box.indeterminate = n > 0 && n < g.cols.length;
    }
    count.textContent = `${checked.size} of ${ds.columns.length} columns`;
  };
  const renderGroups = async () => {
    groups = await py("export_groups", { id: ds.id, user_groups: userGroups() });
    groupsEl.innerHTML = "";
    for (const g of groups) {
      const box = h("input", { type: "checkbox" });
      g.box = box;
      box.addEventListener("click", () => {
        const on = box.checked;
        if (onlyCb.input.checked && on) { checked = new Set(ds.time_col ? [ds.time_col] : []); }
        for (const c of g.cols) { if (on) checked.add(c); else checked.delete(c); }
        renderList();
      });
      const lab = h("label", { class: "check" + (g.user ? " user" : ""), title: `${g.tip}\n\n${g.cols.join(", ")}` }, box, ` ${g.name} (${g.cols.length})`);
      if (g.user) lab.addEventListener("contextmenu", (e) => {
        e.preventDefault();
        popupMenu([{ label: `Delete group “${g.name}”`, action: () => { const u = userGroups(); delete u[g.name]; store.set("export.userGroups", u); renderGroups(); } }], e.clientX, e.clientY);
      });
      groupsEl.appendChild(lab);
    }
    syncGroups();
  };
  const setFile = async () => {
    ds = app.ds.get(+fileSel.value);
    const p = plotted();
    checked = new Set(p.size ? [ds.time_col, ...p].filter(Boolean) : ds.columns);
    await renderGroups();
    renderList();
  };
  fileSel.addEventListener("change", setFile);
  filt.addEventListener("input", renderList);
  const shown = () => [...list.querySelectorAll("label")].map((l) => l.childNodes[2].textContent);
  const btn = (t, tip, fn) => h("button", { title: tip, onclick: () => { fn(); renderList(); } }, t);
  const body = h("div", { class: "form export" },
    app.ds.size > 1 ? h("label", { class: "row" }, h("span", { class: "row-label" }, "File"), fileSel) : null,
    h("label", { class: "row" }, h("span", { class: "row-label" }, "Rows"), rangeSel),
    h("fieldset", {}, h("legend", { title: "Tick a group to select all its columns, untick to deselect them. Groups combine." }, "Groups"), groupsEl,
      h("div", { class: "hbox" }, onlyCb, h("span", { class: "grow" }), h("button", { title: "Save the checked columns as your own group", onclick: async () => {
        const name = await promptBox("Save as group", "Group name");
        if (!name) return;
        const u = userGroups(); u[name] = ds.columns.filter((c) => checked.has(c)); store.set("export.userGroups", u);
        renderGroups();
      } }, "Save as group…"))),
    filt, list,
    h("div", { class: "hbox" },
      btn("All", "Check every shown column", () => shown().forEach((c) => checked.add(c))),
      btn("None", "Uncheck every shown column", () => shown().forEach((c) => checked.delete(c))),
      btn("Plotted", "Check only the columns that are on a graph", () => { checked = plotted(); }),
      btn("Invert", "Flip every shown column", () => shown().forEach((c) => (checked.has(c) ? checked.delete(c) : checked.add(c)))),
      h("span", { class: "grow" }), count),
    timeCb);
  await setFile();
  const ok = await dialog({ title: "Export CSV", body, width: 620, cls: "tall", buttons: [{ label: "Cancel", value: false }, { label: "Export", value: true, primary: true, validate: () => { if (!checked.size) { toast("Tick at least one column"); return false; } return true; } }] });
  if (!ok) return;
  const [a, b] = app.rangeFor(rangeSel.value);
  const cols = ds.columns.filter((c) => checked.has(c));
  const r = await py("export_csv", { id: ds.id, cols, a: Number.isFinite(a) ? a : null, b: Number.isFinite(b) ? b : null, add_time: timeCb.input.checked });
  download(`${ds.short}_export.csv`, r.text, "text/csv");
  toast(`Exported ${r.rows.toLocaleString()} rows, ${cols.length} columns`);
}

// ---------------------------------------------------------------------------------------------
// Apply AFS column names (headerless CSVs)
// ---------------------------------------------------------------------------------------------
export async function columnNamesDialog(app, id = null) {
  if (!app.ds.size) { alertBox("Apply AFS column names", "Open the headerless CSV first."); return; }
  const all = [...app.ds.values()];
  if (!all.some((d) => d.headerless)) {
    alertBox("Apply AFS column names", "All open files already have a header row with column names.\n\nApply AFS column names is for CSVs saved without one (the first line is numbers).");
    return;
  }
  const layouts = await py("column_layouts");
  const start = app.ds.get(id) || all.find((d) => d.headerless);
  const fileSel = select(all.map((d) => [d.id, `${d.label}  (${d.raw_width} columns${d.headerless ? ", no header" : ", has a header"})`]), start.id);
  const layoutSel = h("select");
  const note = h("div", { class: "note" });
  const table = h("div", { class: "names-table" });
  const allCb = checkbox("", true);
  const dlCb = checkbox("Also download a copy of the CSV with this header row added (the browser can't change the file on disk)", store.get("names.download", false), (on) => store.set("names.download", on));
  let rows = [];
  const cur = () => app.ds.get(+fileSel.value);
  const cols = () => layouts[+layoutSel.value].columns;
  const preview = () => {
    const ds = cur(), c = cols(), width = ds.raw_width;
    if (!ds.headerless) note.innerHTML = "<b>This file already has a header row</b>, so its columns aren't positional and can't be renamed here.";
    else if (c.length === width) note.innerHTML = `The ${width} columns match this log format. Check the first values look right (e.g. <code>t_us</code> counting up in microseconds).`;
    else if (c.length > width) note.innerHTML = `<span class="red">The file has ${width} columns but this format has ${c.length}.</span> Only the first ${width} names will be used — likely firmware from another version.`;
    else note.innerHTML = `<span class="red">The file has ${width} columns but this format has ${c.length}.</span> Columns ${c.length + 1}–${width} keep their <code>col_N</code> names.`;
    const n = Math.max(width, c.length);
    const t = h("table", {}, h("thead", {}, h("tr", {}, ["#", "Column name", "Row 1", "Row 2", "Row 3"].map((x) => h("th", {}, x)))));
    const tb = h("tbody");
    for (let i = 0; i < n; i++) {
      const name = i < c.length ? c[i] : `col_${i + 1}  (no name)`;
      tb.appendChild(h("tr", {}, h("td", {}, i + 1), h("td", { class: i >= c.length ? "muted" : "" }, name),
        [0, 1, 2].map((r) => h("td", { class: i >= width ? "muted" : "" }, rows[r] && i < rows[r].length ? rows[r][i] : ""))));
    }
    t.appendChild(tb);
    table.innerHTML = "";
    table.appendChild(t);
  };
  const fileChanged = async () => {
    const ds = cur();
    rows = await py("first_rows", { id: ds.id, n: 3 });
    layoutSel.innerHTML = "";
    let best = null;
    layouts.forEach((l, i) => {
      const match = l.columns.length === ds.raw_width;
      layoutSel.appendChild(h("option", { value: i }, `${match ? "✓ " : ""}${l.name} — ${l.columns.length} columns (${l.source})`));
      if (match && best === null) best = i;
    });
    layoutSel.value = best ?? 0;
    const same = all.filter((d) => d.id !== ds.id && d.headerless && d.raw_width === ds.raw_width);
    allCb.style.display = same.length ? "" : "none";
    allCb.lastChild.textContent = ` Also apply to the ${same.length} other headerless file${same.length !== 1 ? "s" : ""} with ${ds.raw_width} columns`;
    allCb.input.checked = same.length > 0;
    preview();
  };
  fileSel.addEventListener("change", fileChanged);
  layoutSel.addEventListener("change", preview);
  await fileChanged();
  const ok = await dialog({
    title: "Apply AFS column names", width: 780, cls: "tall",
    body: h("div", { class: "form" }, h("label", { class: "row" }, h("span", { class: "row-label" }, "File"), fileSel),
      h("label", { class: "row" }, h("span", { class: "row-label" }, "Log format"), layoutSel), note, table, allCb, dlCb),
    buttons: [{ label: "Cancel", value: false }, { label: "Apply names", value: true, primary: true, validate: () => cur().headerless }],
  });
  if (!ok) return;
  const ds = cur(), names = cols();
  const layoutName = layouts[+layoutSel.value].name;
  // graphs showing the renamed files lose those series (the columns get new names)
  const before = new Set([ds.id, ...(allCb.input.checked ? all.filter((d) => d.headerless && d.raw_width === ds.raw_width).map((d) => d.id) : [])]);
  const r = await py("apply_column_names", { id: ds.id, names, layout_name: layoutName, all_same_width: allCb.input.checked });
  for (const p of [...app.panels]) {
    const had = p.series.some((s) => before.has(s.key[0]));
    p.series = p.series.filter((s) => !before.has(s.key[0]));
    if (had && !p.series.length) app.removePanel(p);
  }
  for (const i of r.changed) app.dropCache(i);
  await app.updateInfos(r.datasets);
  app.rebuildFiles();
  app.rebuildColumns();
  await app.refreshOverviewData();
  if (!app.panels.some((p) => p.series.length)) await app.autoLayout(app.ds.get(ds.id), true);
  else app.refreshAll();
  app.emit("files");
  toast(`Named ${r.changed.length} file(s) as “${layoutName}”`);
  if (dlCb.input.checked) {
    for (const i of r.changed) {
      const d = app.ds.get(i);
      const bytes = await py("with_header", { id: i, names });
      download(d.name, new Blob([bytes], { type: "text/csv" }));
    }
  }
}

// ---------------------------------------------------------------------------------------------
// Layouts (same JSON as the desktop app's File ▸ Save layout; files are matched by name)
// ---------------------------------------------------------------------------------------------
export async function saveLayout(app) {
  const ids = [...app.ds.keys()];
  const lay = {
    version: 1, compare_mode: app.compare, align: app.alignMode,
    files: await py("layout_files"),
    graphs: app.panels.map((p) => ({
      title: p.title, log_y: p.logY, height: p.height, unwrap: p.unwrap,
      series: p.series.map((s) => ({ file: ids.indexOf(s.key[0]), column: s.key[1], slot: s.slot, color: s.color, visible: s.visible, axis: s.axis })),
    })),
    crop: app.crop, x_range: app.link.range, shade: app.shade,
  };
  download(`${app.currentDs()?.short || "viewer"}_layout.json`, JSON.stringify(lay, null, 1), "application/json");
}

export async function loadLayoutDialog(app) {
  const files = await pickFiles(".json,.csv,.txt", true);
  const json = files.filter((f) => f.name.toLowerCase().endsWith(".json"));
  const csvs = files.filter((f) => !f.name.toLowerCase().endsWith(".json"));
  if (csvs.length) await app.openFiles(csvs);
  for (const f of json) await loadLayoutFile(app, f);
}

const base = (p) => String(p).split(/[\\/]/).pop();

export async function loadLayoutFile(app, file) {
  let lay;
  try { lay = JSON.parse(await file.text()); } catch (e) { alertBox("Layout", `Could not read layout:\n${e.message}`); return; }
  const want = (lay.files || []).map((f) => base(f.path));
  const missing = want.filter((n) => ![...app.ds.values()].some((d) => d.name === n));
  if (missing.length) {
    const ok = await dialog({
      title: "Layout needs these files", width: 560,
      body: h("div", {}, h("p", {}, "Pick these CSV files (a browser page can only read files you choose):"), h("ul", {}, missing.map((m) => h("li", {}, m)))),
      buttons: [{ label: "Skip them", value: false }, { label: "Choose files…", value: true, primary: true }],
    });
    if (ok) {
      const picked = (await pickFiles(".csv,.txt", true)).filter((f) => missing.includes(f.name));
      if (picked.length) await app.openFiles(picked);
    }
  }
  const files = [];
  for (const f of lay.files || []) {
    const d = [...app.ds.values()].find((x) => x.name === base(f.path));
    if (!d) { files.push(null); continue; }
    const r = await py("restore_file", { id: d.id, f });
    app.dropCache(d.id);
    app.ds.set(d.id, r.info);
    for (const n of r.notes) toast(n, 6000);
    files.push(r.info);
  }
  app.compare = lay.compare_mode ?? app.compare;
  app.alignMode = lay.align || "manual";
  app.clearPanels();
  app.crop = lay.crop ? lay.crop.slice() : null;
  app.cropHistory = [];
  app.shade = lay.shade ?? true;
  for (const g of lay.graphs || []) {
    const p = app.newPanel(g.title || "", g.height || 220);
    for (const s of g.series || []) {
      const d = files[s.file];
      if (d && d.columns.includes(s.column)) app.panelAdd(p, [d.id, s.column], { slot: s.slot, color: s.color, visible: s.visible ?? true, axis: s.axis || 0 });
    }
    p.logY = !!g.log_y; p.unwrap = !!g.unwrap;
    p.plot.axes.forEach((a) => (a.log = p.logY));
  }
  app.rebuildFiles();
  app.rebuildColumns();
  await app.refreshOverviewData();
  await app.refreshAll();
  if (lay.x_range) app.link.set(lay.x_range[0], lay.x_range[1]); else app.fitAll();
  app._syncToolbar();
  app.emit("files");
  toast(`Loaded layout ${file.name}`);
}

// ---------------------------------------------------------------------------------------------
// Help
// ---------------------------------------------------------------------------------------------
const HELP = `MOUSE
  Wheel ............... scroll through the graphs (PgUp / PgDn too)
  Ctrl + wheel ........ zoom time (around the pointer)
  Ctrl+Shift + wheel .. zoom Y of that graph
                        (View ▸ "Mouse wheel zooms graphs" swaps wheel and Ctrl+wheel)
  Wheel on a Y axis ... zoom that axis;  drag a Y axis: pan it;  double-click it: autoscale it
  Bottom edge grip .... drag to make a graph taller/shorter; double-click resets it
  Left drag ........... pan (Pan mode) / select span (Zoom or Crop mode); Shift+drag zooms in Pan mode
  Double click ........ fit everything
  Right click ......... the graph's series menu (visibility, color, Y axis, analyze, remove, PNG)
  Overview strip ...... drag the window or its edges, click to jump there
  A / B lines ......... drag to move the measurement cursors
  Columns list ........ double-click: new graph; drag onto a graph; Ctrl/Shift-click to pick several;
                        right-click for derived signals (magnitude, d/dt, smoothing, filters …)

KEYS
  Ctrl+O open   Ctrl+S save layout   Ctrl+L load layout   Ctrl+E export CSV   Ctrl+P export PNG
  P pan mode    Z zoom-select mode   C crop-select mode   Esc back to pan mode
  F / Home fit all      Y fit Y      + / - zoom in/out     Ctrl+Left / Ctrl+Right pan
  Backspace view back   Shift+Backspace view forward
  M measure cursors on/off     A / B place cursor A / B at the mouse
  Ctrl+Shift+N apply AFS column names to a CSV saved without a header row
  Ctrl+Shift+F crop to flight (launch → landing)   Data ▸ Auto-crop new files to flight
  Ctrl+K crop to view   Ctrl+Shift+K crop to A–B   Ctrl+Z undo crop   Ctrl+R reset crop
  S flight-state shading on/off   D derived signal   G new empty graph   T dark/light theme
  Ctrl+0 fit all graphs to the window   Ctrl+Shift+Up / Down active graph taller / shorter
  Ctrl+Shift+A analysis   Ctrl+Shift+C compare   Ctrl+Shift+R roll fit   Ctrl+3 3D view
  Ctrl+Shift+H sample rate      Reset (File menu / toolbar, far right): close all files and graphs
  Ctrl+Shift+W bring tool windows to front    F1 this help

TOOLS
  * Analysis: statistics, FFT / Welch PSD, spectrogram, histogram, correlation and lag,
    rolling statistics and filters, over the visible range, crop, A–B or whole file.
  * Compare flights: headline numbers of every open file side by side (download as CSV).
  * XY plot: one column against another, e.g. the ground track (east vs north).
  * Roll / tab fit: fits the fin tabs' roll response for roll_params.h (download the header,
    the report and the fitted points), with a calculator.
  * 3D view: replays the flight as a 3D rocket over a blank floor or real terrain.
  * Sample rate: how often the log got a new row at each time (every interval and a rolling
    samples-per-second line), the stretches logged at a steady rate, the interval histogram and
    the gaps (click one to zoom the graphs to it). Pick a column to see how often that sensor
    actually updated (a new value, or a filled cell for columns logged with blanks, is a sample).

THIS IS THE WEB VERSION
  It runs the same Python code as the desktop app (afs_core) inside your browser with Pyodide.
  Your files never leave your computer: they are read into the page, nothing is uploaded.`;

export function helpDialog() { return textDialog("Mouse & keyboard", HELP); }

export function aboutDialog(app) {
  return alertBox("About", `${app.C.app_name}, web version.\n\nPython core: ${app.version}\n\nThe page loads Python (Pyodide) with numpy, pandas and scipy, then runs the viewer's afs_core package, the same code the desktop app uses. CSV files you open are read in your browser and are not uploaded anywhere. Terrain in the 3D view is downloaded from public map tile servers.`);
}
