// 3D flight replay (three.js). Python (afs_core/flight3d_model.py) supplies the track, rocket meshes,
// camera framing, HUD text and terrain heights; this file builds the scene and animates it.
// Scene axes as on the desktop: +X = east, +Y = up, -Z = north; 1 unit = 1 m.
import * as THREE from "three";
import { py, writeFile } from "./rpc.js";
import { h, ToolWindow, select, checkbox, numInput, store, toast } from "./ui.js";

let instance = null;

export function open3d(app) {
  if (instance) { instance.win.raise(); return instance; }
  instance = new View3D(app);
  return instance;
}

const SKY_TOP = new THREE.Color("#5a94da"), SKY_HORIZON = new THREE.Color("#c4d8ec");

function lineGeom(n, colors = false) {
  const g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.BufferAttribute(new Float32Array(Math.max(1, n) * 3), 3));
  if (colors) g.setAttribute("color", new THREE.BufferAttribute(new Float32Array(Math.max(1, n) * 3), 3));
  g.setDrawRange(0, 0);
  return g;
}

function meshGeom(m) {
  const g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.BufferAttribute(m.pos, 3));
  if (m.normal) g.setAttribute("normal", new THREE.BufferAttribute(m.normal, 3));
  if (m.uv) g.setAttribute("uv", new THREE.BufferAttribute(m.uv, 2));
  g.setIndex(new THREE.BufferAttribute(m.index, 1));
  return g;
}

class View3D {
  constructor(app) {
    this.app = app;
    this.C = app.C.f3;
    this.prefs = Object.assign({ length: 1.5, diameter: 10, scale: 1, camera: 0, autozoom: true, future: true, ground: true, grid: false, loop: false, flightOnly: false, pathFlightOnly: false, sync: true, site: "", radius: 0, imagery: "satellite", speed: 1 }, store.get("3d", {}));
    this.cam = { mode: this.prefs.camera, yaw: 35, pitch: this.prefs.camera === 1 ? 22 : 12, chase: 8, overview: 1500, obsZoom: 1, defChase: 8, defOverview: 1500 };
    this.track = null;
    this.terrain = null;
    this.t = 0;
    this.range = [0, 1];
    this.path = [0, 1];
    this.playing = false;
    this.win = new ToolWindow("3D flight view", { width: 1180, height: 760, key: "3d", onClose: () => this.close() });
    this._buildUi();
    this._buildScene();
    this.offs = [app.on("files", () => this.fillDatasets()), app.on("view", () => this.viewChanged()), app.on("cursor", (t) => this.graphCursor(t))];
    this.fillDatasets();
    this.rebuildRocket();
    this._loop = this._loop.bind(this);
    this._raf = requestAnimationFrame(this._loop);
  }

  // ---- UI ---------------------------------------------------------------------------------
  _buildUi() {
    const P = this.prefs, save = () => store.set("3d", this.prefs);
    this.view = h("div", { class: "view3d", tabindex: 0 });
    this.hud = h("div", { class: "hud", style: { display: "none" } });
    this.notice = h("div", { class: "notice", style: { display: "none" } });
    this.attrib = h("div", { class: "attrib" });
    this.help = h("div", { class: "attrib", style: { left: "8px", right: "auto" } });
    this.north = h("canvas", { class: "north", width: 88, height: 88 });
    this.view.append(this.hud, this.notice, this.north, this.attrib, this.help);

    this.playBtn = h("button", { title: "Play / pause (Space)", onclick: () => this.togglePlay(), style: { width: "36px" } }, "▶");
    const startBtn = h("button", { title: "Back to the start (Home)", onclick: () => this.setTime(this.range[0]) }, "⏮");
    this.slider = h("input", { type: "range", min: 0, max: 10000, value: 0 });
    this.slider.addEventListener("input", () => this.setTime(this.range[0] + (this.range[1] - this.range[0]) * this.slider.value / 10000, { fromSlider: true }));
    this.timeLbl = h("span", { style: { fontFamily: "ui-monospace, Consolas, monospace", minWidth: "190px" } }, "—");
    this.speedSel = select(this.C.speeds.map((s) => [s, `${s}×`]), P.speed, (v) => { P.speed = +v; save(); });
    const bar = h("div", { class: "controls3d" }, startBtn, this.playBtn, this.slider, this.timeLbl, this.speedSel);

    const grp = (title, ...kids) => h("fieldset", {}, h("legend", {}, title), h("div", { class: "form" }, ...kids));
    const r = (label, ctl) => h("label", { class: "row" }, h("span", { class: "row-label" }, label), ctl);
    this.dsSel = h("select", { onchange: () => this.datasetChanged() });
    this.eventSel = h("select", { onchange: () => { const t = +this.eventSel.value; if (Number.isFinite(t)) this.setTime(t); this.eventSel.selectedIndex = 0; } });
    this.flightOnly = checkbox("Play launch → landing only", P.flightOnly, (on) => { P.flightOnly = on; save(); this.updateRange(true); }, "Auto-crop the replay to the flight, on top of the main window's crop");
    this.loopCb = checkbox("Loop playback", P.loop, (on) => { P.loop = on; save(); });
    this.syncCb = checkbox("Sync with graph cursor", P.sync, (on) => { P.sync = on; save(); }, "Hovering the graphs moves the rocket there (while paused), and the graphs' cursor follows the replay");
    this.camSel = select(this.C.cameras.map((c, i) => [i, c]), P.camera, (v) => { P.camera = +v; save(); this.cam.mode = +v; this.resetCamera(); });
    this.autoZoom = checkbox("Auto-zoom (ground observer)", P.autozoom, (on) => { P.autozoom = on; save(); });
    this.lenIn = numInput(P.length, { min: 0.1, max: 20, step: 0.1, width: 70, onchange: (v) => { P.length = v; save(); this.rebuildRocket(); } });
    this.diaIn = numInput(P.diameter, { min: 1, max: 100, step: 0.5, width: 70, onchange: (v) => { P.diameter = v; save(); this.rebuildRocket(); } });
    this.scaleIn = numInput(P.scale, { min: 1, max: 500, step: 1, width: 70, onchange: (v) => { P.scale = v; save(); this.scaleChanged(); } });
    this.scaleIn.title = "Draw the rocket bigger than life so it stays visible from far away";
    this.futureCb = checkbox("Whole flight path", P.future, (on) => { P.future = on; save(); this.future.visible = on; });
    this.pathFlight = checkbox("Path launch → landing only", P.pathFlightOnly, (on) => { P.pathFlightOnly = on; save(); this.updateRange(false); }, "Draw the path only between launch and landing");
    this.groundCb = checkbox("Ground track & drop line", P.ground, (on) => { P.ground = on; save(); this.groundLine.visible = this.drop.visible = on; });
    this.gridCb = checkbox("Grid on the floor", P.grid, (on) => { P.grid = on; save(); this.grid.visible = on && !this.terrain; });
    this.siteIn = h("input", { type: "text", value: P.site, placeholder: "lat, lon  e.g. 32.9401, -106.9196", title: "GPS launch location in decimal degrees (paste from a map app). Leave empty for the blank floor.", style: { width: "100%" } });
    this.siteIn.addEventListener("keydown", (e) => { if (e.key === "Enter") this.loadTerrain(); });
    this.radiusIn = numInput(P.radius, { min: 0, max: 30, step: 0.5, width: 70 });
    this.radiusIn.title = "Half-width of the terrain patch around the pad in km (0 = auto, from the flight)";
    this.imagerySel = select(this.C.imagery.map(([k, label]) => [k, label]), P.imagery);
    this.loadBtn = h("button", { onclick: () => this.loadTerrain() }, "Load terrain");
    this.siteStatus = h("div", { class: "muted small" }, "Blank floor.");
    const side = h("div", { class: "tool-left", style: { width: "290px", borderRight: "none", borderLeft: "1px solid var(--border)", overflowY: "auto", padding: "6px", gap: "6px" } },
      grp("Flight", r("File", this.dsSel), r("Jump to", this.eventSel), this.flightOnly, this.loopCb, this.syncCb),
      grp("Camera", r("View", this.camSel), this.autoZoom, h("button", { onclick: () => this.resetCamera() }, "Reset view")),
      grp("Rocket & scene", r("Length (m)", this.lenIn), r("Diameter (cm)", this.diaIn), r("Draw size (×)", this.scaleIn), this.futureCb, this.pathFlight, this.groundCb, this.gridCb,
        h("div", { class: "small", html: "<span style='color:#ff7330'>■</span> powered &nbsp;<span style='color:#338cff'>■</span> coast &nbsp;<span style='color:#a87aff'>■</span> descent<br><span style='color:#d23c3c'>■</span> red fin = board +x side" })),
      grp("Launch site terrain", r("Location", this.siteIn), r("Area (km)", this.radiusIn), r("Surface", this.imagerySel),
        h("div", { class: "hbox" }, this.loadBtn, h("button", { onclick: () => this.clearTerrain() }, "Blank floor")), this.siteStatus,
        h("div", { class: "muted small" }, "Terrain tiles are downloaded from AWS Terrain Tiles and the chosen map server.")));
    this.win.body.appendChild(h("div", { class: "tool-split" }, h("div", { class: "tool-main" }, this.view, bar), side));
    this.view.addEventListener("keydown", (e) => {
      const k = { " ": () => this.togglePlay(), Home: () => this.setTime(this.range[0]), End: () => this.setTime(this.range[1]),
        ArrowLeft: () => this.setTime(this.t - (e.shiftKey ? 1 : 0.1)), ArrowRight: () => this.setTime(this.t + (e.shiftKey ? 1 : 0.1)) }[e.key];
      if (k) { e.preventDefault(); e.stopPropagation(); k(); }
    });
  }

  // ---- scene ------------------------------------------------------------------------------
  _buildScene() {
    const r = (this.renderer = new THREE.WebGLRenderer({ antialias: true, logarithmicDepthBuffer: true, preserveDrawingBuffer: true }));
    r.setPixelRatio(window.devicePixelRatio || 1);
    r.outputColorSpace = THREE.SRGBColorSpace;
    this.view.prepend(r.domElement);
    const s = (this.scene = new THREE.Scene());
    s.fog = new THREE.Fog(SKY_HORIZON, 2400, 8000);
    // sky dome with the desktop's colours
    const sky = new THREE.Mesh(new THREE.SphereGeometry(1, 32, 16), new THREE.ShaderMaterial({
      side: THREE.BackSide, depthWrite: false, fog: false,
      uniforms: { top: { value: SKY_TOP }, horizon: { value: SKY_HORIZON } },
      vertexShader: "varying vec3 vP; void main(){ vP = position; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); gl_Position.z = gl_Position.w; }",
      fragmentShader: "uniform vec3 top; uniform vec3 horizon; varying vec3 vP; void main(){ float k = clamp(normalize(vP).y, 0.0, 1.0); gl_FragColor = vec4(mix(horizon, top, pow(k, 0.55)), 1.0); }",
    }));
    sky.frustumCulled = false;
    sky.renderOrder = -1;
    this.sky = sky;
    s.add(sky);
    const sun = new THREE.DirectionalLight(0xffffff, 2.4);
    sun.position.set(-0.5, 0.75, 0.6);
    s.add(sun, new THREE.HemisphereLight(0xdfe8f5, 0x6c6a60, 1.1));

    this.floorMat = new THREE.MeshLambertMaterial({ color: "#a3ab95" });
    this.floor = new THREE.Mesh(new THREE.PlaneGeometry(200000, 200000), this.floorMat);
    this.floor.rotation.x = -Math.PI / 2;
    this.floor.position.y = -0.02;
    s.add(this.floor);
    this.grid = new THREE.GridHelper(2000, 200, 0x6f7566, 0x8c9282);
    this.grid.visible = this.prefs.grid;
    s.add(this.grid);
    this.terrainMesh = null;
    const pad = new THREE.Mesh(new THREE.BoxGeometry(2, 0.1, 2), new THREE.MeshStandardMaterial({ color: "#9d9a94", roughness: 0.9 }));
    pad.position.y = 0.05;
    this.rail = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), new THREE.MeshStandardMaterial({ color: "#6d6f72", metalness: 0.6, roughness: 0.4 }));
    s.add(pad, this.rail);

    this.future = new THREE.Line(lineGeom(1), new THREE.LineBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.5 }));
    this.future.visible = this.prefs.future;
    this.pathLine = new THREE.Line(lineGeom(1, true), new THREE.LineBasicMaterial({ vertexColors: true }));
    this.tail = new THREE.Line(lineGeom(2, true), new THREE.LineBasicMaterial({ vertexColors: true }));
    this.groundLine = new THREE.Line(lineGeom(1), new THREE.LineBasicMaterial({ color: 0x1b1b1b, transparent: true, opacity: 0.6 }));
    this.drop = new THREE.Line(lineGeom(2), new THREE.LineBasicMaterial({ color: 0x1b1b1b, transparent: true, opacity: 0.45 }));
    this.groundLine.visible = this.drop.visible = this.prefs.ground;
    for (const l of [this.future, this.pathLine, this.tail, this.groundLine, this.drop]) l.frustumCulled = false;
    s.add(this.future, this.pathLine, this.tail, this.groundLine, this.drop);

    this.rocket = new THREE.Group();
    s.add(this.rocket);
    this.camera = new THREE.PerspectiveCamera(50, 1, 0.05, 80000);
    this.boardCam = new THREE.PerspectiveCamera(80, 1, 0.01, 80000);
    this.rocket.add(this.boardCam);

    // mouse: drag orbits, wheel zooms, double-click resets
    const el = r.domElement;
    el.addEventListener("mousedown", (e) => {
      this.view.focus();
      let lx = e.clientX, ly = e.clientY;
      const move = (ev) => {
        if (this.cam.mode <= 1) {
          this.cam.yaw -= (ev.clientX - lx) * 0.3;
          this.cam.pitch = Math.max(-10, Math.min(89, this.cam.pitch + (ev.clientY - ly) * 0.3));
        }
        lx = ev.clientX; ly = ev.clientY;
      };
      const up = () => { removeEventListener("mousemove", move); removeEventListener("mouseup", up); };
      addEventListener("mousemove", move); addEventListener("mouseup", up);
    });
    el.addEventListener("wheel", (e) => {
      e.preventDefault();
      const f = Math.pow(1.0015, e.deltaY * (e.deltaMode === 1 ? 40 : 1));
      const c = this.cam, cl = (v, a, b) => Math.max(a, Math.min(b, v));
      if (c.mode === 0) c.chase = cl(c.chase * f, 0.2, 200000);
      else if (c.mode === 1) c.overview = cl(c.overview * f, 1, 2000000);
      else if (c.mode === 2) c.obsZoom = cl(c.obsZoom * f, 0.01, 30);
    }, { passive: false });
    el.addEventListener("dblclick", () => this.resetCamera());
  }

  resetCamera() {
    const c = this.cam;
    c.yaw = 35; c.pitch = c.mode === 1 ? 22 : 12;
    c.chase = c.defChase; c.overview = c.defOverview; c.obsZoom = 1;
  }

  // ---- data -------------------------------------------------------------------------------
  async fillDatasets() {
    const cur = this.dsSel.value;
    this.dsSel.innerHTML = "";
    for (const d of this.app.ds.values()) if (d.usable_3d) this.dsSel.appendChild(h("option", { value: d.id }, d.label));
    if (!this.dsSel.options.length) { this.showNotice("Open a nav log first"); this.track = null; return; }
    const best = await py("f3_pick");
    this.dsSel.value = cur && [...this.dsSel.options].some((o) => o.value === cur) ? cur : best !== null ? best : this.dsSel.options[0].value;
    if (this.dsSel.value !== cur) this.datasetChanged();
  }

  async datasetChanged() {
    const id = +this.dsSel.value;
    this.dsId = id;
    const tr = await py("f3_track", { id, crop: this.app.crop, flight_only: this.prefs.flightOnly });
    if (tr.empty) {
      this.track = null;
      this.showNotice("No position or attitude data (needs north_m, east_m, alt_m and/or qw, qx, qy, qz)");
      this.hud.style.display = "none";
      return;
    }
    this.showNotice("");
    this.track = tr;
    if (!this.siteIn.value.trim() && tr.gps) this.siteIn.value = `${tr.gps[0].toFixed(6)}, ${tr.gps[1].toFixed(6)}`;
    this._buildPathBuffers();
    await this.updateRange(true);
    const launch = tr.events.find((e) => e[0] === "Launch");
    this.setTime(launch ? Math.max(this.range[0], launch[1] - 2) : this.range[0]);
  }

  _buildPathBuffers() {
    const tr = this.track, d = tr.dec, n = d.length;
    const pos = new Float32Array(n * 3), col = new Float32Array(n * 3);
    for (let k = 0; k < n; k++) {
      const i = d[k];
      pos.set([tr.p[i * 3], tr.p[i * 3 + 1], tr.p[i * 3 + 2]], k * 3);
      col.set([tr.dec_rgba[k * 4], tr.dec_rgba[k * 4 + 1], tr.dec_rgba[k * 4 + 2]], k * 3);
    }
    this.decT = Float64Array.from(d, (i) => tr.t[i]);
    this.decPos = pos;
    for (const [line, colors] of [[this.future, false], [this.pathLine, true], [this.groundLine, false]]) {
      line.geometry.dispose();
      line.geometry = lineGeom(n, colors);
      line.geometry.attributes.position.array.set(pos);
      if (colors) line.geometry.attributes.color.array.set(col);
      line.geometry.attributes.position.needsUpdate = true;
    }
    this._groundTrack();
  }

  _groundTrack() {
    if (!this.decPos) return;
    const g = this.groundLine.geometry.attributes.position.array, p = this.decPos;
    for (let k = 0; k < p.length; k += 3) { g[k] = p[k]; g[k + 1] = this.groundAt(p[k], p[k + 2]) + 0.15; g[k + 2] = p[k + 2]; }
    this.groundLine.geometry.attributes.position.needsUpdate = true;
  }

  async updateRange(reframe) {
    if (!this.track) return;
    const r = await py("f3_range", { id: this.dsId, crop: this.app.crop, flight_only: this.prefs.flightOnly, path_flight_only: this.prefs.pathFlightOnly });
    this.range = r.range; this.path = r.path;
    this.eventSel.innerHTML = "";
    this.eventSel.appendChild(h("option", { value: "" }, "—"));
    this.eventSel.appendChild(h("option", { value: this.range[0] }, "Start"));
    for (const [label, t] of this.track.events) if (t >= this.range[0] && t <= this.range[1]) this.eventSel.appendChild(h("option", { value: t }, `${label}  (${t.toFixed(2)} s)`));
    this.eventSel.appendChild(h("option", { value: this.range[1] }, "End"));
    if (reframe) await this.frameScene();
    this._futureRange();
    this.setTime(Math.min(Math.max(this.t, this.range[0]), this.range[1]));
  }

  _futureRange() {
    const [a, b] = this.path;
    const k0 = lower(this.decT, a), k1 = upper(this.decT, b);
    this.future.geometry.setDrawRange(k0, Math.max(0, k1 - k0));
  }

  async frameScene() {
    const f = await py("f3_frame", { id: this.dsId, a: this.path[0], b: this.path[1] });
    this.overviewTarget = new THREE.Vector3(...f.overview_target);
    this.cam.defOverview = this.cam.overview = f.overview_dist;
    this.fogFar = f.fog_far;
    this.observerXZ = f.observer_xz;
    this._applyFog();
    this.scaleChanged();
  }

  _applyFog() {
    const far = this.terrain ? Math.max(this.fogFar || 8000, this.terrain.radius * 2.5) : (this.fogFar || 8000);
    this.scene.fog.near = far * 0.3;
    this.scene.fog.far = far;
  }

  async viewChanged() {
    if (!this.track) return;
    const key = JSON.stringify([this.app.crop]);
    if (key === this._cropKey) return;
    this._cropKey = key;
    await this.updateRange(false);
  }

  // ---- rocket -----------------------------------------------------------------------------
  dims() { const L = +this.lenIn.value || 1.5; return [L, Math.min((+this.diaIn.value || 10) / 100, L / 3)]; }

  async rebuildRocket() {
    const [L, D] = this.dims();
    const m = await py("f3_rocket", { length: L, diameter: D });
    for (const c of [...this.rocket.children]) if (c !== this.boardCam) { c.geometry.dispose(); this.rocket.remove(c); }
    const mats = {
      body: new THREE.MeshStandardMaterial({ color: "#f2f1ed", roughness: 0.38, side: THREE.DoubleSide }),
      nose: new THREE.MeshStandardMaterial({ color: "#e0652b", roughness: 0.35, side: THREE.DoubleSide }),
      fin: new THREE.MeshStandardMaterial({ color: "#2c2d30", roughness: 0.5, side: THREE.DoubleSide }),
      fin1: new THREE.MeshStandardMaterial({ color: "#d23c3c", roughness: 0.5, side: THREE.DoubleSide }),
      flame: new THREE.MeshBasicMaterial({ color: "#ffc061", transparent: true, opacity: 0.85, side: THREE.DoubleSide }),
    };
    for (const [k, mesh] of Object.entries(m)) {
      const obj = new THREE.Mesh(meshGeom(mesh), mats[k]);
      obj.name = k;
      if (k === "flame") this.flame = obj;
      this.rocket.add(obj);
    }
    const c = await py("f3_cameras", { length: L, diameter: D, scale: +this.scaleIn.value || 1 });
    this.boardCam.position.set(...c.onboard_pos);
    const [w, x, y, z] = c.onboard_quat;
    this.boardCam.quaternion.set(x, y, z, w);
    this.scaleChanged();
  }

  async scaleChanged() {
    const [L, D] = this.dims(), s = +this.scaleIn.value || 1;
    this.rocket.scale.setScalar(s);
    const c = await py("f3_cameras", { length: L, diameter: D, scale: s });
    this.cam.defChase = this.cam.chase = c.chase;
    const hgt = L * s * 1.35;
    this.rail.scale.set(0.04 * s, hgt, 0.04 * s);
    this.rail.position.set(-(D / 2 * 1.6) * s, hgt / 2, 0);
    this._placeObserver();
    this.apply();
  }

  _placeObserver() {
    if (!this.observerXZ) return;
    const [x, z] = this.observerXZ;
    this.observerPos = new THREE.Vector3(x, this.groundAt(x, z) + 1.7, z);
  }

  // ---- time -------------------------------------------------------------------------------
  togglePlay() {
    if (!this.track) return;
    this.playing = !this.playing;
    if (this.playing && this.t >= this.range[1] - 1e-6) this.t = this.range[0];
    this._last = performance.now();
    this.playBtn.textContent = this.playing ? "⏸" : "▶";
  }

  graphCursor(t) {
    if (this.prefs.sync && !this.playing && this.track && !this._fromSelf) this.setTime(t, { fromGraph: true });
  }

  setTime(t, { fromSlider = false, fromGraph = false } = {}) {
    if (!this.track) return;
    const [a, b] = this.range;
    this.t = Math.min(Math.max(t, a), b);
    if (!fromSlider) this.slider.value = b > a ? Math.round((this.t - a) / (b - a) * 10000) : 0;
    this.apply();
    if (this.prefs.sync && !fromGraph) { this._fromSelf = true; this.app.setTimeMarker(this.t); this._fromSelf = false; }
  }

  // interpolated position / attitude at t (track arrays from Python, blended like Track.sample)
  sample(t) {
    const tr = this.track, T = tr.t, n = T.length;
    if (n < 2) return { p: [tr.p[0], tr.p[1], tr.p[2]], q: [tr.q[0], tr.q[1], tr.q[2], tr.q[3]], i: 0 };
    let i = Math.min(Math.max(upper(T, t) - 1, 0), n - 2);
    const t0 = T[i], t1 = T[i + 1];
    const f = t1 > t0 ? Math.min(Math.max((t - t0) / (t1 - t0), 0), 1) : 0;
    const p = [0, 1, 2].map((k) => tr.p[i * 3 + k] * (1 - f) + tr.p[(i + 1) * 3 + k] * f);
    const q = [0, 1, 2, 3].map((k) => tr.q[i * 4 + k] * (1 - f) + tr.q[(i + 1) * 4 + k] * f);
    const nq = Math.hypot(...q) || 1;
    return { p, q: q.map((v) => v / nq), i: f < 0.5 ? i : i + 1 };
  }

  apply() {
    const tr = this.track;
    if (!tr) return;
    const { p, q, i } = this.sample(this.t);
    const [L] = this.dims(), s = +this.scaleIn.value || 1;
    this.rocket.position.set(...p);
    this.rocket.quaternion.set(q[1], q[2], q[3], q[0]);
    this.center = new THREE.Vector3(0, L * s / 2, 0).applyQuaternion(this.rocket.quaternion).add(this.rocket.position);
    const state = tr.state ? tr.state[i] : null;
    if (this.flame) this.flame.visible = state === 1;
    // flown path up to the rocket, its ground track, the drop line
    const [a, b] = this.path;
    const k0 = lower(this.decT, a), k1 = upper(this.decT, Math.min(this.t, b));
    this.pathLine.geometry.setDrawRange(k0, Math.max(0, k1 - k0));
    this.groundLine.geometry.setDrawRange(k0, Math.max(0, k1 - k0));
    const inPath = this.t >= a && this.t <= b;
    const tp = this.tail.geometry.attributes.position.array, tc = this.tail.geometry.attributes.color.array;
    if (inPath && k1 > k0) {
      const last = (k1 - 1) * 3;
      tp.set([this.decPos[last], this.decPos[last + 1], this.decPos[last + 2], ...p]);
      const rgba = this.C.state_rgba[String(state)] || [0.85, 0.85, 0.85, 1];
      tc.set([...rgba.slice(0, 3), ...rgba.slice(0, 3)]);
      this.tail.geometry.setDrawRange(0, 2);
    } else this.tail.geometry.setDrawRange(0, 0);
    this.tail.geometry.attributes.position.needsUpdate = true;
    this.tail.geometry.attributes.color.needsUpdate = true;
    const below = this.groundAt(p[0], p[2]) + 0.15;
    const dp = this.drop.geometry.attributes.position.array;
    dp.set([...p, p[0], below, p[2]]);
    this.drop.geometry.setDrawRange(0, inPath ? 2 : 0);
    this.drop.geometry.attributes.position.needsUpdate = true;
    const rel = tr.launch !== null && tr.launch !== undefined ? `   T${this.t - tr.launch >= 0 ? "+" : ""}${(this.t - tr.launch).toFixed(2)}` : "";
    this.timeLbl.textContent = `t = ${this.t.toFixed(2).padStart(8)} s${rel}`;
    this._hudWanted = { i, p, below };
    this._requestHud();
  }

  async _requestHud() {
    if (this._hudBusy || !this._hudWanted) return;
    const { i, p, below } = this._hudWanted;
    this._hudWanted = null;
    this._hudBusy = true;
    try {
      const r = await py("f3_hud", { id: this.dsId, i, p, ground_y: this.terrain ? below : null });
      this.hud.innerHTML = r.lines.map((l, k) => (k === 0 && r.has_state ? `<span class="state">${l}</span>` : l.replace(/&/g, "&amp;").replace(/</g, "&lt;"))).join("\n");
      this.hud.style.display = "";
    } catch { /* file closed */ }
    this._hudBusy = false;
    if (this._hudWanted) this._requestHud();
  }

  showNotice(text) { this.notice.textContent = text; this.notice.style.display = text ? "" : "none"; }

  // ---- render loop ------------------------------------------------------------------------
  _loop(now) {
    this._raf = requestAnimationFrame(this._loop);
    if (this.win.el.classList.contains("minimized")) return;
    const el = this.view, w = el.clientWidth, hh = el.clientHeight;
    if (w < 2 || hh < 2) return;
    if (this._w !== w || this._h !== hh) { this.renderer.setSize(w, hh); this._w = w; this._h = hh; }
    if (this.playing) {
      const dt = Math.min((now - this._last) / 1000, 0.25);
      this._last = now;
      let t = this.t + dt * (+this.speedSel.value || 1);
      if (t >= this.range[1]) {
        if (this.prefs.loop) t = this.range[0];
        else { t = this.range[1]; this.togglePlay(); }
      }
      this.setTime(t);
    }
    const c = this.cam;
    let cam = this.camera;
    const center = this.center || new THREE.Vector3(0, 0.75, 0);
    if (c.mode <= 1) {
      const target = c.mode === 1 && this.overviewTarget ? this.overviewTarget : center;
      const d = c.mode === 1 ? c.overview : c.chase;
      const yaw = THREE.MathUtils.degToRad(c.yaw), pitch = THREE.MathUtils.degToRad(c.pitch);
      cam.position.set(target.x + d * Math.cos(pitch) * Math.sin(yaw), target.y + d * Math.sin(pitch), target.z + d * Math.cos(pitch) * Math.cos(yaw));
      cam.fov = 50;
      cam.near = Math.max(0.02, d / 400);
      cam.far = Math.max(80000, d * 30);
      cam.lookAt(target);
    } else if (c.mode === 2) {
      const obs = this.observerPos || new THREE.Vector3(0, 1.7, 150);
      cam.position.copy(obs);
      const [L] = this.dims(), s = +this.scaleIn.value || 1;
      const dist = Math.max(1, center.distanceTo(obs));
      const fov = this.prefs.autozoom ? 2 * Math.atan(L * s / 0.12 / 2 / dist) * 180 / Math.PI : 50;
      cam.fov = Math.max(0.3, Math.min(100, fov * c.obsZoom));
      cam.near = 0.5; cam.far = 80000;
      cam.lookAt(center);
    } else cam = this.boardCam;
    cam.aspect = w / hh;
    cam.updateProjectionMatrix();
    this.sky.position.copy(cam.getWorldPosition(new THREE.Vector3()));
    this.sky.scale.setScalar(cam.far * 0.9);
    this.renderer.render(this.scene, cam);
    this._drawNorth();
    this.help.textContent = c.mode <= 1 ? "Drag: orbit   Wheel: zoom   Double-click: reset view   Space: play" : c.mode === 2 ? "Wheel: zoom   Double-click: reset zoom" : "Onboard camera, looking toward the tail";
  }

  _drawNorth() {
    const show = this.cam.mode <= 1;
    this.north.style.display = show ? "" : "none";
    if (!show || this._northYaw === this.cam.yaw) return;
    this._northYaw = this.cam.yaw;
    const g = this.north.getContext("2d");
    g.clearRect(0, 0, 88, 88);
    g.fillStyle = "rgba(16,19,22,0.7)";
    g.beginPath(); g.arc(44, 44, 44, 0, 7); g.fill();
    g.save(); g.translate(44, 44); g.rotate(THREE.MathUtils.degToRad(this.cam.yaw));
    g.fillStyle = "#ff8a5c"; g.font = "bold 24px system-ui"; g.textAlign = "center"; g.textBaseline = "middle";
    g.fillText("N", 0, -26);
    g.fillStyle = "#f0efec"; g.fillRect(-2, -10, 4, 34);
    g.restore();
  }

  // ---- terrain ----------------------------------------------------------------------------
  groundAt(x, z) {
    const T = this.terrain;
    if (!T) return 0;
    const G = T.grid, R = T.radius;
    const col = (x + R) / (2 * R) * (G - 1), row = (z + R) / (2 * R) * (G - 1);
    if (!(col >= 0 && col <= G - 1 && row >= 0 && row <= G - 1)) return T.hmin;
    const c0 = Math.min(Math.floor(col), G - 2), r0 = Math.min(Math.floor(row), G - 2), fx = col - c0, fy = row - r0, H = T.heights;
    const v = H[r0 * G + c0] * (1 - fx) * (1 - fy) + H[r0 * G + c0 + 1] * fx * (1 - fy) + H[(r0 + 1) * G + c0] * (1 - fx) * fy + H[(r0 + 1) * G + c0 + 1] * fx * fy;
    return Number.isFinite(v) ? v : T.hmin;
  }

  async _mosaic(z, url, [x0, y0, x1, y1], progress) {
    const W = (x1 - x0 + 1) * 256, H = (y1 - y0 + 1) * 256;
    const c = document.createElement("canvas");
    c.width = W; c.height = H;
    const g = c.getContext("2d", { willReadFrequently: true });
    const jobs = [];
    let done = 0, total = (x1 - x0 + 1) * (y1 - y0 + 1);
    for (let ty = y0; ty <= y1; ty++) for (let tx = x0; tx <= x1; tx++) {
      const u = url.replace("{z}", z).replace("{x}", tx).replace("{y}", ty);
      jobs.push(fetch(u, { mode: "cors" }).then((r) => { if (!r.ok) throw new Error(`${r.status} for ${u}`); return r.blob(); })
        .then((b) => createImageBitmap(b, { colorSpaceConversion: "none", premultiplyAlpha: "none" }))
        .then((img) => { g.drawImage(img, (tx - x0) * 256, (ty - y0) * 256); progress(++done, total); }));
    }
    await Promise.all(jobs);
    return { canvas: c, ox: x0 * 256, oy: y0 * 256 };
  }

  async loadTerrain() {
    const site = await py("f3_parse_latlon", { text: this.siteIn.value });
    if (!site) { this.siteStatus.innerHTML = "<span class='red'>Enter the launch location as \"lat, lon\" in decimal degrees.</span>"; return; }
    const P = this.prefs;
    P.site = this.siteIn.value; P.radius = +this.radiusIn.value || 0; P.imagery = this.imagerySel.value;
    store.set("3d", P);
    let radius = P.radius * 1000;
    if (radius <= 0) radius = this.track ? this.track.auto_radius : 3000;
    const [lat, lon] = site;
    this.loadBtn.disabled = true;
    this.siteStatus.textContent = `Loading ${(radius / 1000).toFixed(1)} km around ${lat.toFixed(5)}, ${lon.toFixed(5)}…`;
    try {
      const plan = await py("f3_terrain_plan", { lat, lon, radius, imagery: P.imagery });
      const prog = (what) => (d, n) => this.showNotice(`Downloading ${what} tiles ${d}/${n}…`);
      const elev = await this._mosaic(plan.elev.z, plan.elev.url, plan.elev.rect, prog("elevation"));
      let img = null, note = "";
      if (plan.img) {
        try { img = await this._mosaic(plan.img.z, plan.img.url, plan.img.rect, prog("imagery")); }
        catch (e) { note = "imagery unavailable, showing shaded relief"; console.warn(e); }
      }
      this.showNotice("Building terrain…");
      const ec = elev.canvas;
      const rgba = ec.getContext("2d").getImageData(0, 0, ec.width, ec.height).data;
      const path = `/data/elev_${Date.now()}.rgba`;
      await writeFile(path, rgba.buffer.slice(0));
      const T = await py("f3_terrain", { lat, lon, radius, z: plan.elev.z, ox: elev.ox, oy: elev.oy, width: ec.width, height: ec.height, rgba_path: path, imagery: img ? [plan.img.z, img.ox, img.oy] : null });
      // texture
      const tex = document.createElement("canvas");
      if (img) {
        const [x, y, w, hh] = T.image_rect;
        tex.width = Math.min(4096, Math.max(256, Math.round(w))); tex.height = Math.min(4096, Math.max(256, Math.round(hh)));
        tex.getContext("2d").drawImage(img.canvas, x, y, w, hh, 0, 0, tex.width, tex.height);
      } else {
        const G = T.grid;
        tex.width = G; tex.height = G;
        const id = tex.getContext("2d").createImageData(G, G);
        for (let k = 0; k < G * G; k++) { id.data[k * 4] = T.relief[k * 3]; id.data[k * 4 + 1] = T.relief[k * 3 + 1]; id.data[k * 4 + 2] = T.relief[k * 3 + 2]; id.data[k * 4 + 3] = 255; }
        tex.getContext("2d").putImageData(id, 0, 0);
      }
      const texture = new THREE.CanvasTexture(tex);
      texture.colorSpace = THREE.SRGBColorSpace;
      texture.anisotropy = 8;
      if (this.terrainMesh) { this.scene.remove(this.terrainMesh); this.terrainMesh.geometry.dispose(); this.terrainMesh.material.map?.dispose(); this.terrainMesh.material.dispose(); }
      this.terrainMesh = new THREE.Mesh(meshGeom(T), new THREE.MeshLambertMaterial({ map: texture, color: 0xc8c8c8, side: THREE.DoubleSide }));
      this.scene.add(this.terrainMesh);
      this.terrain = T;
      this.floor.position.y = T.hmin - 1.02;
      this.floorMat.color.set("#7a8569");
      this.grid.visible = false;
      const label = this.C.imagery.find(([k]) => k === P.imagery);
      this.attrib.textContent = [this.C.elev_attribution, img && label ? label[2] : ""].filter(Boolean).join("  ·  ");
      this.siteStatus.textContent = T.status + (note ? ` (${note})` : "");
      this._applyFog();
      this._placeObserver();
      this._groundTrack();
      this.apply();
    } catch (e) {
      this.siteStatus.innerHTML = `<span class="red">${String(e.message || e).replace(/</g, "&lt;")}</span> Keeping the current ground.`;
    }
    this.showNotice("");
    this.loadBtn.disabled = false;
  }

  clearTerrain() {
    if (this.terrainMesh) { this.scene.remove(this.terrainMesh); this.terrainMesh.geometry.dispose(); this.terrainMesh.material.dispose(); this.terrainMesh = null; }
    this.terrain = null;
    this.floor.position.y = -0.02;
    this.floorMat.color.set("#a3ab95");
    this.grid.visible = this.prefs.grid;
    this.attrib.textContent = "";
    this.siteStatus.textContent = "Blank floor.";
    this._applyFog();
    this._placeObserver();
    this._groundTrack();
    this.apply();
  }

  close() {
    cancelAnimationFrame(this._raf);
    for (const f of this.offs) f();
    this.renderer.dispose();
    instance = null;
  }
}

function lower(a, v) { let lo = 0, hi = a.length; while (lo < hi) { const m = (lo + hi) >> 1; if (a[m] < v) lo = m + 1; else hi = m; } return lo; }
function upper(a, v) { let lo = 0, hi = a.length; while (lo < hi) { const m = (lo + hi) >> 1; if (a[m] <= v) lo = m + 1; else hi = m; } return lo; }
