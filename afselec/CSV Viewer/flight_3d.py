"""
3D flight replay for the AFS Flight Data Viewer (desktop).

Plays a nav log back as a 3D rocket flying over the ground. The default scene is a blank floor under
a sky. Give a launch site (latitude, longitude) to replace the floor with real terrain: elevation
from the AWS Terrain Tiles (Terrarium) and satellite / street-map imagery, cached on disk after the
first download.

The track, rocket meshes, terrain maths, camera framing and HUD text are afs_core/flight3d_model.py
(shared with the web viewer). The scene itself lives in flight_3d.qml (Qt Quick 3D); this module
feeds it data.
"""
from __future__ import annotations

import hashlib
import os

import numpy as np
from PySide6 import QtCore, QtGui, QtNetwork, QtWidgets
from PySide6.QtQml import QmlElement
from PySide6.QtQuick import QQuickWindow, QSGRendererInterface
from PySide6.QtQuick3D import QQuick3DGeometry
from PySide6.QtQuickWidgets import QQuickWidget

from afs_core.flight3d_model import (
    CAMERAS, ELEV_ATTRIBUTION, IMAGERY, SPEEDS, STATE_RGBA, TERRAIN_GRID, Terrain, Track, auto_terrain_radius,
    best_3d_dataset, chase_distance, frame_scene, gps_from_dataset, heights_from_elevation, hud_lines,
    imagery_rect, launch_time, onboard_camera, parse_latlon, path_span, playback_range, qrotate, relief_rgb,
    rocket_meshes, terrain_plan, terrain_status, usable_for_3d)

Qt = QtCore.Qt
HERE = os.path.dirname(os.path.abspath(__file__))

QML_IMPORT_NAME = "AFS"
QML_IMPORT_MAJOR_VERSION = 1

USER_AGENT = b"AFS-FlightViewer/1.0 (Qt)"


# ----------------------------------------------------------------------------------------------
# Geometry fed from Python into QML
# ----------------------------------------------------------------------------------------------
@QmlElement
class MeshGeometry(QQuick3DGeometry):
    """Triangles or lines from numpy arrays (positions, optional normals / uv / rgba colors)."""

    def set_mesh(self, pos, normal=None, uv=None, color=None, index=None, mode="triangles"):
        A = QQuick3DGeometry.Attribute
        self.clear()
        pos = np.asarray(pos, np.float32).reshape(-1, 3)
        if len(pos) == 0:
            self.setVertexData(QtCore.QByteArray())
            self.update()
            return
        parts, offset = [pos], 12
        self.addAttribute(A.Semantic.PositionSemantic, 0, A.ComponentType.F32Type)
        for arr, width, sem in ((normal, 3, A.Semantic.NormalSemantic), (uv, 2, A.Semantic.TexCoord0Semantic),
                                (color, 4, A.Semantic.ColorSemantic)):
            if arr is not None:
                parts.append(np.asarray(arr, np.float32).reshape(-1, width))
                self.addAttribute(sem, offset, A.ComponentType.F32Type)
                offset += width * 4
        data = np.ascontiguousarray(np.hstack(parts), np.float32)
        self.setStride(offset)
        self.setVertexData(QtCore.QByteArray(data.tobytes()))
        if index is not None:
            self.addAttribute(A.Semantic.IndexSemantic, 0, A.ComponentType.U32Type)
            self.setIndexData(QtCore.QByteArray(np.ascontiguousarray(index, np.uint32).tobytes()))
        P = QQuick3DGeometry.PrimitiveType
        self.setPrimitiveType({"triangles": P.Triangles, "lines": P.Lines, "strip": P.LineStrip}[mode])
        lo, hi = pos.min(axis=0), pos.max(axis=0)
        self.setBounds(QtGui.QVector3D(*map(float, lo)), QtGui.QVector3D(*map(float, hi)))
        self.update()



def image_to_rgb(img: QtGui.QImage) -> np.ndarray:
    img = img.convertToFormat(QtGui.QImage.Format.Format_RGB32)
    w, h = img.width(), img.height()
    a = np.frombuffer(img.constBits(), np.uint8, count=img.sizeInBytes()).reshape(h, img.bytesPerLine())
    a = a[:, : w * 4].reshape(h, w, 4)
    return a[..., [2, 1, 0]].astype(np.float64)     # BGRA in memory -> RGB



# ----------------------------------------------------------------------------------------------
# Terrain: elevation + imagery tiles around a launch site
# ----------------------------------------------------------------------------------------------
class TerrainLoader(QtCore.QObject):
    """Downloads (or reads from the disk cache) the tiles around a site and builds a Terrain."""
    done = QtCore.Signal(object)
    failed = QtCore.Signal(str)
    progress = QtCore.Signal(str)

    GRID = TERRAIN_GRID

    def __init__(self, parent=None):
        super().__init__(parent)
        self.nam = QtNetwork.QNetworkAccessManager(self)
        base = QtCore.QStandardPaths.writableLocation(QtCore.QStandardPaths.StandardLocation.CacheLocation)
        self.cache = os.path.join(base or os.path.join(HERE, ".cache"), "afs_tiles")
        os.makedirs(self.cache, exist_ok=True)
        self.job = 0
        self.replies = []

    def cancel(self):
        self.job += 1
        for r in self.replies:
            try:
                r.abort()
            except RuntimeError:
                pass
        self.replies = []

    def load(self, lat, lon, radius, imagery):
        self.cancel()
        job = self.job
        self.req = dict(lat=lat, lon=lon, R=radius, imagery=imagery)
        self.plan = terrain_plan(lat, lon, radius, imagery)
        self.tiles = {}            # (kind, x, y) -> QImage or None
        self.pending = 0
        self.errors = []
        for kind, (z, url, (x0, y0, x1, y1)) in self.plan.items():
            for ty in range(y0, y1 + 1):
                for tx in range(x0, x1 + 1):
                    path = os.path.join(self.cache, kind if kind == "elev" else imagery, str(z), str(tx), f"{ty}.img")
                    img = QtGui.QImage(path) if os.path.exists(path) else QtGui.QImage()
                    if not img.isNull():
                        self.tiles[(kind, tx, ty)] = img
                        continue
                    self.pending += 1
                    req = QtNetwork.QNetworkRequest(QtCore.QUrl(url.format(z=z, x=tx, y=ty)))
                    req.setRawHeader(b"User-Agent", USER_AGENT)
                    req.setTransferTimeout(20000)
                    reply = self.nam.get(req)
                    self.replies.append(reply)
                    reply.finished.connect(lambda r=reply, k=kind, x=tx, y=ty, p=path, j=job:
                                           self._got(r, k, x, y, p, j))
        self.total = self.pending
        if self.pending == 0:
            QtCore.QTimer.singleShot(0, lambda: self._finish(job))
        else:
            self.progress.emit(f"Downloading terrain… 0 / {self.total} tiles")

    def _got(self, reply, kind, tx, ty, path, job):
        reply.deleteLater()
        if job != self.job:
            return
        if reply in self.replies:
            self.replies.remove(reply)
        img = QtGui.QImage()
        if reply.error() == QtNetwork.QNetworkReply.NetworkError.NoError:
            data = bytes(reply.readAll())
            img = QtGui.QImage.fromData(data)
            if not img.isNull():
                os.makedirs(os.path.dirname(path), exist_ok=True)
                try:
                    with open(path, "wb") as f:
                        f.write(data)
                except OSError:
                    pass
        else:
            self.errors.append(reply.errorString())
        self.tiles[(kind, tx, ty)] = None if img.isNull() else img
        self.pending -= 1
        self.progress.emit(f"Downloading terrain… {self.total - self.pending} / {self.total} tiles")
        if self.pending == 0:
            self._finish(job)

    def _mosaic(self, kind):
        z, _url, (x0, y0, x1, y1) = self.plan[kind]
        img = QtGui.QImage((x1 - x0 + 1) * 256, (y1 - y0 + 1) * 256, QtGui.QImage.Format.Format_RGB32)
        img.fill(QtGui.QColor("#808080") if kind == "img" else QtGui.QColor(128, 0, 0))   # 128,0,0 = sea level
        missing = 0
        p = QtGui.QPainter(img)
        for ty in range(y0, y1 + 1):
            for tx in range(x0, x1 + 1):
                t = self.tiles.get((kind, tx, ty))
                if t is None:
                    missing += 1
                    continue
                p.drawImage(QtCore.QRect((tx - x0) * 256, (ty - y0) * 256, 256, 256), t)
        p.end()
        return img, z, x0 * 256, y0 * 256, missing, (x1 - x0 + 1) * (y1 - y0 + 1)

    def _finish(self, job):
        if job != self.job:
            return
        lat, lon, R = self.req["lat"], self.req["lon"], self.req["R"]
        try:
            img, z, ox, oy, missing, count = self._mosaic("elev")
            if missing == count:
                why = self.errors[0] if self.errors else "no tiles"
                self.failed.emit(f"Couldn't download elevation data ({why}).")
                return
            G = self.GRID
            h, pad = heights_from_elevation(image_to_rgb(img), z, ox, oy, lat, lon, R, G)
            attribution = ELEV_ATTRIBUTION
            texture, note = None, ""
            if "img" in self.plan:
                timg, zi, iox, ioy, imiss, icount = self._mosaic("img")
                if imiss < icount:
                    rect = QtCore.QRectF(*imagery_rect(lat, lon, R, zi, iox, ioy)).toAlignedRect()
                    crop = timg.copy(rect)
                    size = min(4096, max(crop.width(), crop.height()))
                    texture = crop.scaled(size, size, Qt.AspectRatioMode.IgnoreAspectRatio,
                                          Qt.TransformationMode.SmoothTransformation)
                    attribution = IMAGERY[self.req["imagery"]][2] + "  ·  " + attribution
                    if imiss:
                        note = f"{imiss} of {icount} imagery tiles missing"
                else:
                    note = "imagery unavailable, showing shaded relief"
            if texture is None:
                texture = relief_image(h, 2 * R / (G - 1))
            key = hashlib.md5(f"{lat:.6f},{lon:.6f},{R:.0f},{self.req['imagery']}".encode()).hexdigest()[:12]
            tex_path = os.path.join(self.cache, f"terrain_{key}.jpg")
            texture.save(tex_path, "JPG", 92)
            terrain = Terrain(lat, lon, R, h, pad, tex_path, attribution)
            terrain.note = note
            self.done.emit(terrain)
        except Exception as exc:   # bad data shouldn't take the window down
            self.failed.emit(f"Terrain failed: {exc}")


def relief_image(h, cell):
    """Hillshaded, elevation-tinted texture from a height grid."""
    rgb = relief_rgb(h, cell)
    img = QtGui.QImage(rgb.data, rgb.shape[1], rgb.shape[0], rgb.shape[1] * 3, QtGui.QImage.Format.Format_RGB888).copy()
    return img.scaled(1024, 1024, Qt.AspectRatioMode.IgnoreAspectRatio, Qt.TransformationMode.SmoothTransformation)


# ----------------------------------------------------------------------------------------------
# The widget (hosted in a ToolWindow by flight_viewer.py)
# ----------------------------------------------------------------------------------------------
_api_set = False


def _use_opengl():
    """Lines are only drawn wider than 1 px on OpenGL; must run before the first Quick window."""
    global _api_set
    if not _api_set:
        if not os.environ.get("QSG_RHI_BACKEND"):
            QQuickWindow.setGraphicsApi(QSGRendererInterface.GraphicsApi.OpenGL)
        _api_set = True


class Flight3DView(QtWidgets.QWidget):
    def __init__(self, main, parent=None):
        super().__init__(parent)
        _use_opengl()
        self.main = main
        self.settings = main.settings
        self.track: Track | None = None
        self.terrain: Terrain | None = None
        self.flight = None                # (launch, landing) of the current file
        self.t = 0.0
        self.range = (0.0, 1.0)
        self.playing = False
        self._last_tick = QtCore.QElapsedTimer()
        self.timer = QtCore.QTimer(self)
        self.timer.setInterval(15)
        self.timer.timeout.connect(self._tick)
        self.loader = TerrainLoader(self)
        self.loader.done.connect(self._terrain_ready)
        self.loader.failed.connect(self._terrain_failed)
        self.loader.progress.connect(lambda s: self._set_notice(s))

        self.quick = QQuickWidget(self)
        self.quick.setResizeMode(QQuickWidget.ResizeMode.SizeRootObjectToView)
        self.quick.setSource(QtCore.QUrl.fromLocalFile(os.path.join(HERE, "flight_3d.qml")))
        self.quick.setMinimumSize(400, 300)
        self.root = self.quick.rootObject()
        if self.root is None:
            errs = "\n".join(e.toString() for e in self.quick.errors())
            raise RuntimeError(f"3D scene failed to load:\n{errs}")
        self.geom = {name: self.root.findChild(QtCore.QObject, name) for name in
                     ("terrainGeom", "futureGeom", "pathGeom", "groundGeom", "dropGeom",
                      "bodyGeom", "noseGeom", "finGeom", "fin1Geom", "flameGeom")}

        self._build_ui()
        self._load_prefs()
        self._fill_datasets()
        self._rebuild_rocket()
        main_listen = getattr(parent, "listen", None)
        if main_listen:
            main_listen(main.files_changed, self._files_changed)
            main_listen(main.view_changed, self._view_changed)
            if hasattr(main, "cursor_moved"):
                main_listen(main.cursor_moved, self._graph_cursor)

    # ---- UI ------------------------------------------------------------------------------------
    def _build_ui(self):
        outer = QtWidgets.QHBoxLayout(self)
        outer.setContentsMargins(6, 6, 6, 6)
        left = QtWidgets.QVBoxLayout()
        left.addWidget(self.quick, 1)

        bar = QtWidgets.QHBoxLayout()
        self.play_btn = QtWidgets.QToolButton()
        self.play_btn.setText("▶")
        self.play_btn.setToolTip("Play / pause (Space)")
        self.play_btn.setFixedWidth(34)
        self.play_btn.clicked.connect(self.toggle_play)
        self.start_btn = QtWidgets.QToolButton()
        self.start_btn.setText("⏮")
        self.start_btn.setToolTip("Back to the start (Home)")
        self.start_btn.clicked.connect(lambda: self.set_time(self.range[0]))
        self.slider = QtWidgets.QSlider(Qt.Orientation.Horizontal)
        self.slider.setRange(0, 10000)
        self.slider.valueChanged.connect(self._slider_moved)
        self.time_lbl = QtWidgets.QLabel("—")
        self.time_lbl.setMinimumWidth(170)
        self.time_lbl.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.SystemFont.FixedFont))
        self.speed = QtWidgets.QComboBox()
        for s in SPEEDS:
            self.speed.addItem(f"{s:g}×", s)
        self.speed.setCurrentIndex(SPEEDS.index(1))
        self.speed.setToolTip("Playback speed")
        bar.addWidget(self.start_btn)
        bar.addWidget(self.play_btn)
        bar.addWidget(self.slider, 1)
        bar.addWidget(self.time_lbl)
        bar.addWidget(self.speed)
        left.addLayout(bar)
        outer.addLayout(left, 1)

        side = QtWidgets.QWidget()
        side.setFixedWidth(300)
        form = QtWidgets.QVBoxLayout(side)
        form.setContentsMargins(4, 0, 0, 0)

        g = QtWidgets.QGroupBox("Flight")
        gl = QtWidgets.QFormLayout(g)
        self.ds_combo = QtWidgets.QComboBox()
        self.ds_combo.currentIndexChanged.connect(self._dataset_changed)
        self.event_combo = QtWidgets.QComboBox()
        self.event_combo.activated.connect(self._jump_event)
        self.loop_cb = QtWidgets.QCheckBox("Loop playback")
        self.flightonly_cb = QtWidgets.QCheckBox("Play launch → landing only")
        self.flightonly_cb.setToolTip("Auto-crop the replay to the flight (from flight_state, else the "
                                      "accelerometers / altitude), on top of the main window's crop")
        self.flightonly_cb.toggled.connect(self._flightonly_changed)
        self.sync_cb = QtWidgets.QCheckBox("Sync with graph cursor")
        self.sync_cb.setToolTip("Hovering the graphs moves the rocket there (while paused), and the "
                                "graphs' cursor and readout follow the replay")
        gl.addRow("File", self.ds_combo)
        gl.addRow("Jump to", self.event_combo)
        gl.addRow(self.flightonly_cb)
        gl.addRow(self.loop_cb)
        gl.addRow(self.sync_cb)
        form.addWidget(g)

        g = QtWidgets.QGroupBox("Camera")
        gl = QtWidgets.QFormLayout(g)
        self.cam_combo = QtWidgets.QComboBox()
        self.cam_combo.addItems(CAMERAS)
        self.cam_combo.setToolTip("Chase: orbit the rocket · Overview: orbit the whole flight · "
                                  "Ground observer: tracking camera beside the pad · Onboard: looking aft")
        self.cam_combo.currentIndexChanged.connect(self._camera_changed)
        self.autozoom_cb = QtWidgets.QCheckBox("Auto-zoom (ground observer)")
        self.autozoom_cb.toggled.connect(lambda on: self.root.setProperty("autoZoom", on))
        reset = QtWidgets.QPushButton("Reset view")
        reset.clicked.connect(lambda: self.root.resetCamera())
        gl.addRow("View", self.cam_combo)
        gl.addRow(self.autozoom_cb)
        gl.addRow(reset)
        form.addWidget(g)

        g = QtWidgets.QGroupBox("Rocket && scene")
        gl = QtWidgets.QFormLayout(g)
        self.len_spin = QtWidgets.QDoubleSpinBox()
        self.len_spin.setRange(0.1, 20)
        self.len_spin.setDecimals(2)
        self.len_spin.setSingleStep(0.1)
        self.len_spin.setSuffix(" m")
        self.dia_spin = QtWidgets.QDoubleSpinBox()
        self.dia_spin.setRange(1, 100)
        self.dia_spin.setDecimals(1)
        self.dia_spin.setSuffix(" cm")
        self.scale_spin = QtWidgets.QDoubleSpinBox()
        self.scale_spin.setRange(1, 500)
        self.scale_spin.setDecimals(0)
        self.scale_spin.setSuffix(" ×")
        self.scale_spin.setToolTip("Draw the rocket bigger than life so it stays visible from far away")
        for w in (self.len_spin, self.dia_spin):
            w.valueChanged.connect(self._rebuild_rocket)
        self.scale_spin.valueChanged.connect(self._scale_changed)
        self.future_cb = QtWidgets.QCheckBox("Whole flight path")
        self.pathflight_cb = QtWidgets.QCheckBox("Path launch → landing only")
        self.pathflight_cb.setToolTip("Draw the path, ground track and drop line only between launch and "
                                      "landing (hides pad drift and post-landing EKF wander)")
        self.pathflight_cb.toggled.connect(self._path_span_changed)
        self.ground_cb = QtWidgets.QCheckBox("Ground track && drop line")
        self.grid_cb = QtWidgets.QCheckBox("Grid on the floor")
        self.future_cb.toggled.connect(lambda on: self.root.setProperty("showFuture", on))
        self.ground_cb.toggled.connect(lambda on: self.root.setProperty("showGroundTrack", on))
        self.grid_cb.toggled.connect(lambda on: self.root.setProperty("showGrid", on))
        gl.addRow("Length", self.len_spin)
        gl.addRow("Diameter", self.dia_spin)
        gl.addRow("Draw size", self.scale_spin)
        gl.addRow(self.future_cb)
        gl.addRow(self.pathflight_cb)
        gl.addRow(self.ground_cb)
        gl.addRow(self.grid_cb)
        legend = QtWidgets.QLabel(
            "<span style='color:#ff7330'>■</span> powered &nbsp;<span style='color:#338cff'>■</span> coast "
            "&nbsp;<span style='color:#a87aff'>■</span> descent<br><span style='color:#d23c3c'>■</span> "
            "red fin = board +x side")
        legend.setWordWrap(True)
        gl.addRow(legend)
        form.addWidget(g)

        g = QtWidgets.QGroupBox("Launch site terrain")
        gl = QtWidgets.QFormLayout(g)
        self.site_edit = QtWidgets.QLineEdit()
        self.site_edit.setPlaceholderText("lat, lon  e.g. 32.9401, -106.9196")
        self.site_edit.setToolTip("GPS launch location in decimal degrees (paste from a map app).\n"
                                  "Leave empty for the blank floor.")
        self.site_edit.returnPressed.connect(self.load_terrain)
        self.radius_spin = QtWidgets.QDoubleSpinBox()
        self.radius_spin.setRange(0, 30)
        self.radius_spin.setDecimals(1)
        self.radius_spin.setSingleStep(0.5)
        self.radius_spin.setSuffix(" km")
        self.radius_spin.setSpecialValueText("Auto")
        self.radius_spin.setToolTip("Half-width of the terrain patch around the pad (Auto: from the flight)")
        self.imagery_combo = QtWidgets.QComboBox()
        for key, (label, *_rest) in IMAGERY.items():
            self.imagery_combo.addItem(label, key)
        row = QtWidgets.QHBoxLayout()
        self.load_btn = QtWidgets.QPushButton("Load terrain")
        self.load_btn.clicked.connect(self.load_terrain)
        self.clear_btn = QtWidgets.QPushButton("Blank floor")
        self.clear_btn.clicked.connect(self.clear_terrain)
        row.addWidget(self.load_btn)
        row.addWidget(self.clear_btn)
        self.site_status = QtWidgets.QLabel("Blank floor.")
        self.site_status.setWordWrap(True)
        gl.addRow("Location", self.site_edit)
        gl.addRow("Area", self.radius_spin)
        gl.addRow("Surface", self.imagery_combo)
        gl.addRow(row)
        gl.addRow(self.site_status)
        form.addWidget(g)
        form.addStretch(1)
        outer.addWidget(side)

        for key, fn in (("Space", self.toggle_play), ("Home", lambda: self.set_time(self.range[0])),
                        ("End", lambda: self.set_time(self.range[1])),
                        ("Left", lambda: self.step(-0.1)), ("Right", lambda: self.step(0.1)),
                        ("Shift+Left", lambda: self.step(-1)), ("Shift+Right", lambda: self.step(1))):
            sc = QtGui.QShortcut(QtGui.QKeySequence(key), self)
            sc.setContext(Qt.ShortcutContext.WidgetWithChildrenShortcut)
            sc.activated.connect(fn)

    def _load_prefs(self):
        s = self.settings
        self.len_spin.setValue(float(s.value("3d/length", 1.5)))
        self.dia_spin.setValue(float(s.value("3d/diameter_cm", 10.0)))
        self.scale_spin.setValue(float(s.value("3d/scale", 1.0)))
        self.cam_combo.setCurrentIndex(int(s.value("3d/camera", 0)))
        self.autozoom_cb.setChecked(s.value("3d/autozoom", True, type=bool))
        self.future_cb.setChecked(s.value("3d/future", True, type=bool))
        self.ground_cb.setChecked(s.value("3d/ground", True, type=bool))
        self.grid_cb.setChecked(s.value("3d/grid", False, type=bool))
        self.loop_cb.setChecked(s.value("3d/loop", False, type=bool))
        self.flightonly_cb.setChecked(s.value("3d/flight_only", False, type=bool))
        self.pathflight_cb.setChecked(s.value("3d/path_flight_only", False, type=bool))
        self.sync_cb.setChecked(s.value("3d/sync", True, type=bool))
        self.site_edit.setText(str(s.value("3d/site", "")))
        self.radius_spin.setValue(float(s.value("3d/radius_km", 0.0)))
        i = self.imagery_combo.findData(s.value("3d/imagery", "satellite"))
        self.imagery_combo.setCurrentIndex(max(0, i))
        self.root.setProperty("showFuture", self.future_cb.isChecked())
        self.root.setProperty("showGroundTrack", self.ground_cb.isChecked())
        self.root.setProperty("showGrid", self.grid_cb.isChecked())
        self.root.setProperty("autoZoom", self.autozoom_cb.isChecked())

    def save_prefs(self):
        s = self.settings
        s.setValue("3d/length", self.len_spin.value())
        s.setValue("3d/diameter_cm", self.dia_spin.value())
        s.setValue("3d/scale", self.scale_spin.value())
        s.setValue("3d/camera", self.cam_combo.currentIndex())
        s.setValue("3d/autozoom", self.autozoom_cb.isChecked())
        s.setValue("3d/future", self.future_cb.isChecked())
        s.setValue("3d/ground", self.ground_cb.isChecked())
        s.setValue("3d/grid", self.grid_cb.isChecked())
        s.setValue("3d/loop", self.loop_cb.isChecked())
        s.setValue("3d/flight_only", self.flightonly_cb.isChecked())
        s.setValue("3d/path_flight_only", self.pathflight_cb.isChecked())
        s.setValue("3d/sync", self.sync_cb.isChecked())
        s.setValue("3d/site", self.site_edit.text())
        s.setValue("3d/radius_km", self.radius_spin.value())
        s.setValue("3d/imagery", self.imagery_combo.currentData())

    def shutdown(self):
        self.timer.stop()
        self.loader.cancel()
        self.save_prefs()

    # ---- datasets --------------------------------------------------------------------------
    def _fill_datasets(self):
        cur = self.ds_combo.currentData()
        self.ds_combo.blockSignals(True)
        self.ds_combo.clear()
        for ds in self.main.datasets.values():
            if usable_for_3d(ds):
                self.ds_combo.addItem(ds.label, ds.id)
        best = best_3d_dataset(self.main.datasets)
        i = self.ds_combo.findData(cur if cur is not None else best)
        self.ds_combo.setCurrentIndex(max(0, i))
        self.ds_combo.blockSignals(False)
        self._dataset_changed()

    def _files_changed(self):
        self._fill_datasets()

    def _dataset_changed(self, *_):
        ds = self.main.datasets.get(self.ds_combo.currentData())
        self.track = Track(ds) if ds is not None else None
        if self.track is None or self.track.empty:
            self.root.setProperty("notice", "No position or attitude data (needs north_m, east_m, alt_m "
                                  "and/or qw, qx, qy, qz)" if ds is not None else "Open a nav log first")
            for k in ("futureGeom", "pathGeom", "groundGeom", "dropGeom"):
                self.geom[k].set_mesh([])
            self.root.setProperty("hud", "")
            self.event_combo.clear()
            return
        self._set_notice("")
        self.flight = ds.flight_span() if hasattr(ds, "flight_span") else None
        if not self.site_edit.text().strip():
            gps = gps_from_dataset(ds)
            if gps:
                self.site_edit.setText(f"{gps[0]:.6f}, {gps[1]:.6f}")
        self._update_range()
        self._frame_scene()
        self._refill_events()
        launch = next((t for label, t in self.track.events() if label == "Launch"), None)
        start = max(self.range[0], launch - 2.0) if launch is not None else self.range[0]
        self.set_time(start)

    def _refill_events(self):
        self.event_combo.clear()
        self.event_combo.addItem("Start", self.range[0])
        for label, t in self.track.events():
            if self.range[0] <= t <= self.range[1]:
                self.event_combo.addItem(f"{label}  ({t:.2f} s)", t)
        self.event_combo.addItem("End", self.range[1])

    def _update_range(self):
        self.range = playback_range(self.track, getattr(self.main, "crop", None), self.flight,
                                    self.flightonly_cb.isChecked())

    def path_span(self):
        """Time span the path is drawn over: the playback range, narrowed to the flight if asked."""
        return path_span(self.range, self.flight, self.pathflight_cb.isChecked())

    def _flightonly_changed(self, *_):
        if self.track is None or self.track.empty:
            return
        self._update_range()
        self._refill_events()
        self._frame_scene()
        self.set_time(min(max(self.t, self.range[0]), self.range[1]))

    def _path_span_changed(self, *_):
        if self.track is None or self.track.empty:
            return
        self._rebuild_future()
        self._apply()

    def _view_changed(self):
        if self.track is None or self.track.empty:
            return
        old = self.range
        self._update_range()
        if self.range != old:
            self._refill_events()
            self._rebuild_future()
            self.set_time(min(max(self.t, self.range[0]), self.range[1]))

    def _frame_scene(self):
        """Camera targets, observer spot, fog and future path for the current track."""
        f = frame_scene(self.track, *self.path_span())
        self.root.setProperty("overviewTarget", QtGui.QVector3D(*f["overview_target"]))
        self.root.setProperty("defaultOverviewDist", f["overview_dist"])
        self.root.setProperty("overviewDist", f["overview_dist"])
        self.root.setProperty("fogFar", f["fog_far"])
        self._observer_xz = np.array(f["observer_xz"])
        self._place_observer()
        self._scale_changed()
        self._rebuild_future()

    def _ground(self, x, z):
        if self.terrain is None:
            return np.zeros(np.shape(x))
        h = self.terrain.height_at(x, z)
        return np.where(np.isfinite(h), h, float(np.nanmin(self.terrain.h)))

    def _place_observer(self):
        x, z = self._observer_xz
        y = float(self._ground(np.array([x]), np.array([z]))[0]) + 1.7
        self.root.setProperty("observerPos", QtGui.QVector3D(float(x), y, float(z)))

    def _rebuild_future(self):
        tr = self.track
        if tr is None or tr.empty:
            return
        d = tr.dec
        a, b = self.path_span()
        sel = d[(tr.t[d] >= a) & (tr.t[d] <= b)]
        self.geom["futureGeom"].set_mesh(tr.p[sel], mode="strip")

    # ---- rocket ------------------------------------------------------------------------------
    def _rebuild_rocket(self, *_):
        L, D = self.len_spin.value(), self.dia_spin.value() / 100
        D = min(D, L / 3)
        for name, (p, n, i) in rocket_meshes(L, D).items():
            self.geom[name + "Geom"].set_mesh(p, normal=n, index=i)
        self.root.setProperty("rocketLength", L)
        self.root.setProperty("rocketRadius", D / 2)
        # onboard camera: just below the nose, between the +x and +z fins, looking aft
        pos, q = onboard_camera(L, D)
        self.root.setProperty("boardCamPos", QtGui.QVector3D(*pos))
        self.root.setProperty("boardCamRot", QtGui.QQuaternion(*q))
        self._scale_changed()

    def _scale_changed(self, *_):
        s = self.scale_spin.value()
        L = self.len_spin.value()
        self.root.setProperty("rocketScale", s)
        chase = chase_distance(L, s)
        self.root.setProperty("defaultChaseDist", chase)
        self.root.setProperty("chaseDist", chase)
        if self.track is not None and not self.track.empty:
            self._apply()

    def _camera_changed(self, i):
        self.root.setProperty("camMode", i)
        self.root.resetCamera()

    # ---- time ----------------------------------------------------------------------------------
    def toggle_play(self):
        if self.track is None or self.track.empty:
            return
        self.playing = not self.playing
        if self.playing:
            if self.t >= self.range[1] - 1e-6:
                self.t = self.range[0]
            self._last_tick.start()
            self.timer.start()
        else:
            self.timer.stop()
        self.play_btn.setText("⏸" if self.playing else "▶")

    def step(self, dt):
        self.set_time(self.t + dt)

    def _tick(self):
        dt = self._last_tick.restart() / 1000.0
        t = self.t + min(dt, 0.25) * self.speed.currentData()
        if t >= self.range[1]:
            if self.loop_cb.isChecked():
                t = self.range[0]
            else:
                t = self.range[1]
                self.toggle_play()
        self.set_time(t)

    def _slider_moved(self, v):
        a, b = self.range
        self.set_time(a + (b - a) * v / 10000, from_slider=True)

    def _jump_event(self, i):
        t = self.event_combo.itemData(i)
        if t is not None:
            self.set_time(float(t))

    def _graph_cursor(self, t):
        if self.sync_cb.isChecked() and not self.playing and self.track is not None and self.isVisible():
            self.set_time(t, from_graph=True)

    def set_time(self, t, from_slider=False, from_graph=False):
        if self.track is None or self.track.empty:
            return
        self.t = float(min(max(t, self.range[0]), self.range[1]))
        if not from_slider:
            a, b = self.range
            self.slider.blockSignals(True)
            self.slider.setValue(int(round((self.t - a) / (b - a) * 10000)) if b > a else 0)
            self.slider.blockSignals(False)
        self._apply()
        if self.sync_cb.isChecked() and not from_graph and hasattr(self.main, "set_time_marker"):
            self.main.set_time_marker(self.t)

    def _apply(self):
        tr = self.track
        p, q, row_i = tr.sample(self.t)
        s = self.scale_spin.value()
        L = self.len_spin.value()
        r = self.root
        r.setProperty("rocketPos", QtGui.QVector3D(*map(float, p)))
        r.setProperty("rocketRot", QtGui.QQuaternion(*map(float, q)))
        center = p + qrotate(q, [0, L * s / 2, 0])
        r.setProperty("rocketCenter", QtGui.QVector3D(*map(float, center)))
        state = int(tr.state[row_i]) if tr.state is not None else None
        r.setProperty("burning", state == 1)

        # flown path, its ground track and the drop line
        d = tr.dec
        a, b = self.path_span()
        k = int(np.searchsorted(tr.t[d], a, "left"))
        j = int(np.searchsorted(tr.t[d], min(self.t, b), "right"))
        pts, rgba = tr.p[d[k:j]], tr.dec_rgba[k:j]
        if a <= self.t <= b:   # end the flown path exactly at the rocket
            pts = np.vstack([pts, p[None, :]])
            rgba = np.vstack([rgba, [STATE_RGBA.get(state, (0.85, 0.85, 0.85, 1))]])
        self.geom["pathGeom"].set_mesh(pts, color=rgba, mode="strip")
        gy = self._ground(pts[:, 0], pts[:, 2]) + 0.15 if len(pts) else np.zeros(0)
        self.geom["groundGeom"].set_mesh(np.column_stack([pts[:, 0], gy, pts[:, 2]]) if len(pts) else [],
                                         mode="strip")
        below = float(self._ground(np.array([p[0]]), np.array([p[2]]))[0]) + 0.15
        if a <= self.t <= b:
            self.geom["dropGeom"].set_mesh(np.vstack([p, [p[0], below, p[2]]]), mode="lines")
        else:
            self.geom["dropGeom"].set_mesh([])

        self._update_hud(row_i, p, below)
        launch = launch_time(tr)
        rel = f"   T{self.t - launch:+.2f}" if launch is not None else ""
        self.time_lbl.setText(f"t = {self.t:8.2f} s{rel}")

    def _update_hud(self, i, p, ground_y):
        lines, has_state = hud_lines(self.track, i, p, ground_y if self.terrain is not None else None)
        if has_state:
            lines[0] = f"<b>{lines[0]}</b>"
        self.root.setProperty("hud", "<br>".join(lines).replace("  ", "&nbsp;&nbsp;"))

    # ---- terrain -----------------------------------------------------------------------------
    def _set_notice(self, text):
        self.root.setProperty("notice", text)

    def load_terrain(self):
        site = parse_latlon(self.site_edit.text())
        if site is None:
            self.site_status.setText("<span style='color:#e34948'>Enter the launch location as "
                                     "\"lat, lon\" in decimal degrees.</span>")
            return
        radius = self.radius_spin.value() * 1000
        if radius <= 0:   # auto: cover the flight with some margin
            radius = auto_terrain_radius(self.track)
        self.save_prefs()
        self.load_btn.setEnabled(False)
        self.site_status.setText(f"Loading {radius / 1000:.1f} km around {site[0]:.5f}, {site[1]:.5f}…")
        self.loader.load(site[0], site[1], radius, self.imagery_combo.currentData())

    def _terrain_ready(self, terrain: Terrain):
        self.load_btn.setEnabled(True)
        self._set_notice("")
        self.terrain = terrain
        pos, nrm, uv, idx = terrain.mesh()
        self.geom["terrainGeom"].set_mesh(pos, normal=nrm, uv=uv, index=idx)
        r = self.root
        r.setProperty("terrainTexture", QtCore.QUrl.fromLocalFile(terrain.texture))
        r.setProperty("floorY", float(np.nanmin(terrain.h)) - 1.0)
        r.setProperty("terrainOn", True)
        r.setProperty("attribution", terrain.attribution)
        r.setProperty("fogFar", float(max(r.property("fogFar"), terrain.R * 2.5)))
        self.site_status.setText(terrain_status(terrain))
        self._place_observer()
        if self.track is not None and not self.track.empty:
            self._apply()

    def _terrain_failed(self, msg):
        self.load_btn.setEnabled(True)
        self._set_notice("")
        self.site_status.setText(f"<span style='color:#e34948'>{msg}</span> Keeping the current ground.")

    def clear_terrain(self):
        self.loader.cancel()
        self.load_btn.setEnabled(True)
        self._set_notice("")
        self.terrain = None
        r = self.root
        r.setProperty("terrainOn", False)
        r.setProperty("floorY", 0.0)
        r.setProperty("attribution", "")
        self.geom["terrainGeom"].set_mesh([])
        self.site_status.setText("Blank floor.")
        self._place_observer()
        if self.track is not None and not self.track.empty:
            self._apply()
