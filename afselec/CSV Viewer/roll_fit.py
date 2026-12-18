"""
Roll / fin-tab fit window for the AFS Flight Data Viewer (desktop).

The fit itself (model, report, roll_params.h, CSV) is afs_core/roll_model.py, shared with the web
viewer; this module only shows it. flight_viewer.py hosts RollFitView in a tool window.
"""
from __future__ import annotations

import math
import os

import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtGui, QtWidgets

from afs_core.roll_model import fit_roll, fmt, params_table, report, roll_params_header, select_rows, write_csv

HERE = os.path.dirname(os.path.abspath(__file__))
ROLL_PARAMS_H = os.path.normpath(os.path.join(HERE, "..", "Code", "MainSoftware", "Main", "roll_params.h"))

Qt = QtCore.Qt
RANGES = [("rolltest", "Roll-test rows (roll_test = 1)"), ("crop", "Crop range"),
          ("visible", "Visible range"), ("ab", "A–B range"), ("all", "Whole file")]


class RollFitView(QtWidgets.QWidget):
    def __init__(self, main, parent=None):
        super().__init__(parent)
        self.main = main
        self.R = None
        self.source = ""
        self._refit_timer = QtCore.QTimer(self)
        self._refit_timer.setSingleShot(True)
        self._refit_timer.setInterval(500)
        self._refit_timer.timeout.connect(self.refit)

        outer = QtWidgets.QVBoxLayout(self)
        bar = QtWidgets.QHBoxLayout()
        self.ds_combo = QtWidgets.QComboBox()
        self.range_combo = QtWidgets.QComboBox()
        for key, label in RANGES:
            self.range_combo.addItem(label, key)
        self.qmin = QtWidgets.QDoubleSpinBox()
        self.qmin.setRange(0, 5000)
        self.qmin.setValue(50)
        self.qmin.setSuffix(" Pa")
        self.qmin.setToolTip("Rows below this dynamic pressure are ignored (the tabs do little there)")
        self.fit_btn = QtWidgets.QPushButton("Fit")
        self.fit_btn.clicked.connect(self.refit)
        for w, label in ((self.ds_combo, "File"), (self.range_combo, "Rows"), (self.qmin, "Min qbar")):
            bar.addWidget(QtWidgets.QLabel(label))
            bar.addWidget(w, 1 if w is not self.qmin else 0)
        bar.addWidget(self.fit_btn)
        outer.addLayout(bar)
        self.status = QtWidgets.QLabel()
        self.status.setWordWrap(True)
        outer.addWidget(self.status)

        split = QtWidgets.QSplitter(Qt.Orientation.Horizontal)
        self.glw = pg.GraphicsLayoutWidget()
        split.addWidget(self.glw)
        self.tabs = QtWidgets.QTabWidget()
        split.addWidget(self.tabs)
        split.setStretchFactor(0, 3)
        split.setStretchFactor(1, 2)
        split.setSizes([950, 560])
        outer.addWidget(split, 1)

        mono = QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.SystemFont.FixedFont)
        self.table = QtWidgets.QTableWidget(0, 4)
        self.table.setHorizontalHeaderLabels(["Parameter", "Value", "Unit", "Meaning"])
        self.table.verticalHeader().setVisible(False)
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers)
        self.table.horizontalHeader().setSectionResizeMode(3, QtWidgets.QHeaderView.ResizeMode.Stretch)
        self.tabs.addTab(self.table, "Results")
        self.report = QtWidgets.QPlainTextEdit()
        self.report.setReadOnly(True)
        self.report.setFont(mono)
        self.report.setLineWrapMode(QtWidgets.QPlainTextEdit.LineWrapMode.NoWrap)
        self.tabs.addTab(self.report, "Equations && report")
        self.header = QtWidgets.QPlainTextEdit()
        self.header.setReadOnly(True)
        self.header.setFont(mono)
        self.header.setLineWrapMode(QtWidgets.QPlainTextEdit.LineWrapMode.NoWrap)
        self.tabs.addTab(self.header, "roll_params.h")
        self.tabs.addTab(self._build_calc(), "Calculator")

        btns = QtWidgets.QHBoxLayout()
        self._out_buttons = []
        for text, fn, tip in (("Copy report", self.copy_report, "Copy the text report"),
                              ("Save report…", self.save_report, "Save the text report (.txt)"),
                              ("Save CSV…", self.save_csv, "Parameters to one CSV, the test points to a second one "
                                                         "(<name>_points.csv)"),
                              ("Save roll_params.h…", self.save_header,
                               "Write the firmware's roll_params.h (asks where; defaults to the firmware folder)")):
            b = QtWidgets.QPushButton(text)
            b.setToolTip(tip)
            b.clicked.connect(fn)
            btns.addWidget(b)
            self._out_buttons.append(b)
        btns.addStretch(1)
        outer.addLayout(btns)

        self._build_plots()
        self._fill_datasets()
        self.ds_combo.currentIndexChanged.connect(self._inputs_changed)
        self.range_combo.currentIndexChanged.connect(self._inputs_changed)
        self.qmin.valueChanged.connect(lambda *_: self._refit_timer.start())
        listen = getattr(parent, "listen", None)
        if listen:
            listen(main.files_changed, self._files_changed)
            listen(main.view_changed, self._view_changed)
            listen(main.ab_changed, self._view_changed)
        self.refit()

    # ---- inputs -----------------------------------------------------------------------------
    def _fill_datasets(self):
        cur = self.ds_combo.currentData()
        self.ds_combo.blockSignals(True)
        self.ds_combo.clear()
        best, best_rows = None, -1
        for ds in self.main.datasets.values():
            if "tab_deg" not in ds.df:
                continue
            self.ds_combo.addItem(ds.label, ds.id)
            rows = int(np.sum(ds.array("roll_test") == 1)) if "roll_test" in ds.df else 0
            if rows > best_rows:
                best, best_rows = ds.id, rows
        i = self.ds_combo.findData(cur if cur is not None else best)
        self.ds_combo.setCurrentIndex(max(0, i))
        self.ds_combo.blockSignals(False)
        self._pick_range()

    def _pick_range(self):
        """Roll-test rows when the file has them, else the crop / whole file."""
        ds = self.main.datasets.get(self.ds_combo.currentData())
        if ds is None:
            return
        has_test = "roll_test" in ds.df and np.any(ds.array("roll_test") == 1)
        key = "rolltest" if has_test else ("crop" if self.main.crop else "all")
        self.range_combo.blockSignals(True)
        self.range_combo.setCurrentIndex(self.range_combo.findData(key))
        self.range_combo.blockSignals(False)

    def _files_changed(self):
        ids = [self.ds_combo.itemData(i) for i in range(self.ds_combo.count())]
        self._fill_datasets()
        if ids != [self.ds_combo.itemData(i) for i in range(self.ds_combo.count())]:
            self._refit_timer.start()

    def _inputs_changed(self, *_):
        if self.sender() is self.ds_combo:
            self._pick_range()
        self.refit()

    def _view_changed(self):
        if self.range_combo.currentData() in ("crop", "visible", "ab") and self.isVisible():
            self._refit_timer.start()

    def _span(self):
        key = self.range_combo.currentData()
        m = self.main
        if key == "crop":
            return m.crop or (-math.inf, math.inf)
        if key == "visible":
            return m.x_range() or (-math.inf, math.inf)
        if key == "ab":
            return tuple(sorted(m.t_ab.values())) if m.measure_on else None
        return (-math.inf, math.inf)

    # ---- fit --------------------------------------------------------------------------------
    def refit(self):
        ds = self.main.datasets.get(self.ds_combo.currentData())
        self.R = None
        if ds is None:
            self._show_error("Open a nav log (nav_NNN.csv) with a tab_deg column first.")
            return
        key = self.range_combo.currentData()
        span = self._span()
        if key == "ab" and span is None:
            self._show_error("Turn on the A/B cursors (M) in the graphs and put them around the tab moves.")
            return
        try:
            QtWidgets.QApplication.setOverrideCursor(Qt.CursorShape.WaitCursor)
            sel = select_rows(ds, "rolltest" if key == "rolltest" else "range", span, self.qmin.value())
            self.R = fit_roll(sel)
        except ValueError as exc:
            self._show_error(str(exc))
            return
        except Exception as exc:   # numerical trouble shouldn't close the window
            self._show_error(f"Fit failed: {exc}")
            return
        finally:
            QtWidgets.QApplication.restoreOverrideCursor()
        self.source = ds.name
        R = self.R
        weak = R["r2Rate"] < 0.8 or len(R["doublets"]) < 2
        self.status.setText(
            f"<b>{ds.label}</b>: {R['nRows']} {R['what']}, {len(R['doublets'])} {R['grouping']}s, "
            f"{len(R['steps'])} steady steps · model explains <b>{100 * R['r2Rate']:.1f}%</b> of the roll rate"
            + (" · <span style='color:#e34948'>weak fit, check the plots</span>" if weak else ""))
        self._fill_outputs()
        self._draw()
        self._calc()

    def _show_error(self, msg):
        self.status.setText(f"<span style='color:#e34948'>{msg}</span>")
        for p in self.plots.values():
            p.clear()
        self.table.setRowCount(0)
        self.report.setPlainText("")
        self.header.setPlainText("")
        for b in self._out_buttons:
            b.setEnabled(False)
        self._calc()

    def _fill_outputs(self):
        R = self.R
        rows = params_table(R)
        self.table.setRowCount(len(rows))
        for i, (name, v, unit, meaning) in enumerate(rows):
            for j, text in enumerate((name, fmt(v, 5) if isinstance(v, float) else str(v), unit, meaning)):
                it = QtWidgets.QTableWidgetItem(text)
                if j == 0 and name.startswith("ROLL_FIT_"):
                    f = it.font()
                    f.setBold(name in ("ROLL_FIT_RATE_PER_DEG_PER_MPS", "ROLL_FIT_TRIM_DEG"))
                    it.setFont(f)
                self.table.setItem(i, j, it)
        self.table.resizeColumnsToContents()
        self.report.setPlainText(report(R, self.source))
        self.header.setPlainText(roll_params_header(R, self.source))
        for b in self._out_buttons:
            b.setEnabled(True)

    # ---- plots ------------------------------------------------------------------------------
    def _build_plots(self):
        g = self.glw
        self.plots = {}

        def add(key, row, col, title, xl, yl, colspan=1):
            p = g.addPlot(row=row, col=col, colspan=colspan)
            p.showGrid(x=True, y=True, alpha=0.15)
            p.setLabel("bottom", xl)
            p.setLabel("left", yl)
            p.setTitle(title, size="9pt")
            p.addLegend(offset=(6, 4), labelTextSize="8pt")
            self.plots[key] = p
            return p

        add("rate", 0, 0, "Roll rate: measured vs fitted model", "t (s)", "roll rate (deg/s)", colspan=3)
        tab = add("tab", 1, 0, "Tab angle", "t (s)", "tab (deg)", colspan=3)
        tab.setXLink(self.plots["rate"])
        add("Ld", 2, 0, "Tab effectiveness", "qbar (Pa)", "L_δ ((deg/s²)/deg)")
        add("Lp", 2, 1, "Roll damping", "qbar / V (Pa·s/m)", "−L_p (1/s)")
        add("L0", 2, 2, "Built-in roll", "qbar (Pa)", "L_0 (deg/s²)")
        add("map", 3, 0, "Roll rate per degree of tab vs speed", "speed (m/s)", "p_ss / (δ − trim) ((deg/s)/deg)")
        add("pv", 3, 1, "Steady rate per m/s vs tab angle", "tab (deg)", "p_ss / V ((deg/s)/(m/s))")
        add("tau", 3, 2, "Time constant vs speed", "speed (m/s)", "tau (s)")
        g.ci.layout.setRowStretchFactor(0, 3)
        g.ci.layout.setRowStretchFactor(1, 2)
        g.ci.layout.setRowStretchFactor(2, 4)
        g.ci.layout.setRowStretchFactor(3, 4)

    def _colors(self):
        th = getattr(self.main, "theme", None) or {"bg": "#fcfcfb", "fg": "#0b0b0b", "fg2": "#52514e",
                                                   "series": ["#2a78d6", "#eb6834", "#1baf7a", "#eda100",
                                                              "#e87ba4", "#008300", "#6250d6", "#e34948"]}
        return th

    def _draw(self):
        R, th = self.R, self._colors()
        S = th["series"]
        self.glw.setBackground(th["bg"])
        for p in self.plots.values():
            p.clear()
            for ax in ("left", "bottom"):
                p.getAxis(ax).setPen(th["fg2"])
                p.getAxis(ax).setTextPen(th["fg2"])
            if p.legend is not None:
                p.legend.setLabelTextColor(th["fg"])
                bg = QtGui.QColor(th["bg"])
                bg.setAlpha(200)
                p.legend.setBrush(pg.mkBrush(bg))
        meas_pen = pg.mkPen(th["fg2"], width=1)
        pts = dict(symbol="o", symbolSize=8, pen=None, symbolPen=pg.mkPen(th["bg"], width=1))

        # time histories (stretches joined with gaps)
        def joined(key):
            return np.concatenate([np.r_[g[key], np.nan] for g in R["G"]])
        t = np.concatenate([np.r_[g["t"], g["t"][-1]] for g in R["G"]])
        self.plots["rate"].plot(t, joined("p"), pen=meas_pen, name="measured", connect="finite")
        self.plots["rate"].plot(t, np.concatenate([np.r_[s, np.nan] for s in R["pSim"]]),
                                pen=pg.mkPen(S[0], width=2), name=f"model (R² {R['r2Rate']:.3f})", connect="finite")
        self.plots["tab"].plot(t, joined("tab"), pen=pg.mkPen(S[1], width=1.5), name="commanded", connect="finite")
        self.plots["tab"].plot(t, np.concatenate([np.r_[d, np.nan] for d in R["dEff"]]),
                               pen=pg.mkPen(S[1], width=1, style=Qt.PenStyle.DashLine),
                               name=f"effective (+{R['delayMs']:g} ms, lag {R['lagMs']:g} ms)", connect="finite")
        self.plots["rate"].setTitle(
            f"Roll rate: measured vs model   p' = {fmt(R['bDelta'])}·q·δ − {fmt(R['bP'])}·(q/V)·p + {fmt(R['b0'])}·q",
            size="9pt")

        D, St, pf = R["doublets"], R["steps"], R["param_fits"]

        def arr(lst, k):
            return np.array([d[k] for d in lst], float)

        def line(plot, xs, slope, icpt, color, name, style=Qt.PenStyle.SolidLine):
            plot.plot(xs, slope * xs + icpt, pen=pg.mkPen(color, width=2, style=style), name=name)

        grp = R["grouping"]
        if D:
            q, qv, V = arr(D, "qbar_pa"), arr(D, "q_over_V"), arr(D, "speed_mps")
            qq = np.linspace(0, q.max() * 1.1, 20)
            p = self.plots["Ld"]
            p.plot(q, arr(D, "L_delta"), symbolBrush=S[0], name=f"per {grp}", **pts)
            f = pf["L_delta"]
            line(p, qq, f["slope"], 0, S[0], f"points: {fmt(f['slope'])}·q (R² {fmt(f['r2'], 3)})")
            line(p, qq, R["bDelta"], 0, th["fg2"], f"model B_δ {fmt(R['bDelta'])}", Qt.PenStyle.DashLine)
            p.setTitle(f"Tab effect.  L_δ = {fmt(f['slope'])}·qbar", size="9pt")
            p = self.plots["Lp"]
            xx = np.linspace(0, qv.max() * 1.1, 20)
            p.plot(qv, -arr(D, "L_p"), symbolBrush=S[2], name=f"per {grp}", **pts)
            f = pf["damping"]
            line(p, xx, f["slope"], 0, S[2], f"points: {fmt(f['slope'])}·q/V")
            line(p, xx, R["bP"], 0, th["fg2"], f"model B_p {fmt(R['bP'])}", Qt.PenStyle.DashLine)
            p.setTitle(f"Damping  −L_p = {fmt(f['slope'])}·qbar/V", size="9pt")
            p = self.plots["L0"]
            p.plot(q, arr(D, "L_0"), symbolBrush=S[3], name=f"per {grp}", **pts)
            f = pf["L_0"]
            line(p, qq, f["slope"], 0, S[3], f"points: {fmt(f['slope'])}·q")
            line(p, qq, R["b0"], 0, th["fg2"], f"model B_0 {fmt(R['b0'])}", Qt.PenStyle.DashLine)
            p.setTitle(f"Built-in roll  L_0 = {fmt(f['slope'])}·qbar", size="9pt")
            p = self.plots["tau"]
            tau = arr(D, "tau_s")
            ok = np.isfinite(tau) & (tau > 0)
            p.plot(V[ok], tau[ok], symbolBrush=S[6], name=f"per {grp}", **pts)
            vv = np.linspace(max(1.0, R["V"][0] * 0.8), R["V"][1] * 1.1, 60)
            model = 2 / (R["bP"] * R["rho"] * vv)
            p.plot(vv, model, pen=pg.mkPen(S[6], width=2), name=f"model {fmt(2 / (R['bP'] * R['rho']))}/V")
            p.setTitle(f"Time constant  tau ≈ {fmt(2 / (R['bP'] * R['rho']))}/V  s", size="9pt")
            p.setYRange(0, float(np.nanmax(np.r_[tau[ok], model[vv > R['V'][0]]])) * 1.15, padding=0)

        # speed dependence: roll rate per degree of tab (from trim) should be K*V, one line for every angle
        p = self.plots["map"]
        vv = np.linspace(0, R["V"][1] * 1.15, 40)
        K, trim = R["K"], R["trim"]
        p.plot(vv, K * vv, pen=pg.mkPen(S[5], width=2), name=f"model {fmt(K)}·V")
        p.setTitle(f"Rate per deg of tab   p_ss/(δ − trim) = {fmt(K)}·V", size="9pt")
        if St:
            tabs = arr(St, "tab_deg")
            p.plot(arr(St, "speed_mps"), arr(St, "rate_dps") / (tabs - trim), symbolBrush=S[5],
                   name="measured steps", **pts)
            pv = self.plots["pv"]
            pv.plot(tabs, arr(St, "rate_per_mps"), symbolBrush=S[4], name="measured steps", **pts)
            xs = np.linspace(min(tabs.min(), 0) * 1.2 - 0.5, max(tabs.max(), 0) * 1.2 + 0.5, 20)
            f = pf["rate_vs_tab"]
            line(pv, xs, f["slope"], f["intercept"], S[4], f"points: {fmt(f['slope'])}·δ {f['intercept']:+.3g}")
            line(pv, xs, K, -K * trim, th["fg2"], f"model K {fmt(K)}, trim {fmt(trim)}", Qt.PenStyle.DashLine)
            pv.setTitle(f"Angle  p_ss/V = {fmt(f['slope'])}·δ {f['intercept']:+.3g}", size="9pt")
        else:
            self.plots["pv"].setTitle("Angle: no tab step was held long enough", size="9pt")
        for p in self.plots.values():
            p.enableAutoRange()
        if D:
            self.plots["tau"].enableAutoRange(axis="x")

    # ---- calculator -------------------------------------------------------------------------
    def _build_calc(self):
        w = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(w)
        form = QtWidgets.QFormLayout()
        self.c_speed = QtWidgets.QDoubleSpinBox()
        self.c_speed.setRange(1, 1000)
        self.c_speed.setValue(60)
        self.c_speed.setSuffix(" m/s")
        self.c_tab = QtWidgets.QDoubleSpinBox()
        self.c_tab.setRange(-30, 30)
        self.c_tab.setDecimals(2)
        self.c_tab.setSingleStep(0.25)
        self.c_tab.setValue(1.0)
        self.c_tab.setSuffix(" °")
        self.c_rate = QtWidgets.QDoubleSpinBox()
        self.c_rate.setRange(-5000, 5000)
        self.c_rate.setValue(180)
        self.c_rate.setSuffix(" deg/s")
        self.c_rho = QtWidgets.QDoubleSpinBox()
        self.c_rho.setRange(0.05, 2.0)
        self.c_rho.setDecimals(3)
        self.c_rho.setSingleStep(0.01)
        self.c_rho.setValue(1.15)
        self.c_rho.setSuffix(" kg/m³")
        self.c_rho.setToolTip("Air density for qbar = ½·ρ·V² (set from the data after each fit)")
        form.addRow("Speed", self.c_speed)
        form.addRow("Tab angle", self.c_tab)
        form.addRow("Wanted roll rate", self.c_rate)
        form.addRow("Air density", self.c_rho)
        lay.addLayout(form)
        self.c_out = QtWidgets.QLabel()
        self.c_out.setTextFormat(Qt.TextFormat.RichText)
        self.c_out.setWordWrap(True)
        self.c_out.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        lay.addWidget(self.c_out)
        lay.addStretch(1)
        for sp in (self.c_speed, self.c_tab, self.c_rate, self.c_rho):
            sp.valueChanged.connect(self._calc)
        return w

    def _calc(self, *_):
        R = self.R
        if R is None:
            self.c_out.setText("Fit a log first.")
            return
        if self.sender() is None and np.isfinite(R["rho"]):
            self.c_rho.blockSignals(True)
            self.c_rho.setValue(R["rho"])
            self.c_rho.blockSignals(False)
        V, d, want, rho = self.c_speed.value(), self.c_tab.value(), self.c_rate.value(), self.c_rho.value()
        K, trim, bP = R["K"], R["trim"], R["bP"]
        q = 0.5 * rho * V * V
        pss = K * V * (d - trim)
        tau = V / (bP * q)
        need = want / (K * V) + trim
        lag = (R["delayMs"] + R["lagMs"]) / 1000
        out = V < R["V"][0] or V > R["V"][1]
        self.c_out.setText(
            f"<p>At <b>{V:g} m/s</b> (qbar {q:.0f} Pa):</p>"
            f"<p>Tab <b>{d:g}°</b> held → steady roll rate <b>{pss:+.0f} deg/s</b><br>"
            f"&nbsp;&nbsp;reached with time constant tau = <b>{tau * 1000:.0f} ms</b> after ~{lag * 1000:.0f} ms of servo "
            f"delay/lag: 63% at {(lag + tau) * 1000:.0f} ms, 95% at {(lag + 3 * tau) * 1000:.0f} ms</p>"
            f"<p>For <b>{want:+g} deg/s</b> you need a tab of <b>{need:+.2f}°</b></p>"
            f"<p>Roll rate per degree of tab here: <b>{abs(K) * V:.0f} deg/s per °</b></p>"
            + (f"<p style='color:#e34948'>{V:g} m/s is outside the tested {R['V'][0]:.0f}–{R['V'][1]:.0f} m/s: "
               "this is an extrapolation.</p>" if out else "")
            + "<p style='color:gray'>p_ss = K·V·(δ − trim), tau = V/(B_p·qbar), δ = p/(K·V) + trim</p>")

    # ---- output -----------------------------------------------------------------------------
    def _default_path(self, suffix):
        ds = self.main.datasets.get(self.ds_combo.currentData())
        base = os.path.splitext(ds.path)[0] if ds else os.path.join(HERE, "roll_fit")
        return base + suffix

    def copy_report(self):
        QtWidgets.QApplication.clipboard().setText(self.report.toPlainText() + "\n\n" + self.header.toPlainText())
        self.status.setText(self.status.text().split(" · copied")[0] + " · copied report and roll_params.h")

    def save_report(self):
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Save roll fit report",
                                                        self._default_path("_roll_fit.txt"), "Text (*.txt)")
        if path:
            with open(path, "w", encoding="utf-8") as fh:
                fh.write(self.report.toPlainText() + "\n\n" + "=" * 70 + "\n" + self.header.toPlainText())
            self._saved(path)

    def save_csv(self):
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Save roll fit CSV",
                                                        self._default_path("_roll_fit.csv"), "CSV (*.csv)")
        if path:
            a, b = write_csv(self.R, path)
            self._saved(f"{a} and {os.path.basename(b)}")

    def save_header(self):
        R = self.R
        if R["r2Rate"] < 0.8 or len(R["doublets"]) < 2:
            ok = QtWidgets.QMessageBox.question(
                self, "Weak fit", f"The model explains only {100 * R['r2Rate']:.0f}% of the roll rate "
                f"({len(R['doublets'])} {R['grouping']}s). Write roll_params.h anyway?")
            if ok != QtWidgets.QMessageBox.StandardButton.Yes:
                return
        start = ROLL_PARAMS_H if os.path.isdir(os.path.dirname(ROLL_PARAMS_H)) else self._default_path("_roll_params.h")
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Save roll_params.h", start, "C++ header (*.h)")
        if path:
            with open(path, "w", encoding="utf-8", newline="\n") as fh:
                fh.write(self.header.toPlainText())
            self._saved(path + (" — rebuild the firmware to use it" if os.path.basename(path) == "roll_params.h" else ""))

    def _saved(self, what):
        self.status.setText(self.status.text().split(" · saved")[0] + f" · saved {what}")
