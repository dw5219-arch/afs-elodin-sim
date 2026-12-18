"""
Python side of the web viewer: runs in Pyodide (in a Web Worker) and answers the page's requests
with the same afs_core code the desktop app uses.

The worker calls call(name, args_json) and gets back (json text, [array bytes]). Arrays in a result
are replaced by {"$a": index, "dt": dtype} and shipped as raw bytes next to the JSON, so a 100k-row
column crosses into JavaScript as one typed-array copy instead of a 100k-element list. Non-finite
floats become {"$f": "nan" | "inf" | "-inf"} (JSON has no NaN).

Only glue lives here: anything that computes belongs in afs_core so the desktop app gets it too.
"""
from __future__ import annotations

import io
import json
import math
import os
import traceback

import numpy as np

from afs_core import analysis as an
from afs_core import analysis_views as av
from afs_core import dataset as dsm
from afs_core import flight3d_model as f3
from afs_core import sample_rate as sr
from afs_core import tables as tb
from afs_core.dataset import Dataset

DATA_DIR = "/data"
DATASETS: dict[int, Dataset] = {}
ROLL = {"R": None, "label": "", "source": ""}
TRACKS: dict[int, f3.Track] = {}
FILTER_CACHE: dict = {}

_API = {}


def api(fn):
    _API[fn.__name__] = fn
    return fn


# ----------------------------------------------------------------------------------------------
# Transport
# ----------------------------------------------------------------------------------------------
_DT = {np.dtype("float64"): "f64", np.dtype("float32"): "f32", np.dtype("uint32"): "u32",
       np.dtype("int32"): "i32", np.dtype("uint8"): "u8"}


def _pack(obj, bufs):
    if isinstance(obj, np.ndarray):
        a = obj
        if a.dtype not in _DT:
            if a.dtype.kind in "iub" and a.dtype.itemsize <= 4 and a.dtype.kind != "b":
                a = a.astype(np.int32)
            else:
                a = a.astype(np.float64)
        a = np.ascontiguousarray(a)
        bufs.append(a.tobytes())
        out = {"$a": len(bufs) - 1, "dt": _DT[a.dtype]}
        if a.ndim > 1:
            out["shape"] = list(a.shape)
        return out
    if isinstance(obj, dict):
        return {str(k): _pack(v, bufs) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [_pack(v, bufs) for v in obj]
    if isinstance(obj, (np.floating, float)):
        v = float(obj)
        if math.isfinite(v):
            return v
        return {"$f": "nan" if v != v else ("inf" if v > 0 else "-inf")}
    if isinstance(obj, (np.integer,)):
        return int(obj)
    if isinstance(obj, np.bool_):
        return bool(obj)
    if isinstance(obj, bytes):
        bufs.append(obj)
        return {"$a": len(bufs) - 1, "dt": "u8"}
    return obj


def call(name, args_json):
    """Run one request. Returns (json, buffers); errors come back as {"$error": message, "trace"}."""
    bufs = []
    try:
        fn = _API[name]
        args = json.loads(args_json) if args_json else {}
        res = fn(**args)
        return json.dumps(_pack(res, bufs), ensure_ascii=False), bufs
    except Exception as exc:  # reported to the page, which shows the message
        msg = str(exc) or exc.__class__.__name__
        return json.dumps({"$error": msg, "trace": traceback.format_exc()}), []


def _f(v):
    """JSON number in (None / NaN-safe) -> float."""
    if v is None:
        return math.nan
    return float(v)


def _span(a, b):
    a, b = _f(a), _f(b)
    return (-math.inf if not math.isfinite(a) else a), (math.inf if not math.isfinite(b) else b)


# ----------------------------------------------------------------------------------------------
# Files
# ----------------------------------------------------------------------------------------------
def ds_info(ds):
    t = ds.time[np.isfinite(ds.time)]
    cols = list(ds.df.columns)
    return dict(
        id=ds.id, name=ds.name, short=ds.short, label=ds.label, slot=ds.slot, color=ds.color,
        visible=ds.visible, n=ds.n, columns=cols, base_columns=list(ds.base_columns),
        derived=dict(ds.derived), units={c: tb.unit_of(c) for c in cols},
        angles=[c for c in cols if tb.is_angle(c)], time_col=ds.time_col, time_unit=ds.time_unit,
        resolved_unit=ds.resolved_unit(), zero_start=ds.zero_start, offset=ds.offset,
        t0=float(t[0]) if len(t) else 0.0, t1=float(t[-1]) if len(t) else 0.0,
        headerless=ds.headerless, column_layout=ds.column_layout, raw_width=ds.raw_width if ds.headerless else len(ds.base_columns),
        format=tb.format_name(ds.signature), signature="\x1f".join(ds.signature),
        state_col=ds.state_column(), usable_3d=f3.usable_for_3d(ds), warnings=list(ds.warnings),
    )


def _all():
    return [ds_info(d) for d in DATASETS.values()]


@api
def open_file(path, slot=0):
    ds = Dataset(path)
    name = os.path.basename(path)
    # files are stored as /data/<n>__<original name>
    if "__" in name:
        name = name.split("__", 1)[1]
        ds.name, ds.short = name, os.path.splitext(name)[0]
        ds.label = ds.short
        ds.warnings = [w.replace(os.path.basename(path), name) for w in ds.warnings]
    ds.slot = slot
    DATASETS[ds.id] = ds
    dsm.inherit_derived(DATASETS, ds)
    return ds_info(ds)


@api
def close_file(id):
    ds = DATASETS.pop(id, None)
    TRACKS.pop(id, None)
    if ds is not None:
        try:
            os.remove(ds.path)
        except OSError:
            pass
    return True


@api
def datasets():
    return _all()


@api
def set_props(id, **props):
    ds = DATASETS[id]
    for k in ("label", "visible", "color", "slot"):
        if k in props:
            setattr(ds, k, props[k])
    return ds_info(ds)


@api
def set_time(id, time_col=None, time_unit=None, zero_start=None, offset=None):
    ds = DATASETS[id]
    if time_col is not None:
        ds.time_col = time_col or None
    if time_unit is not None:
        ds.time_unit = time_unit
    if zero_start is not None:
        ds.zero_start = bool(zero_start)
    if offset is not None:
        ds.offset = float(offset)
    ds.compute_time()
    TRACKS.pop(id, None)
    return ds_info(ds)


@api
def align(mode):
    missing = []
    for ds in DATASETS.values():
        if not dsm.align_dataset(ds, mode):
            missing.append(ds.label)
        TRACKS.pop(ds.id, None)
    return dict(datasets=_all(), warning=dsm.alignment_warning(mode, missing) if missing else None)


@api
def series(id, col, unwrap=False, with_t=True):
    """Values of a column (float64), with the file's time array unless the page has it already."""
    ds = DATASETS[id]
    return dict(t=ds.time if with_t else None, y=ds.values(col, bool(unwrap)))


@api
def time_of(id):
    return DATASETS[id].time


@api
def set_derived(ids, name, expr):
    """Add / replace a derived column in each file (all must evaluate, else nothing changes)."""
    name = name.strip()
    if not name.isidentifier():
        raise ValueError("The name must be an identifier (letters, digits, _; not starting with a digit).")
    done = []
    for i in ids:
        ds = DATASETS[i]
        if name in ds.base_columns:
            raise ValueError(f"{name} is already a column of {ds.label}.")
        old = ds.derived.get(name)
        try:
            ds.set_derived(name, expr)
            done.append((ds, old))
        except Exception as exc:
            for d, o in done:
                if o is None:
                    d.remove_derived(name)
                else:
                    d.set_derived(name, o)
            raise ValueError(f"{ds.label}: {exc}") from None
    return _all()


@api
def remove_derived(ids, name):
    for i in ids:
        DATASETS[i].remove_derived(name)
    return _all()


@api
def presets(id, max_graphs=None):
    return tb.preset_columns(DATASETS[id], max_graphs)


@api
def constants():
    return dict(
        app_name=tb.APP_NAME, themes=tb.THEMES, seq_blue=tb.SEQ_BLUE, diverging=tb.DIVERGING,
        state_names={str(k): v for k, v in tb.STATE_NAMES.items()},
        state_shade_slot={str(k): v for k, v in tb.STATE_SHADE_SLOT.items()},
        presets=tb.PRESETS, auto_layout_max=tb.AUTO_LAYOUT_MAX, align_modes=tb.ALIGN_MODES,
        filter_kinds=tb.FILTER_KINDS, derived_help=tb.DERIVED_HELP, time_units=list(tb.TIME_UNITS),
        flight_margin=tb.FLIGHT_MARGIN,
        analysis=dict(ranges=av.RANGES, spectrum_modes=av.SPECTRUM_MODES, welch_segments=av.WELCH_SEGMENTS,
                      spectrogram_windows=av.SPECTROGRAM_WINDOWS, spectrogram_overlaps=av.SPECTROGRAM_OVERLAPS,
                      hist_bins=av.HIST_BINS, windows=list(an.WINDOWS), detrend=list(an.DETREND_MODES),
                      rolling_stats=list(an.ROLLING_STATS)),
        f3=dict(speeds=f3.SPEEDS, cameras=f3.CAMERAS, imagery=[[k, v[0], v[2]] for k, v in f3.IMAGERY.items()],
                state_rgba={str(k): v for k, v in f3.STATE_RGBA.items()}, elev_url=f3.ELEV_URL,
                elev_attribution=f3.ELEV_ATTRIBUTION, grid=f3.TERRAIN_GRID),
    )


# ----------------------------------------------------------------------------------------------
# Main window: shading, events, stats, summaries
# ----------------------------------------------------------------------------------------------
@api
def overview(crop=None):
    """Everything the main window derives from the set of open files."""
    return dict(segments=dsm.state_segments(DATASETS, tuple(crop) if crop else None),
                flight=dsm.flight_span(DATASETS), events=dsm.find_events(DATASETS))


@api
def flight_spans():
    return {str(d.id): d.flight_span() for d in DATASETS.values()}


@api
def range_stats(keys, a, b):
    """[(min, max, mean, std)] of each [id, col, unwrap] over a <= t <= b."""
    return [DATASETS[i].range_stats(c, _f(a), _f(b), bool(u)) for i, c, u in keys]


@api
def readout(keys, t):
    """Values at time t of [id, col, unwrap] keys, and the flight state there."""
    t = _f(t)
    return dict(values=[dsm.value_at(DATASETS.get(i), c, t, bool(u)) for i, c, u in keys],
                state=dsm.state_at(DATASETS, t))


@api
def flight_summary():
    return dsm.flight_summary(DATASETS)


@api
def column_stats(id, a, b, label):
    a, b = _span(a, b)
    return dsm.column_stats(DATASETS[id], a, b, label)


@api
def compare_table(ids, align_mode):
    t = dsm.compare_table([DATASETS[i] for i in ids], align_mode)
    t["row_labels"] = [dsm.compare_row_label(n, u) for n, u in zip(t["names"], t["units"])]
    return t


@api
def compare_csv(ids, align_mode):
    t = compare_table(ids, align_mode)
    cols = [DATASETS[i].label for i in ids] + t["extra"]
    buf = io.StringIO()
    buf.write(",".join(["metric"] + [f'"{c}"' for c in cols]) + "\n")
    for lab, row in zip(t["row_labels"], t["cells"]):
        buf.write(",".join([f'"{lab}"'] + ["" if c == "—" else c for c in row]) + "\n")
    return buf.getvalue()


# ----------------------------------------------------------------------------------------------
# Export and column names
# ----------------------------------------------------------------------------------------------
@api
def export_groups(id, user_groups=None):
    return [dict(name=n, tip=tip, cols=cols, user=user)
            for n, tip, cols, user in tb.export_groups(DATASETS[id], user_groups or {})]


@api
def export_csv(id, cols, a, b, add_time=True):
    a, b = _span(a, b)
    out = dsm.export_frame(DATASETS[id], cols, a, b, add_time=add_time)
    return dict(text=out.to_csv(index=False), rows=len(out))


@api
def column_layouts():
    return [dict(name=n, columns=list(c), source=s) for n, c, s in tb.afs_column_layouts()]


@api
def first_rows(id, n=3):
    return DATASETS[id].first_rows(n)


@api
def apply_column_names(id, names, layout_name=None, all_same_width=True):
    """Name a headerless file's columns (and every other open headerless file of the same width)."""
    ds = DATASETS[id]
    targets = [ds] + ([d for d in DATASETS.values() if d is not ds and d.headerless and
                       d.raw_width == ds.raw_width] if all_same_width else [])
    for d in targets:
        d.apply_column_names(names, layout_name)
        dsm.inherit_derived(DATASETS, d)
        TRACKS.pop(d.id, None)
    return dict(datasets=_all(), changed=[d.id for d in targets])


@api
def restore_file(id, f):
    """Apply one file entry of a saved layout (desktop layout_dict format)."""
    ds = DATASETS[id]
    notes = []
    if f.get("column_names") and ds.headerless and ds.positional_names() != f["column_names"]:
        ds.apply_column_names(f["column_names"], f.get("column_layout"))
    ds.label = f.get("label") or ds.short
    ds.color = f.get("color")
    ds.visible = f.get("visible", True)
    if f.get("time_col") in ds.base_columns:
        ds.time_col = f["time_col"]
    ds.time_unit = f.get("time_unit", "auto")
    ds.zero_start = f.get("zero_start", True)
    ds.offset = float(f.get("offset", 0.0))
    ds.compute_time()
    for name, expr in f.get("derived", {}).items():
        try:
            ds.set_derived(name, expr)
        except Exception as exc:
            notes.append(f"Derived {name} failed: {exc}")
    TRACKS.pop(id, None)
    return dict(info=ds_info(ds), notes=notes)


@api
def layout_files():
    """The "files" part of a layout for the open files (desktop layout_dict format; path = file name)."""
    out = []
    for d in DATASETS.values():
        f = {"path": d.name, "time_col": d.time_col, "time_unit": d.time_unit, "zero_start": d.zero_start,
             "offset": d.offset, "derived": d.derived, "label": d.label, "color": d.color, "visible": d.visible}
        if d.headerless:
            f.update(column_names=d.positional_names(), column_layout=d.column_layout)
        out.append(f)
    return out


@api
def with_header(id, names):
    """The file's bytes with a header row naming its columns (the browser can't edit the file in place)."""
    ds = DATASETS[id]
    with open(ds.path, "rb") as fh:
        raw = fh.read()
    return dsm.header_line(raw, names, ds.raw_width) + raw


# ----------------------------------------------------------------------------------------------
# Tool windows: XY, Analysis
# ----------------------------------------------------------------------------------------------
@api
def xy_defaults(id):
    return av.xy_defaults(list(DATASETS[id].df.columns))


@api
def xy_data(ids, xc, yc, a, b, color_by_time=False):
    a, b = _span(a, b)
    return av.xy_data([DATASETS[i] for i in ids], xc, yc, a, b, color_by_time)


@api
def rate_sources(id):
    return dict(sources=sr.sources(DATASETS[id]), windows=sr.WINDOWS, window=sr.DEFAULT_WINDOW)


@api
def rate_data(id, source, a, b, window=0.5):
    a, b = _span(a, b)
    return sr.rate_data(DATASETS[id], source, a, b, float(window))


def _signal(key, a, b, whole=False):
    i, col, unwrap = key
    ds = DATASETS[i]
    t_all, y_all = ds.time, ds.values(col, bool(unwrap))
    i0, i1 = ds.index_range(a, b)
    lab = tb.series_label(DATASETS, (i, col))
    return dict(key=f"{i}:{col}", label=lab, unit=tb.unit_of(col), t=t_all[i0:i1], y=y_all[i0:i1],
                t_all=t_all, y_all=y_all, i0=int(i0), i1=int(i1))


@api
def analysis(tab, keys, a, b, opts):
    """One Analysis tab's result for the ticked signals over a..b."""
    a, b = _span(a, b)
    sigs = [_signal(k, a, b) for k in keys]
    o = opts or {}
    rng = av.range_label(a, b)
    if tab == "stats":
        return dict(table=av.stats_table(sigs, av.parse_threshold(o.get("threshold", ""))), range=rng)
    if tab == "spectrum":
        return av.spectrum(sigs, o.get("welch", False), o.get("window", "Hann"), o.get("detrend", "Linear"),
                           int(o.get("nperseg", 4096)), o.get("db", False), o.get("logx", False))
    if tab == "spectrogram":
        r = av.spectrogram(sigs[0] if sigs else None, int(o.get("nperseg", 256)),
                           av.parse_overlap(o.get("overlap", "75%")), o.get("window", "Hann"),
                           float(o.get("fmax", 0) or 0))
        if "S" in r:
            r["S"] = np.asarray(r["S"], np.float32)
        return r
    if tab == "histogram":
        return av.histogram(sigs, o.get("bins", "Auto"), o.get("density", False), o.get("normal_fit", True))
    if tab == "correlation":
        R = av.correlation_matrix(sigs)
        out = dict(matrix=R, cells=[[av.corr_cell(r) for r in row] for row in R],
                   labels=[s["label"] for s in sigs])
        if sigs:
            ia, ib = int(o.get("a", 0)), int(o.get("b", min(1, len(sigs) - 1)))
            ia, ib = min(ia, len(sigs) - 1), min(ib, len(sigs) - 1)
            out["xcorr"] = av.cross_correlation(sigs[ia], sigs[ib], float(o.get("max_lag", 2.0)), ia == ib)
        else:
            out["xcorr"] = av.cross_correlation(None, None)
        return out
    if tab == "rolling":
        if not sigs:
            return dict(curves=[], t=None, y=None)
        s = sigs[0]
        return dict(t=s["t"], y=s["y"], label=s["label"], unit=s["unit"],
                    curves=av.rolling_curves(s, float(o.get("window", 1.0)), o.get("stats", ["mean"])))
    if tab == "filter":
        if not sigs:
            return dict(error="Tick a signal on the left.")
        s = sigs[0]
        kind, f1, f2 = av.filter_params(o.get("kind", "lowpass"), float(o.get("f1", 5)), float(o.get("f2", 20)))
        ck = (tuple(keys[0]), DATASETS[keys[0][0]].offset, len(s["t_all"]), kind, f1, f2)
        yf = FILTER_CACHE.get(ck)
        if yf is None:
            FILTER_CACHE.clear()
            yf = an.fft_filter(s["t_all"], s["y_all"], kind, f1, f2)
            FILTER_CACHE[ck] = yf
        r = av.filter_view(s, yf, kind, f1, f2)
        r["label"], r["unit"] = s["label"], s["unit"]
        return r
    raise ValueError(f"unknown analysis tab {tab}")


@api
def analysis_derived(tab, key, opts):
    """[(name, expression)] derived signals for the Rolling / Filter tabs' "add to graphs"."""
    i, col, unwrap = key
    if tab == "rolling":
        return av.rolling_derived(col, float(opts.get("window", 1.0)), opts.get("stats", ["mean"]), bool(unwrap))
    kind, f1, f2 = av.filter_params(opts.get("kind", "lowpass"), float(opts.get("f1", 5)), float(opts.get("f2", 20)))
    return [av.filter_derived(col, kind, f1, f2, bool(unwrap))]


# ----------------------------------------------------------------------------------------------
# Roll fit (roll_model needs scipy, which the worker loads the first time the Roll fit window opens)
# ----------------------------------------------------------------------------------------------
def _rm():
    from afs_core import roll_model
    return roll_model


@api
def roll_constants():
    rm = _rm()
    return dict(ranges=rm.RANGES, plots=rm.ROLL_PLOTS, row_stretch=rm.ROLL_PLOT_ROW_STRETCH)


@api
def roll_pick(cropped=False):
    rm = _rm()
    best = rm.pick_dataset(DATASETS)
    return dict(id=best, range=rm.default_range(DATASETS[best], cropped) if best is not None else None)


@api
def roll_default_range(id, cropped=False):
    rm = _rm()
    return rm.default_range(DATASETS[id], cropped)


@api
def roll_fit(id, mode, a=None, b=None, min_qbar=50.0):
    rm = _rm()
    ds = DATASETS[id]
    span = None if mode == "rolltest" or a is None else _span(a, b)
    sel = rm.select_rows(ds, "rolltest" if mode == "rolltest" else "range", span, float(min_qbar))
    R = rm.fit_roll(sel)
    ROLL.update(R=R, label=ds.label, source=ds.name)
    params = rm.params_table(R)
    return dict(status=rm.status_html(R, ds.label), weak=rm.is_weak(R), params=params,
                report=rm.report(R, ds.name), plots=rm.plot_data(R), rho=R["rho"],
                V=list(R["V"]), notes=list(R.get("notes", [])))


@api
def roll_outputs():
    rm = _rm()
    R = ROLL["R"]
    if R is None:
        raise ValueError("Run the fit first.")
    params_csv, points_csv = rm.csv_texts(R)
    return dict(header=rm.roll_params_header(R, ROLL["source"]), params_csv=params_csv, points_csv=points_csv,
                report=rm.report(R, ROLL["source"]))


@api
def roll_calc(V, d, want, rho):
    rm = _rm()
    R = ROLL["R"]
    if R is None:
        return ""
    return rm.calculator(R, float(V), float(d), float(want), float(rho))


# ----------------------------------------------------------------------------------------------
# 3D
# ----------------------------------------------------------------------------------------------
def _track(id):
    tr = TRACKS.get(id)
    if tr is None:
        tr = TRACKS[id] = f3.Track(DATASETS[id])
    return tr


@api
def f3_pick():
    best = f3.best_3d_dataset(DATASETS)
    return None if best is None else (best.id if hasattr(best, "id") else best)


@api
def f3_track(id, crop=None, flight_only=False):
    ds = DATASETS[id]
    tr = _track(id)
    if tr.empty:
        return dict(empty=True)
    flight = ds.flight_span()
    rng = f3.playback_range(tr, tuple(crop) if crop else None, flight, flight_only)
    gps = f3.gps_from_dataset(ds)
    return dict(empty=False, t=tr.t, p=np.asarray(tr.p, np.float64), q=np.asarray(tr.q, np.float64),
                state=None if tr.state is None else tr.state.astype(np.int32),
                dec=tr.dec.astype(np.int32), dec_rgba=np.asarray(tr.dec_rgba, np.float32),
                has_att=tr.has_att, has_pos=tr.has_pos, events=tr.events(), range=rng, flight=flight,
                launch=f3.launch_time(tr), gps=gps, auto_radius=f3.auto_terrain_radius(tr))


@api
def f3_frame(id, a, b):
    return f3.frame_scene(_track(id), float(a), float(b))


@api
def f3_path_span(rng, flight=None, flight_only=False):
    return f3.path_span(tuple(rng), tuple(flight) if flight else None, flight_only)


@api
def f3_rocket(length, diameter):
    m = f3.rocket_meshes(float(length), float(diameter))
    out = {}
    for k, (pos, normal, index) in m.items():
        out[k] = dict(pos=np.asarray(pos, np.float32), normal=np.asarray(normal, np.float32),
                      index=np.asarray(index, np.uint32))
    return out


@api
def f3_cameras(length, diameter, scale):
    pos, q = f3.onboard_camera(float(length), float(diameter))
    return dict(chase=f3.chase_distance(float(length), float(scale)), onboard_pos=list(map(float, pos)),
                onboard_quat=list(map(float, q)))


@api
def f3_hud(id, i, p, ground_y=None):
    lines, has_state = f3.hud_lines(_track(id), int(i), np.asarray(p, float),
                                    None if ground_y is None else float(ground_y))
    return dict(lines=lines, has_state=has_state)


@api
def f3_parse_latlon(text):
    return f3.parse_latlon(text)


@api
def f3_terrain_plan(lat, lon, radius, imagery):
    plan = f3.terrain_plan(float(lat), float(lon), float(radius), imagery)
    return {k: dict(z=z, url=url, rect=list(rect)) for k, (z, url, rect) in plan.items()}


@api
def f3_range(id, crop=None, flight_only=False, path_flight_only=False):
    """Playback range and drawn-path span of the replay (main window crop, launch → landing options)."""
    ds = DATASETS[id]
    tr = _track(id)
    flight = ds.flight_span()
    rng = f3.playback_range(tr, tuple(crop) if crop else None, flight, flight_only)
    return dict(range=rng, path=f3.path_span(rng, flight, path_flight_only), flight=flight)


@api
def f3_terrain(lat, lon, radius, z, ox, oy, width, height, rgba_path, imagery=None):
    """Heights grid from the stitched elevation mosaic (RGBA bytes from a canvas, written to rgba_path),
    the terrain mesh, and where the terrain square sits in the imagery mosaic (or a shaded-relief
    texture when there is no imagery)."""
    lat, lon, radius = float(lat), float(lon), float(radius)
    with open(rgba_path, "rb") as fh:
        raw = fh.read()
    os.remove(rgba_path)
    rgb = np.frombuffer(raw, np.uint8).reshape(int(height), int(width), 4)[:, :, :3].astype(np.float64)
    G = f3.TERRAIN_GRID
    h, pad = f3.heights_from_elevation(rgb, int(z), float(ox), float(oy), lat, lon, radius, G)
    terr = f3.Terrain(lat, lon, radius, h, pad, None, f3.ELEV_ATTRIBUTION)
    pos, normal, uv, index = terr.mesh()
    out = dict(pos=np.asarray(pos, np.float32), normal=np.asarray(normal, np.float32),
               uv=np.asarray(uv, np.float32), index=np.asarray(index, np.uint32), heights=np.asarray(h, np.float64),
               grid=G, radius=radius, pad=float(pad), hmin=float(np.nanmin(h)), status=f3.terrain_status(terr))
    if imagery:
        zi, iox, ioy = imagery
        out["image_rect"] = list(f3.imagery_rect(lat, lon, radius, int(zi), float(iox), float(ioy)))
    else:
        out["relief"] = f3.relief_rgb(h, 2 * radius / (G - 1))
    return out


@api
def f3_imagery(key):
    """(label, url template, attribution, max zoom) of an imagery choice."""
    label, url, attribution, zmax = f3.IMAGERY.get(key, f3.IMAGERY["relief"])
    return dict(label=label, url=url, attribution=attribution, zmax=zmax)
