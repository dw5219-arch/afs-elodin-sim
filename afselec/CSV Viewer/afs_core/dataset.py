"""
A flight log loaded from CSV (Dataset), and what is computed from one or several of them: time
base and alignment, derived signals, flight events, the flight summary, the compare table and the
CSV export.
"""
from __future__ import annotations

import math
import os
import shutil

import numpy as np
import pandas as pd

from . import analysis as an
from .tables import (ACCEL_SETS, ALIGN_MODES, ANGLE_PERIODS, FLIGHT_MARGIN, STATE_COLUMNS, STATE_NAMES,
                     TIME_CANDIDATES, TIME_UNITS, fmt, is_angle, unit_of, unwrap_angle)


def write_csv_header(path, names, width):
    """Add a header row to a headerless CSV in place and return the backup's path.

    The header names the file's `width` columns by position (names past the end of the file are
    dropped, columns past the end of names become col_N). The data rows are kept byte for byte, the
    file's line ending is reused, and the untouched original is first copied to <file>.bak
    (<file>.bak2, … if that exists). The new file is written beside it and swapped in, so a failure
    can't leave a half-written CSV.
    """
    if not Dataset.sniff_headerless(path):
        raise ValueError("the file already has a header row")
    with open(path, "rb") as fh:
        raw = fh.read()
    header = header_line(raw, names, width)
    backup, n = path + ".bak", 1
    while os.path.exists(backup):
        n += 1
        backup = f"{path}.bak{n}"
    shutil.copy2(path, backup)
    tmp = path + ".tmp"
    with open(tmp, "wb") as fh:
        fh.write(header)
        fh.write(raw)
    os.replace(tmp, path)
    return backup


def header_line(raw: bytes, names, width) -> bytes:
    """The header row (with the file's own line ending) that names `width` columns by position."""
    eol = b"\r\n" if b"\r\n" in raw[:65536] else b"\n"
    header = [names[i] if i < len(names) and names[i] else f"col_{i + 1}" for i in range(width)]
    if len(set(header)) != len(header):
        raise ValueError("the column names are not unique")
    return ",".join(header).encode("utf-8") + eol


class Dataset:
    _next_id = 0

    def __init__(self, path: str):
        self.id = Dataset._next_id
        Dataset._next_id += 1
        self.path = os.path.abspath(path)
        self.name = os.path.basename(path)
        self.short = os.path.splitext(self.name)[0]
        self.label = self.short          # display name, editable in the Flights list
        self.slot = 0                    # palette slot (color) when comparing flights
        self.color = None                # user color override
        self.visible = True
        self.warnings: list[str] = []

        # A file without a header row (first line all numbers) gets col_1..col_N, so its first row
        # isn't eaten as column names and each column keeps its position for "Apply column names".
        self.headerless = self.sniff_headerless(path)
        self.column_layout = None        # name of the column layout applied to a headerless file
        self.positions: dict[str, int] = {}   # headerless: column name -> its position in the file
        if self.headerless:
            width = max(self.sniff_width(path), 1)
            df = pd.read_csv(path, header=None, names=[f"col_{i + 1}" for i in range(width)],
                             on_bad_lines="skip", skipinitialspace=True, low_memory=False)
        else:
            df = pd.read_csv(path, on_bad_lines="skip", skipinitialspace=True, low_memory=False)
        df.columns = [str(c).strip() for c in df.columns]
        if self.headerless:
            self.positions = {c: i for i, c in enumerate(df.columns)}
        for c in df.columns:
            if not pd.api.types.is_numeric_dtype(df[c]):
                df[c] = pd.to_numeric(df[c], errors="coerce")
        df = df.dropna(axis=1, how="all")
        if df.empty:
            raise ValueError("no numeric data found")
        self.positions = {c: i for c, i in self.positions.items() if c in df.columns}

        self.derived: dict[str, str] = {}
        self.time_unit = "auto"
        self.zero_start = True
        self.offset = 0.0
        self.time = np.zeros(0)
        self._set_frame(df)
        self.compute_time()

    def _set_frame(self, df):
        """Detect the time column, sort by it and reset the column bookkeeping."""
        self.time_col = self.detect_time_column(list(df.columns))
        if self.time_col:
            df = df.dropna(subset=[self.time_col])
            if not df[self.time_col].is_monotonic_increasing:
                df = df.sort_values(self.time_col, kind="stable")
                self.warnings.append(f"{self.name}: time was not monotonic, rows were sorted")
        self.df = df.reset_index(drop=True)
        self.base_columns = list(self.df.columns)
        self.signature = tuple(self.base_columns)   # files with equal signatures can be compared
        self._cache: dict[str, np.ndarray] = {}

    @staticmethod
    def _first_line(path):
        with open(path, "r", encoding="utf-8", errors="replace") as fh:
            for line in fh:
                if line.strip():
                    return line
        return ""

    @classmethod
    def sniff_headerless(cls, path) -> bool:
        fields = [f.strip() for f in cls._first_line(path).split(",")]
        fields = [f for f in fields if f]
        if not fields:
            return False
        try:
            for f in fields:
                float(f)
        except ValueError:
            return False
        return True

    @staticmethod
    def sniff_width(path, lines=200) -> int:
        """Most common field count over the first rows (a cut-off row shouldn't set the width)."""
        counts = {}
        with open(path, "r", encoding="utf-8", errors="replace") as fh:
            for i, line in enumerate(fh):
                if i >= lines:
                    break
                if line.strip():
                    n = line.count(",") + 1
                    counts[n] = counts.get(n, 0) + 1
        return max(counts, key=counts.get) if counts else 0

    @property
    def raw_width(self) -> int:
        """Columns in the file (for headerless files, including any that were all empty)."""
        if self.headerless:
            return max([self.sniff_width(self.path)] + [i + 1 for i in self.positions.values()])
        return len(self.base_columns)

    def first_rows(self, n=3):
        """First n data rows as lists of strings, straight from the file (for previews)."""
        rows, skip_header = [], not self.headerless
        with open(self.path, "r", encoding="utf-8", errors="replace") as fh:
            for line in fh:
                if not line.strip():
                    continue
                if skip_header:
                    skip_header = False
                    continue
                rows.append([f.strip() for f in line.rstrip("\r\n").split(",")])
                if len(rows) >= n:
                    break
        return rows

    def positional_names(self):
        """Current name of each file column by position ('' for columns that were all empty)."""
        out = [""] * (max(self.positions.values(), default=-1) + 1)
        for c, i in self.positions.items():
            out[i] = c
        return out

    def apply_column_names(self, names, layout_name=None):
        """Name the columns by position: names[i] is the (i+1)-th column of the file.

        Only for headerless files; can be repeated with another layout. Columns past the end of
        names are called col_N; names past the end of the file are ignored. Derived signals are
        kept only if they still evaluate.
        """
        if not self.headerless:
            raise ValueError("this file has its own header row")
        mapping = {}
        for c in self.base_columns:
            i = self.positions.get(c)
            if i is not None:
                mapping[c] = names[i] if i < len(names) and names[i] else f"col_{i + 1}"
        base = self.df[self.base_columns].rename(columns=mapping)
        keep = ~base.columns.duplicated()
        base = base.loc[:, keep]
        self.positions = {mapping[c]: self.positions[c] for c, k in zip(self.base_columns, keep)
                          if k and c in mapping}
        self.column_layout = layout_name
        self.time_unit = "auto"
        self._set_frame(base)
        old_derived, self.derived = self.derived, {}
        self.compute_time()
        for name, expr in old_derived.items():
            try:
                self.set_derived(name, expr)
            except Exception:
                self.warnings.append(f"{self.name}: derived {name} no longer evaluates, removed")

    @staticmethod
    def detect_time_column(cols):
        lower = {c.lower(): c for c in cols}
        for cand in TIME_CANDIDATES:
            if cand in lower:
                return lower[cand]
        for c in cols:
            if "time" in c.lower():
                return c
        return None

    @property
    def n(self):
        return len(self.df)

    def resolved_unit(self) -> str:
        if self.time_unit != "auto":
            return self.time_unit
        name = (self.time_col or "").lower()
        if name.endswith("us") or "micro" in name:
            return "us"
        if name.endswith("ns"):
            return "ns"
        if name.endswith("ms") or "milli" in name:
            return "ms"
        return "s"

    def array(self, col: str) -> np.ndarray:
        a = self._cache.get(col)
        if a is None:
            a = self.df[col].to_numpy(dtype=float, na_value=np.nan)
            self._cache[col] = a
        return a

    def values(self, col: str, unwrap=False) -> np.ndarray:
        """Column values; unwrapped (continuous) if requested and the column is an angle."""
        if not (unwrap and is_angle(col)):
            return self.array(col)
        key = "\0unwrap:" + col
        a = self._cache.get(key)
        if a is None:
            a = unwrap_angle(self.array(col), ANGLE_PERIODS[unit_of(col)])
            self._cache[key] = a
        return a

    def compute_time(self):
        if self.time_col is None or self.time_col not in self.df:
            raw = np.arange(self.n, dtype=float)
        else:
            raw = self.array(self.time_col) * TIME_UNITS[self.resolved_unit()]
        t = raw.copy()
        if self.zero_start and len(t):
            finite = t[np.isfinite(t)]
            if len(finite):
                t -= finite[0]
        self.time = t + self.offset
        # derived signals may depend on t (ddt, integ, lowpass ...)
        for name, expr in list(self.derived.items()):
            try:
                self.set_derived(name, expr)
            except Exception as exc:  # keep the stale column rather than failing
                self.warnings.append(f"{name}: {exc}")

    # ---- derived signals ---------------------------------------------------------------
    def namespace(self):
        t = self.time

        def ddt(x):
            with np.errstate(divide="ignore", invalid="ignore"):
                return np.gradient(np.asarray(x, float), t)

        def integ(x):
            x = np.nan_to_num(np.asarray(x, float))
            out = np.zeros_like(x)
            out[1:] = np.cumsum(0.5 * (x[1:] + x[:-1]) * np.diff(t))
            return out

        def smooth(x, n=5):
            return pd.Series(np.asarray(x, float)).rolling(int(n), center=True, min_periods=1).mean().to_numpy()

        def median(x, n=5):
            return pd.Series(np.asarray(x, float)).rolling(int(n), center=True, min_periods=1).median().to_numpy()

        def lowpass(x, fc):
            """First-order low-pass, cutoff fc in Hz, handles uneven sample spacing."""
            x = np.asarray(x, float)
            out = np.empty_like(x)
            rc = 1.0 / (2 * math.pi * float(fc))
            dt = np.diff(t, prepend=t[0] if len(t) else 0.0)
            alpha = dt / (rc + dt)
            acc = np.nan
            for i in range(len(x)):
                xi = x[i]
                if not math.isfinite(acc):
                    acc = xi
                elif math.isfinite(xi):
                    acc += alpha[i] * (xi - acc)
                out[i] = acc
            return out

        def mag(*xs):
            return np.sqrt(sum(np.asarray(v, float) ** 2 for v in xs))

        def col(name):
            return self.array(name)

        ns = {k: getattr(np, k) for k in (
            "sqrt", "abs", "sin", "cos", "tan", "arcsin", "arccos", "arctan", "arctan2", "exp", "log",
            "log10", "degrees", "radians", "hypot", "minimum", "maximum", "where", "clip", "pi",
            "sign", "floor", "ceil", "cumsum", "unwrap", "isfinite", "nan")}
        ns.update(np=np, t=t, ddt=ddt, integ=integ, smooth=smooth, median=median, lowpass=lowpass,
                  mag=mag, col=col, g0=9.80665,
                  fft_lowpass=lambda x, fc: an.fft_filter(t, x, "lowpass", fc),
                  fft_highpass=lambda x, fc: an.fft_filter(t, x, "highpass", fc),
                  fft_bandpass=lambda x, f1, f2: an.fft_filter(t, x, "bandpass", f1, f2),
                  fft_bandstop=lambda x, f1, f2: an.fft_filter(t, x, "bandstop", f1, f2),
                  unwrap_deg=lambda x: unwrap_angle(np.asarray(x, float), 360.0),
                  unwrap_rad=lambda x: unwrap_angle(np.asarray(x, float), 2 * math.pi))
        for stat in an.ROLLING_STATS:
            ns[f"rolling_{stat}"] = (lambda s: lambda x, sec: an.rolling(t, x, sec, s))(stat)
        for c in self.df.columns:
            if c.isidentifier():
                ns[c] = self.array(c)
        return ns

    def set_derived(self, name: str, expr: str):
        res = eval(expr, {"__builtins__": {}}, self.namespace())  # local analysis tool
        res = np.broadcast_to(np.asarray(res, dtype=float), (self.n,)).copy()
        self.df[name] = res
        self._cache.pop(name, None)
        self._cache.pop("\0unwrap:" + name, None)
        self.derived[name] = expr

    def remove_derived(self, name):
        self.derived.pop(name, None)
        self._cache.pop(name, None)
        self._cache.pop("\0unwrap:" + name, None)
        if name in self.df:
            del self.df[name]

    def state_column(self):
        for c in STATE_COLUMNS:
            if c in self.df:
                return c
        return None

    def segments(self, col):
        """Contiguous runs of a discrete column: [(t0, t1, value)]."""
        v = self.array(col)
        t = self.time
        ok = np.isfinite(v) & np.isfinite(t)
        v, t = v[ok], t[ok]
        if not len(v):
            return []
        cuts = np.flatnonzero(np.diff(v) != 0) + 1
        starts = np.r_[0, cuts]
        ends = np.r_[cuts, len(v)]
        return [(t[s], t[e] if e < len(t) else t[-1], int(v[s])) for s, e in zip(starts, ends)]

    def index_range(self, a, b):
        return np.searchsorted(self.time, a, "left"), np.searchsorted(self.time, b, "right")

    # ---- flight events & metrics (for comparing flights) -------------------------------
    def accel_g(self):
        """|acceleration| in g from the first accelerometer column set present, or None."""
        for cols, k in ACCEL_SETS:
            present = [c for c in cols if c in self.df]
            if present:
                return np.sqrt(sum(self.array(c) ** 2 for c in present)) * k
        return None

    def alt_col(self):
        for c in ("alt_m", "baro_alt_m"):
            if c in self.df and np.isfinite(self.array(c)).any():
                return c
        return None

    def _first_second(self):
        t = self.time
        fin = t[np.isfinite(t)]
        return max(1, int(np.searchsorted(t, fin[0] + 1.0))) if len(fin) else 1

    def event_time(self, kind):
        """Time (current time base) of 'start', 'launch', 'burnout', 'apogee', 'landing', 'peak_accel'."""
        t = self.time
        fin = np.isfinite(t)
        if not fin.any():
            return None
        if kind == "start":
            return float(t[fin][0])
        st = self.state_column()
        if st and kind in ("launch", "burnout", "landing"):
            for t0, _t1, s in self.segments(st):
                if (kind == "launch" and 1 <= s <= 3) or (kind == "burnout" and s == 2) or \
                        (kind == "landing" and s == 4):
                    return float(t0)
        if kind == "apogee":
            c = self.alt_col()
            return float(t[int(np.nanargmax(self.array(c)))]) if c else None
        if kind in ("launch", "peak_accel"):
            a = self.accel_g()
            if a is not None and np.isfinite(a).any():
                if kind == "peak_accel":
                    return float(t[int(np.nanargmax(a))])
                base = np.nanmedian(a[: self._first_second()])
                idx = np.flatnonzero(a > base + 1.5)          # 1.5 g above the resting reading
                if len(idx):
                    return float(t[idx[0]])
            if kind == "launch":
                c = self.alt_col()
                if c:
                    h = self.array(c)
                    idx = np.flatnonzero(h > np.nanmedian(h[: self._first_second()]) + 10.0)
                    if len(idx):
                        return float(t[idx[0]])
        return None

    def flight_span(self, margin=True):
        """(launch, landing) in the current time base, or None if no launch is found.

        Landing is the Landed state; without one, the end of the last in-flight state, then the
        altitude settling back near the pad after apogee, then the end of the file. With margin,
        FLIGHT_MARGIN seconds are kept before launch and after landing (clamped to the data).
        """
        t = self.time
        fin = t[np.isfinite(t)]
        launch = self.event_time("launch")
        if launch is None or not len(fin):
            return None
        landing = self.event_time("landing")
        st = self.state_column()
        if landing is None and st:
            ends = [t1 for _t0, t1, s in self.segments(st) if 1 <= s <= 3]
            if ends:
                landing = float(ends[-1])
        if landing is None:
            c = self.alt_col()
            apogee = self.event_time("apogee")
            if c and apogee is not None:
                h = self.array(c)
                pad = np.nanmedian(h[: self._first_second()])
                after = np.flatnonzero((t > apogee) & (h < pad + 5.0))
                if len(after):
                    landing = float(t[after[0]])
        if landing is None or landing <= launch:
            landing = float(fin[-1])
        if margin:
            launch = max(float(fin[0]), launch - FLIGHT_MARGIN[0])
            landing = min(float(fin[-1]), landing + FLIGHT_MARGIN[1])
        return float(launch), float(landing)

    def metrics(self):
        """Ordered {name: (value, unit)} of headline numbers for the Compare flights table."""
        m = {}
        t = self.time
        fin = t[np.isfinite(t)]
        if len(fin):
            m["Duration"] = (fin[-1] - fin[0], "s")
        dt = np.diff(fin)
        dt = dt[dt > 0]
        if len(dt):
            m["Sample rate"] = (1 / np.median(dt), "Hz")
        launch, burnout = self.event_time("launch"), self.event_time("burnout")
        apogee, landing = self.event_time("apogee"), self.event_time("landing")
        if launch is not None:
            m["Launch at"] = (launch, "s")
            if burnout is not None:
                m["Burn time"] = (burnout - launch, "s")
            if apogee is not None:
                m["Time to apogee"] = (apogee - launch, "s")
            if landing is not None:
                m["Flight time"] = (landing - launch, "s")

        def peak(col, absval=False):
            if col in self.df:
                a = self.array(col)
                a = np.abs(a) if absval else a
                if np.isfinite(a).any():
                    return float(np.nanmax(a))
            return None

        for col, name, unit, absval in (
                ("alt_m", "Apogee (EKF)", "m", False), ("baro_alt_m", "Apogee (baro)", "m", False),
                ("speed_mps", "Max speed", "m/s", False), ("mach", "Max Mach", "", False),
                ("qbar_pa", "Max dynamic pressure", "Pa", False), ("vd_mps", "Max descent rate", "m/s", False),
                ("tilt_deg", "Max tilt", "deg", False), ("roll_rate_dps", "Max |roll rate|", "deg/s", True),
                ("tab_deg", "Max |tab|", "deg", True), ("dropped", "Dropped rows", "", False)):
            v = peak(col, absval)
            if v is not None:
                m[name] = (v, unit)
        a = self.accel_g()
        if a is not None and np.isfinite(a).any():
            m["Peak acceleration"] = (float(np.nanmax(a)), "g")
        if "bus_v" in self.df and np.isfinite(self.array("bus_v")).any():
            m["Min bus voltage"] = (float(np.nanmin(self.array("bus_v"))), "V")
        return m

    def range_stats(self, col, a, b, unwrap=False):
        """(min, max, mean, std) of a column over a <= t <= b (NaN when empty)."""
        i0, i1 = self.index_range(a, b)
        y = self.values(col, unwrap)[i0:i1]
        y = y[np.isfinite(y)]
        if len(y):
            return float(y.min()), float(y.max()), float(y.mean()), float(y.std())
        return (math.nan,) * 4


# ----------------------------------------------------------------------------------------------
# Several open files
# ----------------------------------------------------------------------------------------------
def same_format(datasets, ds):
    """The open files with the same column layout as ds (ds included): they can be overlaid."""
    return [d for d in datasets.values() if d.signature == ds.signature]


def expand_compare(datasets, keys):
    """(file, column) -> that column in every visible file of the same format."""
    out = []
    for ds_id, col in keys:
        ds = datasets[ds_id]
        for d in same_format(datasets, ds):
            k = (d.id, col)
            if col in d.df and (d.id == ds_id or d.visible) and k not in out:
                out.append(k)
    return out


def inherit_derived(datasets, ds):
    """Give a newly opened file the derived signals its same-format siblings have."""
    for other in same_format(datasets, ds):
        if other is not ds:
            for name, expr in other.derived.items():
                if name not in ds.derived:
                    try:
                        ds.set_derived(name, expr)
                    except Exception:
                        pass


def align_dataset(ds, mode) -> bool:
    """Shift ds so the alignment event (ALIGN_MODES) is at t = 0. False if the event wasn't found."""
    if mode == "manual":
        return True
    ds.offset = 0.0
    ds.compute_time()
    if mode == "start":
        return True
    e = ds.event_time(mode)
    if e is None:
        return False
    ds.offset = -e
    ds.compute_time()
    return True


def alignment_warning(mode, labels):
    name = dict(ALIGN_MODES).get(mode, mode)
    return f"No '{name}' event found in {', '.join(labels)}; left at file start"


def flight_span(datasets):
    """Launch → landing covering every visible file, or None."""
    spans = [s for s in (d.flight_span() for d in datasets.values() if d.visible) if s]
    if not spans:
        return None
    return min(s[0] for s in spans), max(s[1] for s in spans)


def state_segments(datasets, crop=None):
    """Flight-state runs [(t0, t1, state)] of the first visible file that has a state column,
    clipped to the crop (for the shading behind the graphs)."""
    segs = []
    for ds in datasets.values():
        col = ds.state_column() if ds.visible else None
        if col:
            segs = ds.segments(col)
            break
    if crop:
        c0, c1 = crop
        segs = [(max(a, c0), min(b, c1), s) for a, b, s in segs if b > c0 and a < c1]
    return segs


def find_events(datasets):
    """[(t, description)] of state changes, apogee and peak acceleration in the visible files."""
    events = []
    for ds in datasets.values():
        if not ds.visible:
            continue
        pre = "" if len(datasets) == 1 else f"{ds.label}: "
        col = ds.state_column()
        if col:
            for t0, _t1, st in ds.segments(col)[1:]:
                events.append((t0, f"{pre}{STATE_NAMES.get(st, st)} begins"))
        for c in ("alt_m", "baro_alt_m"):
            if c in ds.df:
                a = ds.array(c)
                if np.isfinite(a).any():
                    i = int(np.nanargmax(a))
                    events.append((ds.time[i], f"{pre}Apogee ({c} = {a[i]:.1f} m)"))
                break
        for c in ("imu_az_g", "kx_az_g", "ax_mps2", "high_g_accel_g"):
            if c in ds.df:
                a = np.abs(ds.array(c))
                if np.isfinite(a).any():
                    i = int(np.nanargmax(a))
                    events.append((ds.time[i], f"{pre}Peak |{c}| = {a[i]:.2f}"))
                break
    return sorted(events)


def state_at(datasets, t):
    """Flight state name at time t (from the first file with a state column), or None."""
    if t is None:
        return None
    for ds in datasets.values():
        col = ds.state_column()
        if col:
            v = value_at(ds, col, t)
            if math.isfinite(v):
                return STATE_NAMES.get(int(v), str(int(v)))
    return None


def value_at(ds, col, t, unwrap=False):
    """Value of the sample nearest to t (NaN outside the data)."""
    if ds is None or t is None or not len(ds.time) or col not in ds.df:
        return math.nan
    tt = ds.time
    if t < tt[0] or t > tt[-1]:
        return math.nan
    i = int(np.searchsorted(tt, t))
    i = min(max(i, 0), len(tt) - 1)
    if i > 0 and abs(tt[i - 1] - t) < abs(tt[i] - t):
        i -= 1
    return float(ds.values(col, unwrap)[i])


def flight_summary(datasets):
    """Text: duration, sample rate, gaps, peaks with times, state timeline, dropped rows of each file."""
    lines = []
    for ds in datasets.values():
        t = ds.time[np.isfinite(ds.time)]
        dt = np.diff(t)
        dt = dt[dt > 0]
        lines.append(f"=== {ds.label} ({ds.name}) ===")
        lines.append(f"rows {ds.n:,}   columns {len(ds.base_columns)}   time column {ds.time_col}")
        if len(t):
            lines.append(f"duration {t[-1] - t[0]:.3f} s   ({t[0]:.3f} → {t[-1]:.3f} s)")
        if len(dt):
            med = np.median(dt)
            gaps = int((dt > 5 * med).sum())
            lines.append(f"sample rate ≈ {1 / med:.1f} Hz (median Δt {med * 1e3:.3f} ms), "
                         f"max gap {dt.max() * 1e3:.1f} ms, {gaps} gaps > 5× median")

        def peak(c, absval=False, unit=""):
            if c in ds.df:
                a = ds.array(c)
                a2 = np.abs(a) if absval else a
                if np.isfinite(a2).any():
                    i = int(np.nanargmax(a2))
                    lines.append(f"  max {'|' + c + '|' if absval else c:<22} {a2[i]:12.3f} {unit:6} at t = {ds.time[i]:.3f} s")

        lines.append("Peaks:")
        for c, u in (("alt_m", "m"), ("baro_alt_m", "m"), ("speed_mps", "m/s"), ("mach", ""),
                     ("qbar_pa", "Pa"), ("tilt_deg", "deg")):
            peak(c, unit=u)
        for c, u in (("vd_mps", "m/s"), ("imu_ax_g", "g"), ("imu_ay_g", "g"), ("imu_az_g", "g"),
                     ("kx_ax_g", "g"), ("kx_ay_g", "g"), ("kx_az_g", "g"), ("high_g_accel_g", "g"),
                     ("roll_rate_dps", "deg/s"), ("p_dps", "deg/s"), ("imu_gz_dps", "deg/s"),
                     ("tab_deg", "deg"), ("current_ma", "mA")):
            peak(c, absval=True, unit=u)
        if "bus_v" in ds.df:
            v = ds.array("bus_v")
            lines.append(f"  bus voltage {np.nanmin(v):.3f} … {np.nanmax(v):.3f} V")
        col = ds.state_column()
        if col:
            lines.append("Flight states:")
            for t0, t1, st in ds.segments(col):
                lines.append(f"  {t0:10.3f} → {t1:10.3f} s  ({t1 - t0:8.3f} s)  {STATE_NAMES.get(st, st)}")
        if "dropped" in ds.df:
            lines.append(f"rows dropped by logger: {int(np.nanmax(ds.array('dropped')))}")
        if ds.derived:
            lines.append("Derived: " + ", ".join(f"{k} = {v}" for k, v in ds.derived.items()))
        lines.append("")
    return "\n".join(lines) or "No files open"


def column_stats(ds, a, b, label):
    """Text table: min / max / mean / std of every column of ds over a <= t <= b."""
    i0, i1 = ds.index_range(a, b)
    lines = [f"{ds.name}: {label} range, {i1 - i0:,} rows", "",
             f"{'column':<20}{'min':>14}{'max':>14}{'mean':>14}{'std':>14}"]
    for c in ds.df.columns:
        y = ds.array(c)[i0:i1]
        y = y[np.isfinite(y)]
        if len(y):
            lines.append(f"{c:<20}{y.min():>14.6g}{y.max():>14.6g}{y.mean():>14.6g}{y.std():>14.6g}")
        else:
            lines.append(f"{c:<20}{'—':>14}")
    return "\n".join(lines)


def compare_table(dss, align_mode):
    """Headline numbers of each file side by side, for the Compare flights window.

    Returns dict(names, units, cells, bold, extra, info):
      cells[r][c] text for metric r and column c (one column per file, then Mean and Spread when
      there are several files); bold[r][c] marks the highest value in the row.
    """
    mets = [d.metrics() for d in dss]
    names, units = [], {}
    for m in mets:
        for k, (_v, u) in m.items():
            if k not in units:
                names.append(k)
                units[k] = u
    extra = ["Mean", "Spread (max − min)"] if len(dss) > 1 else []
    cells, bold = [], []
    for name in names:
        vals = [m.get(name, (math.nan, ""))[0] for m in mets]
        finite = [v for v in vals if math.isfinite(v)]
        vmax = max(finite) if len(finite) > 1 else None
        row = [fmt(v) for v in vals]
        brow = [vmax is not None and v == vmax and min(finite) != vmax for v in vals]
        if extra:
            for v in (np.mean(finite) if finite else math.nan,
                      (max(finite) - min(finite)) if finite else math.nan):
                row.append(fmt(float(v)))
                brow.append(False)
        cells.append(row)
        bold.append(brow)
    mode = dict(ALIGN_MODES).get(align_mode, "")
    info = (f"{len(dss)} file(s). Event times use the current alignment ({mode}). "
            "Bold = highest value in the row.")
    return dict(names=names, units=[units[n] for n in names], cells=cells, bold=bold, extra=extra, info=info)


def compare_row_label(name, unit):
    return f"{name} [{unit}]" if unit else name


def export_frame(ds, cols, a, b, add_time=True):
    """The rows a <= t <= b and columns `cols` of ds as a DataFrame, with the plotted time (s) first."""
    i0, i1 = ds.index_range(a, b)
    out = ds.df.iloc[i0:i1][list(cols)].copy()
    if add_time:
        name = "time_s" if "time_s" not in out.columns else "time_s_plot"
        out.insert(0, name, ds.time[i0:i1])
    return out
