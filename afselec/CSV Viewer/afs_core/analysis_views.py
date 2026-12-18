"""
What each tab of the Analysis window shows, computed from (label, t, y, unit) signals: the numbers,
curves, peak tables and the explanatory text. The front ends only draw the results.

A signal here is a dict: {"key": any id, "label": str, "unit": str, "t": array, "y": array} holding
the samples of the analyzed range (and, for rolling stats / filters, the whole file: "t_all", "y_all",
"i0", "i1").
"""
from __future__ import annotations

import math

import numpy as np

from . import analysis as an
from .tables import fmt, is_angle, safe_name, unit_of

RANGES = ["Visible range", "Crop range", "A–B range", "Whole file"]
SPECTRUM_MODES = ["Amplitude spectrum (FFT)", "Power spectral density (Welch)"]
WELCH_SEGMENTS = [str(2 ** i) for i in range(6, 17)]
SPECTROGRAM_WINDOWS = [str(2 ** i) for i in range(5, 15)]
SPECTROGRAM_OVERLAPS = ["50%", "75%", "90%"]
HIST_BINS = ["Auto", "10", "20", "50", "100", "200", "500"]


# ----------------------------------------------------------------------------------------------
# Statistics
# ----------------------------------------------------------------------------------------------
def stats_table(signals, threshold=None):
    """Statistics of every signal -> dict(names=[row names], columns=[[cell text per row] per signal])."""
    results = [an.describe(s["t"], s["y"], s["unit"], threshold) for s in signals]
    names = []
    for res in results:
        for name, _v, _u in res:
            if name not in names:
                names.append(name)
    columns = []
    for res in results:
        col = [""] * len(names)
        for name, v, u in res:
            txt = (f"{int(v):,}" if isinstance(v, int) or (name in ("Samples", "Missing (NaN)") or
                                                             "crossings" in name.lower()) and math.isfinite(v)
                   else fmt(v)) + (f" {u}" if u and math.isfinite(v) else "")
            col[names.index(name)] = txt
        columns.append(col)
    return dict(names=names, columns=columns)


def parse_threshold(text):
    try:
        return float(text) if str(text).strip() else None
    except ValueError:
        return None


# ----------------------------------------------------------------------------------------------
# Spectrum
# ----------------------------------------------------------------------------------------------
def spectrum(signals, welch=False, window="Hann", detrend="Linear", nperseg=4096, db=False, logx=False):
    """FFT amplitude or Welch PSD of each signal.

    Returns dict(curves=[{key, label, f, Y, peaks_f, peaks_Y}], peaks=[{key, label, freq, period, amp}],
    info=str, ylabel=str). Mixed units are each scaled to their own largest peak.
    """
    curves, peak_rows, info = [], [], []
    units = {s["unit"] for s in signals}
    normalize = len(units) > 1
    for s in signals:
        u = an.uniform(s["t"], s["y"])
        if u is None or len(u[1]) < 16:
            info.append(f"{s['label']}: not enough samples")
            continue
        tt, yy, dt = u
        fs = 1 / dt
        if welch:
            f, A, nseg = an.welch_psd(yy, fs, int(nperseg), window, detrend)
            extra = f", {nseg} segments"
        else:
            f, A = an.amplitude_spectrum(yy, fs, window, detrend)
            extra = ""
        Ap = A
        if normalize:
            ref = np.max(A[1:]) if len(A) > 1 and np.max(A[1:]) > 0 else 1.0
            Ap = A / ref
        Y = (10 if welch else 20) * np.log10(Ap + 1e-30) if db else Ap
        if logx:
            f, Y, A = f[1:], Y[1:], A[1:]
        pk = an.find_peaks(f, A, 6)
        idx = [int(np.searchsorted(f, p[0])) for p in pk]
        curves.append(dict(key=s["key"], label=s["label"], f=f, Y=Y,
                           peaks_f=f[idx] if idx else np.zeros(0), peaks_Y=Y[idx] if idx else np.zeros(0)))
        uu = s["unit"]
        pu = (f"{uu}²/Hz" if uu else "/Hz") if welch else uu
        for fr, amp in pk:
            peak_rows.append(dict(key=s["key"], label=s["label"], freq=f"{fr:.5g}",
                                  period=f"{1 / fr:.5g}" if fr else "—", amp=fmt(amp, 5) + (f" {pu}" if pu else "")))
        info.append(f"{s['label']}: fs {fs:.4g} Hz, Nyquist {fs / 2:.4g} Hz, "
                    f"N {len(yy):,}, Δf {(f[1] - f[0]) if len(f) > 1 else 0:.4g} Hz{extra}")
    unit = next(iter(units)) if len(units) == 1 else ""
    if normalize:
        ylab = "Relative to each signal's largest peak"
        info.insert(0, "Mixed units → each spectrum is scaled to its own largest peak (peak table "
                       "shows real values)")
    elif welch:
        ylab = f"PSD [{unit}²/Hz]" if unit else "PSD [/Hz]"
    else:
        ylab = f"Amplitude [{unit}]" if unit else "Amplitude"
    text = "   ·   ".join(info) + ("   ·   Signals are resampled to an even grid at the "
                                   "median sample interval." if info else "")
    return dict(curves=curves, peaks=peak_rows, info=text, ylabel=ylab + (" (dB)" if db else ""))


# ----------------------------------------------------------------------------------------------
# Spectrogram
# ----------------------------------------------------------------------------------------------
def spectrogram(signal, nperseg=256, overlap=0.75, window="Hann", fmax=0.0):
    """Short-time power spectrum of one signal.

    Returns dict(error=str) or dict(S[frame, freq] in dB, x0, y0, width, height (image rectangle in
    s / Hz), levels=(lo, hi), xrange, yrange, info).
    """
    if signal is None:
        return dict(error="Tick a signal on the left.")
    u = an.uniform(signal["t"], signal["y"])
    nseg = int(nperseg)
    if u is None or len(u[1]) < 64:
        return dict(error="Not enough samples in the selected range.")
    tt, yy, dt = u
    fs = 1 / dt
    ov = float(overlap)
    # Short range: shrink the window until there are enough time slices to be useful
    asked = nseg
    while nseg > 16 and (len(yy) - nseg) // max(1, int(nseg * (1 - ov))) + 1 < 24:
        nseg //= 2
    shrunk = f" (reduced from {asked} for this short range)" if nseg != asked else ""
    centers, f, S = an.spectrogram(yy, fs, nseg, ov, window)
    step = (centers[1] - centers[0]) if len(centers) > 1 else nseg / fs
    df = f[1] - f[0]
    lo, hi = np.percentile(S, [5, 99.7])
    top = fmax or fs / 2
    info = (f"{signal['label']}: fs {fs:.4g} Hz, window {nseg} samples{shrunk} = "
            f"{nseg / fs:.4g} s, Δf {df:.4g} Hz, {len(centers)} time slices. "
            "Drag the color bar ends to change contrast.")
    return dict(S=S, x0=float(tt[0] + centers[0] - step / 2), y0=float(-df / 2), width=float(step * len(centers)),
                height=float(df * len(f)), levels=(float(lo), float(hi)), xrange=(float(tt[0]), float(tt[-1])),
                yrange=(0.0, float(min(top, fs / 2))), info=info)


def parse_overlap(text):
    return int(str(text).rstrip("%")) / 100


# ----------------------------------------------------------------------------------------------
# Histogram
# ----------------------------------------------------------------------------------------------
def histogram(signals, bins="Auto", density=False, normal_fit=True):
    """Returns dict(curves=[{key, label, edges, counts, fit_x, fit_y}], xlabel, ylabel, info)."""
    b = "auto" if bins == "Auto" else int(bins)
    curves, info, units = [], [], set()
    for s in signals:
        y = np.asarray(s["y"], float)
        y = y[np.isfinite(y)]
        if not len(y):
            continue
        units.add(s["unit"])
        edges, counts = an.histogram(y, b, density)
        mu, sd = float(np.mean(y)), float(np.std(y))
        c = dict(key=s["key"], label=s["label"], edges=edges, counts=counts.astype(float), fit_x=None, fit_y=None)
        if normal_fit and sd > 0:
            x = np.linspace(edges[0], edges[-1], 300)
            pdf = np.exp(-0.5 * ((x - mu) / sd) ** 2) / (sd * math.sqrt(2 * math.pi))
            scale = 1.0 if density else len(y) * float(np.mean(np.diff(edges)))
            c["fit_x"], c["fit_y"] = x, pdf * scale
        curves.append(c)
        info.append(f"{s['label']}: n {len(y):,}, {len(counts)} bins, μ {fmt(mu, 5)}, σ {fmt(sd, 5)}")
    unit = units.pop() if len(units) == 1 else ""
    text = "   ·   ".join(info) + ("   ·   dashed = normal distribution with the same μ, σ"
                                   if info and normal_fit else "")
    return dict(curves=curves, xlabel=f"Value [{unit}]" if unit else "Value",
                ylabel="Probability density" if density else "Count", info=text)


# ----------------------------------------------------------------------------------------------
# Correlation
# ----------------------------------------------------------------------------------------------
def correlation_matrix(signals):
    """Pearson r between every pair (common grid over the overlap) -> n x n list (NaN if no overlap)."""
    n = len(signals)
    R = [[math.nan] * n for _ in range(n)]
    for i in range(n):
        for j in range(i, n):
            if i == j:
                r = 1.0
            else:
                g = an.common_grid(signals[i]["t"], signals[i]["y"], signals[j]["t"], signals[j]["y"])
                r = an.pearson(g[1], g[2]) if g is not None else math.nan
            R[i][j] = R[j][i] = r
    return R


def corr_cell(r):
    return "—" if not math.isfinite(r) else f"{r:+.3f}"


def cross_correlation(sa, sb, max_lag_s=2.0, same=False):
    """Cross-correlation of A and B (autocorrelation when same).

    Returns dict(x=lags in s, r, marker=lag to mark or None, yrange=(-1, 1) or None, info).
    """
    if sa is None or sb is None:
        return dict(x=None, r=None, marker=None, yrange=None,
                    info="Tick at least one signal (pick the same one twice for autocorrelation).")
    g = an.common_grid(sa["t"], sa["y"], sb["t"], sb["y"])
    if g is None:
        return dict(x=None, r=None, marker=None, yrange=None, info="These signals don't overlap in time.")
    tt, ya, yb, dt = g
    lags, r = an.xcorr(ya, yb, int(max_lag_s / dt))
    x = lags * dt
    la, lb = sa["label"], sb["label"]
    out = dict(x=x, r=r, marker=None, yrange=None)
    if same:
        pk = [i for i in range(1, len(r) - 1) if x[i] > 0 and r[i] > r[i - 1] and r[i] >= r[i + 1] and r[i] > 0.2]
        if pk:
            i = pk[0]
            out["marker"] = float(x[i])
            out["info"] = (f"Autocorrelation of {la}: first repeat at {x[i]:.4g} s "
                           f"(≈ {1 / x[i]:.4g} Hz, r = {r[i]:.3f}).")
        else:
            out["info"] = f"Autocorrelation of {la}: no clear periodicity within ±{max_lag_s:g} s."
        return out
    i = int(np.argmax(np.abs(r)))
    lag = x[i]
    zero = f"zero-lag r = {r[len(r) // 2]:+.3f}; grid Δt {dt:.4g} s"
    out["yrange"] = (-1.0, 1.0)
    if abs(r[i]) < 0.3:
        out["info"] = (f"No meaningful correlation between A = {la} and B = {lb} "
                       f"(largest |r| = {abs(r[i]):.3f} < 0.3), so no delay can be estimated ({zero}).")
        return out
    out["marker"] = float(lag)
    rel = (f"A lags B by {lag:.4g} s" if lag > 0 else f"A leads B by {-lag:.4g} s" if lag < 0 else "no delay")
    edge = "  ⚠ peak is at the edge of the lag range; try a larger max lag." \
        if abs(abs(lag) - max_lag_s) < 2 * dt else ""
    out["info"] = (f"Strongest correlation r = {r[i]:+.3f} at lag {lag:+.4g} s → {rel} "
                   f"(A = {la}, B = {lb}; {zero}).{edge}")
    return out


# ----------------------------------------------------------------------------------------------
# Rolling statistics and filters (computed over the whole file, shown over the range)
# ----------------------------------------------------------------------------------------------
def rolling_curves(signal, window_s, stats):
    """[{name, stat, y}] rolling statistics of the whole file, sliced to the analyzed range."""
    t, y, i0, i1 = signal["t_all"], signal["y_all"], signal["i0"], signal["i1"]
    out = []
    for stat in stats:
        r = an.rolling(t, y, window_s, stat)   # whole file, so the window is full at the range edges
        out.append(dict(stat=stat, name=f"rolling {stat} ({window_s:g} s)", y=r[i0:i1]))
    return out


def ref_expr(col, unwrap=False):
    """Expression text for a column, wrapped in unwrap_deg/rad if unwrapping applies."""
    ref = col if col.isidentifier() else f'col("{col}")'
    if unwrap and is_angle(col):
        ref = f"unwrap_{unit_of(col)}({ref})"
    return ref


def rolling_derived(col, window_s, stats, unwrap=False):
    """[(name, expression)] derived signals for "Add checked to graphs"."""
    return [(safe_name(f"{col}_r{stat}_{window_s:g}s"), f"rolling_{stat}({ref_expr(col, unwrap)}, {window_s:g})")
            for stat in stats]


def filter_params(kind, f1, f2):
    band = kind in ("bandpass", "bandstop")
    if band:
        f1, f2 = sorted((f1, f2))
    return kind, f1, (f2 if band else None)


def filter_derived(col, kind, f1, f2, unwrap=False):
    """(name, expression) derived signal for "Add filtered signal to graphs"."""
    args = f"{f1:g}" + (f", {f2:g}" if f2 is not None else "")
    name = safe_name(f"{col}_{kind}_{f1:g}" + (f"_{f2:g}" if f2 is not None else "") + "Hz")
    return name, f"fft_{kind}({ref_expr(col, unwrap)}, {args})"


def filter_view(signal, filtered_all, kind, f1, f2):
    """Range slice of the original and filtered signal plus both spectra.

    filtered_all is an.fft_filter over the whole file (front ends cache it). Returns dict(t, y, yf,
    spectra=[(name, f, dB)], cutoffs=[log10 f], yrange, info) or dict(t, y, yf, error).
    """
    t, y, i0, i1 = signal["t_all"], signal["y_all"], signal["i0"], signal["i1"]
    out = dict(t=t[i0:i1], y=y[i0:i1], yf=filtered_all[i0:i1])
    u0 = an.uniform(t[i0:i1], y[i0:i1])
    u1 = an.uniform(t[i0:i1], filtered_all[i0:i1])
    if u0 is None or u1 is None or len(u0[1]) < 16:
        out["error"] = "Not enough samples in the selected range."
        return out
    fs = 1 / u0[2]
    top = -math.inf
    spectra = []
    for uu, name in ((u0, "original"), (u1, "filtered")):
        f, A = an.amplitude_spectrum(uu[1], 1 / uu[2], "Hann", "Linear")
        dB = 20 * np.log10(A[1:] + 1e-30)
        top = max(top, float(np.max(dB)))
        spectra.append((name, f[1:], dB))
    out["spectra"] = spectra
    out["cutoffs"] = [fc for fc in (f1, f2) if fc is not None and fc > 0]
    out["yrange"] = (top - 100, top + 5)   # 100 dB of range keeps the stop band readable
    warn = "  ⚠ cutoff above Nyquist" if max(f1, f2 or 0) >= fs / 2 else ""
    removed = np.nanstd(y[i0:i1] - filtered_all[i0:i1])
    out["info"] = (f"Zero-phase FFT filter (no time shift). fs {fs:.4g} Hz, Nyquist {fs / 2:.4g} Hz. "
                   f"Std of removed part: {fmt(removed, 4)} {signal['unit']}.{warn}")
    return out


def range_label(a, b):
    return "whole file" if not (math.isfinite(a) and math.isfinite(b)) else f"{a:.3f} → {b:.3f} s (Δ {b - a:.3f} s)"


# ----------------------------------------------------------------------------------------------
# XY plot (one column against another, e.g. a ground track)
# ----------------------------------------------------------------------------------------------
def xy_defaults(cols):
    """(x column, y column, equal aspect) to start with: a ground track when the file has one."""
    def pick(prefs):
        return next((p for p in prefs if p in cols), cols[0] if cols else None)
    return pick(["east_m", "ve_mps"]), pick(["north_m", "vn_mps"]), "east_m" in cols and "north_m" in cols


def xy_data(dss, xc, yc, a, b, color_by_time=False):
    """Traces of y against x over a <= t <= b for each file that has both columns.

    Returns dict(traces=[{id, x, y, scatter: (x, y, f) or None, start: (x, y), end: (x, y)}], info).
    f is 0..1 along time for coloring (only for a single file).
    """
    overlay = len(dss) > 1
    traces, total = [], 0
    for ds in dss:
        if xc not in ds.df or yc not in ds.df:
            continue
        i0, i1 = ds.index_range(a, b)
        x, y = ds.array(xc)[i0:i1], ds.array(yc)[i0:i1]
        ok = np.isfinite(x) & np.isfinite(y)
        total += int(ok.sum())
        tr = dict(id=ds.id, x=x, y=y, scatter=None, start=None, end=None)
        if color_by_time and ok.any() and not overlay:
            idx = np.flatnonzero(ok)
            idx = idx[:: max(1, len(idx) // 15000)]
            tt = ds.time[i0:i1][idx]
            span = (tt[-1] - tt[0]) or 1.0
            tr["scatter"] = (x[idx], y[idx], (tt - tt[0]) / span)
        if ok.any():
            f, l = np.flatnonzero(ok)[[0, -1]]
            tr["start"], tr["end"] = (float(x[f]), float(y[f])), (float(x[l]), float(y[l]))
        traces.append(tr)
    span = f"{a:.3f} → {b:.3f} s" if math.isfinite(a) and math.isfinite(b) else "whole file"
    return dict(traces=traces, info=f"{total:,} points, {span}.   ● start   ■ end")
