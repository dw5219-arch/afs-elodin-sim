"""
Sample rate over time: how often the log (or one column of it) actually got a new sample.

For every row: the rate between consecutive rows, 1 / (t[i] - t[i-1]).
For one column: a sample is a non-empty cell when the column is logged with blanks in between,
otherwise a change of value (a GPS fix copied into every row only counts when it changes).

The front ends only draw what rate_data() returns.
"""
from __future__ import annotations

import math

import numpy as np

from .tables import fmt_t

EVERY_ROW = "Every row (log rate)"
WINDOWS = ["0.05", "0.1", "0.25", "0.5", "1", "2", "5", "10"]   # rolling-rate window choices (s)
DEFAULT_WINDOW = "0.5"
GAP_FACTOR = 1.8          # an interval this many times the typical one = at least one missed sample
MAX_GAPS = 200
ROLL_POINTS = 2000


def sources(ds):
    """What can be measured: every row, then each column except the time column."""
    return [EVERY_ROW] + [c for c in ds.df.columns if c != ds.time_col]


def sample_times(ds, source, i0=0, i1=None):
    """Times (s, as plotted) of the samples of `source` in rows i0:i1, and how they were counted."""
    t = ds.time[i0:i1]
    if source == EVERY_ROW or source not in ds.df:
        return t[np.isfinite(t)], "every row"
    y = ds.values(source)[i0:i1]
    fin = np.isfinite(y)
    ok = fin & np.isfinite(t)
    tt, yy = t[ok], y[ok]
    if not len(tt):
        return tt, "no values"
    if fin.mean() < 0.95:   # logged with blanks between samples: each filled cell is a sample
        return tt, "filled cells"
    new = np.r_[True, yy[1:] != yy[:-1]]
    return tt[new], "value changes"


def _hz(v):
    if not math.isfinite(v):
        return "–"
    return f"{v:,.4g} Hz"


def _ms(v):
    if not math.isfinite(v):
        return "–"
    return f"{v * 1e3:,.4g} ms"


LOCAL = 25   # intervals on each side used for the "local" typical interval


def _medians(x, k):
    """m[j] = median(x[j:j+k]) for j = 0 .. len(x)-k (len(x) >= k)."""
    from numpy.lib.stride_tricks import sliding_window_view
    out = np.empty(len(x) - k + 1)
    step = max(1, 400_000 // k)        # chunked so a long log doesn't build one huge array
    for j in range(0, len(out), step):
        out[j:j + step] = np.median(sliding_window_view(x[j:j + step + k - 1], k), axis=1)
    return out


def _side_medians(dt, k=LOCAL):
    """Median of the k intervals just before and just after each interval (clamped at the ends)."""
    n = len(dt)
    if n <= k + 1:
        m = float(np.median(dt))
        return np.full(n, m), np.full(n, m)
    m = _medians(dt, k)                     # m[j] covers dt[j : j+k]
    idx = np.arange(n)
    left = m[np.clip(idx - k, 0, len(m) - 1)]
    right = m[np.clip(idx + 1, 0, len(m) - 1)]
    return left, right


def _centered_median(dt, k=2 * LOCAL + 1):
    n = len(dt)
    if n <= k:
        return np.full(n, float(np.median(dt)))
    m = _medians(dt, k)
    return m[np.clip(np.arange(n) - k // 2, 0, len(m) - 1)]


def _segments(t, hz, window, span, n=ROLL_POINTS, tol=1.25):
    """Split the time span into stretches of steady rate: [(t0, t1, typical Hz)].
    A new stretch starts when the local rate stays more than `tol`x away for a while."""
    if len(t) < 2 or not span > 0:
        return []
    grid = np.linspace(t[0], t[-1], min(n, len(t)))
    r = np.interp(grid, t, hz)
    need = max(2, int(math.ceil(max(window, span / 100) / (span / max(len(grid) - 1, 1)))))
    lr = np.log(np.where(r > 0, r, np.nan))
    lim = math.log(tol)
    bounds, start, run = [0], 0, 0
    for j in range(1, len(grid)):
        ref = np.nanmedian(lr[start:j]) if j - start > 0 else lr[start]
        if np.isfinite(lr[j]) and np.isfinite(ref) and abs(lr[j] - ref) > lim:
            run += 1
            if run >= need:
                start = j - run + 1
                bounds.append(start)
                run = 0
        else:
            run = 0
    bounds.append(len(grid) - 1)
    segs = []
    for a, b in zip(bounds[:-1], bounds[1:]):
        if b <= a:
            continue
        seg = r[a:b + 1]
        segs.append((float(grid[a]), float(grid[b]), float(np.nanmedian(seg)) if np.isfinite(seg).any() else math.nan))
    return segs


def rate_data(ds, source, a=-math.inf, b=math.inf, window=0.5):
    """Sample rate of `source` over a <= t <= b.

    Returns dict(
        t, rate:            instantaneous rate 1/dt (Hz), at the later sample of each pair
        roll_t, roll_rate:  samples per second in a centered `window`-second window
        median_hz:          typical rate (1 / median interval)
        yrange:             a y range that ignores the odd huge 1/dt spike
        hist_edges, hist_counts: histogram of the intervals (ms)
        summary:            [(name, value text)]
        gaps:               [(start time, end time, length text, missed samples)] longest first
        segments:           [(t0, t1, typical Hz)] stretches logged at a steady rate
        info:               one line describing what was counted
    )
    """
    i0, i1 = ds.index_range(a, b)
    ev, how = sample_times(ds, source, i0, i1)
    window = float(window) if window and float(window) > 0 else 0.5
    out = dict(t=np.zeros(0), rate=np.zeros(0), roll_t=np.zeros(0), roll_rate=np.zeros(0), median_hz=math.nan,
               yrange=None, hist_edges=np.zeros(0), hist_counts=np.zeros(0), summary=[], gaps=[],
               segments=[], info="", source=source)
    name = "every row" if source == EVERY_ROW else source
    if len(ev) < 2:
        out["info"] = f"{name}: fewer than two samples in this range."
        return out

    dt = np.diff(ev)
    pos = dt > 0
    rate = np.full(len(dt), np.nan)
    rate[pos] = 1.0 / dt[pos]
    out["t"], out["rate"] = ev[1:], rate

    span = ev[-1] - ev[0]
    med_dt = float(np.median(dt[pos])) if pos.any() else math.nan
    med_hz = 1.0 / med_dt if med_dt > 0 else math.nan
    out["median_hz"] = med_hz

    # Rolling rate: samples inside a centered window / the part of the window that has data
    n_grid = int(min(ROLL_POINTS, max(2, len(ev))))
    grid = np.linspace(ev[0], ev[-1], n_grid)
    lo, hi = np.maximum(grid - window / 2, ev[0]), np.minimum(grid + window / 2, ev[-1])
    count = np.searchsorted(ev, hi, "right") - np.searchsorted(ev, lo, "left")
    width = hi - lo
    roll = np.full(n_grid, np.nan)
    good = width > 0
    roll[good] = count[good] / width[good]
    # the window is clipped at both ends of the data, where one sample more or less swings the
    # estimate a lot: only keep the ends if at least half a window fits
    good &= width >= min(window, span) / 2
    roll[~good] = np.nan
    out["roll_t"], out["roll_rate"] = grid, roll

    fr = rate[np.isfinite(rate)]
    top = max(np.nanpercentile(fr, 99.5) if len(fr) else 0, np.nanmax(roll) if np.isfinite(roll).any() else 0)
    if top > 0:
        out["yrange"] = [0.0, float(top * 1.15)]

    # Histogram of the intervals, cut at the 99.9th percentile so one long gap doesn't flatten it
    if pos.any():
        hi_ms = float(np.percentile(dt[pos], 99.9)) * 1e3
        if not hi_ms > 0:
            hi_ms = float(dt[pos].max()) * 1e3
        counts, edges = np.histogram(dt[pos] * 1e3, bins=min(120, max(10, int(np.sqrt(pos.sum())))),
                                     range=(0.0, hi_ms * 1.05))
        out["hist_edges"], out["hist_counts"] = edges, counts.astype(float)
        over = int((dt[pos] * 1e3 > hi_ms * 1.05).sum())
    else:
        over = 0

    # Gaps: intervals much longer than the typical interval on *both* sides of them, so a log that
    # switches rate (10 Hz on the pad, 200 Hz in flight) isn't one long list of "gaps"
    left, right = _side_medians(dt)
    ref = np.maximum(left, right)
    gaps_i = np.flatnonzero(dt > GAP_FACTOR * ref)
    order = gaps_i[np.argsort(-dt[gaps_i])][:MAX_GAPS]
    out["gaps"] = [(float(ev[i]), float(ev[i + 1]), _ms(float(dt[i])), int(round(dt[i] / ref[i])) - 1)
                   for i in order]
    missed = int(np.maximum(np.round(dt[gaps_i] / ref[gaps_i]) - 1, 0).sum()) if len(gaps_i) else 0

    # Stretches logged at a steady rate
    local = _centered_median(dt)
    segs = _segments(ev[1:], np.where(local > 0, 1.0 / np.where(local > 0, local, 1.0), np.nan), window, span)
    if segs:
        segs[0] = (float(ev[0]),) + segs[0][1:]
    out["segments"] = segs

    p5, p95 = (np.percentile(fr, [5, 95]) if len(fr) else (math.nan, math.nan))
    s = [
        ("Samples", f"{len(ev):,}"),
        ("Time span", f"{fmt_t(ev[0])} → {fmt_t(ev[-1])}  ({span:,.4g} s)"),
        ("Typical rate (1 / median interval)", _hz(med_hz)),
        ("Average rate (samples / span)", _hz((len(ev) - 1) / span if span > 0 else math.nan)),
    ]
    if 1 < len(segs) <= 12:
        for t0, t1, hz in segs:
            s.append((f"   {t0:,.2f} → {t1:,.2f} s", _hz(hz)))
    elif len(segs) > 12:
        s.append(("Steady-rate stretches", f"{len(segs)} (the rate keeps changing)"))
    s += [
        ("Typical interval", _ms(med_dt)),
        ("Interval jitter (std)", _ms(float(np.std(dt[pos])) if pos.any() else math.nan)),
        ("Middle 90 % of rates", f"{_hz(p5)} – {_hz(p95)}"),
        ("Longest interval", _ms(float(dt.max()))),
        ("Shortest interval", _ms(float(dt[pos].min())) if pos.any() else "–"),
        (f"Gaps (> {GAP_FACTOR:g} × the local interval)", f"{len(gaps_i):,}  (~{missed:,} samples missed)"),
    ]
    dup = int((~pos).sum())
    if dup:
        s.append(("Repeated / backward timestamps", f"{dup:,}"))
    if over:
        s.append(("Intervals beyond the histogram", f"{over:,}"))
    out["summary"] = s
    rng = (f"{fmt_t(a)} → {fmt_t(b)}" if math.isfinite(a) and math.isfinite(b) else "whole file")
    counted = {"every row": "each row is a sample",
               "filled cells": "each non-empty cell is a sample (the column has blanks between samples)",
               "value changes": "a sample is counted each time the value changes"}[how]
    out["info"] = f"{name}, {rng}: {counted}. Rolling rate over {window:g} s."
    return out
