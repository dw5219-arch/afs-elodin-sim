"""Overlay the simulated Flight 2 on the real Flight 2 log.

    uv run python -m afs_sim.overlay          # -> results/flight2_overlay.png + a table

Both are lined up on ignition: the start of the first logged row where the accelerometer along the
nose exceeds 2 g. (Rows are timestamped at their end, and Flight 2's first thrusting row is 63 ms
long, so lining up on the 2 g row itself would put the real flight ~60 ms early.)
Compared like with like where possible:
  axial accel     board's raw accelerometer (ay + ba_y)    vs the sim's accelerometer output
  altitude        board's barometer altitude (baro_alt_m)  vs the sim's true altitude
  vertical speed  team's corrected replay of Flight 2      vs the sim's true vertical speed
                  (the board's own velocity was corrupted by the magnetometer; see Flight Data/README)
"""

from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import polars as pl

from . import vehicle as V
from .run import ROOT, simulate
from .scenario import flight2

REAL = "Flight Data/Flight 2/AFS Flight 2(Dec 5th).csv"
REPLAY = "Flight Data/Flight 2/AFS Flight 2(Dec 5th)_sim.csv"
BLUE, ORANGE = "#257de0", "#f47230"  # categorical slots 1-2 (validated)
INK, INK2, GRID = "#1f1f1f", "#6b6b6b", "#e6e6e6"


def _load(path: Path) -> pl.DataFrame:
    return pl.read_csv(path, infer_schema_length=0).select(
        pl.all().cast(pl.Float64, strict=False)
    )


def _ignition(t, accel_axial):
    """Start of the first row above 2 g (= the end of the row before it)."""
    return float(t[np.argmax(accel_axial > 2 * V.G0) - 1])


def _smooth(x, n):
    return np.convolve(x, np.ones(n) / n, mode="same") if n > 1 else x


def series():
    afs = V.afselec_root()
    real, rep = _load(afs / REAL), _load(afs / REPLAY)
    rt = real["t_us"].to_numpy() * 1e-6
    r_acc = (real["ay_mps2"] + real["ba_y_mps2"]).to_numpy()
    r0 = _ignition(rt, r_acc)
    pt = rep["t_us"].to_numpy() * 1e-6
    p0 = _ignition(pt, (rep["ay_mps2"] + rep["ba_y_mps2"]).to_numpy())

    csv, _ = simulate(flight2(), verbose=True)
    sim, tr = pl.read_csv(csv), pl.read_csv(ROOT / "out" / "flight2_truth.csv")
    st = sim["t_us"].to_numpy() * 1e-6
    s0 = _ignition(st, sim["ay_mps2"].to_numpy())
    tt = tr["t_s"].to_numpy()

    return {
        "accel": (rt - r0, r_acc / V.G0, st - s0, sim["ay_mps2"].to_numpy() / V.G0),
        "alt": (
            rt - r0,
            real["baro_alt_m"].to_numpy(),
            tt - s0,
            tr["alt_m"].to_numpy(),
        ),
        "vz": (pt - p0, -rep["vd_mps"].to_numpy(), tt - s0, tr["vz_mps"].to_numpy()),
    }


def metrics(t, alt, vz, acc):
    """Key numbers from one flight (times since liftoff)."""
    m = {}
    up = t >= 0
    burn_end = t[up][np.argmax(acc[up] < 0)]  # drag takes over
    m["burn (to accel < 0), s"] = burn_end
    m["peak axial accel, g"] = acc[(t >= 0) & (t < 2)].max()
    m["peak vertical speed, m/s"] = vz[(t >= 0) & (t < 10)].max()
    a = alt["v"]
    i = int(np.argmax(np.where((alt["t"] >= 0) & (alt["t"] < 20), a, -np.inf)))
    m["apogee, m"], m["apogee time, s"] = a[i], alt["t"][i]
    desc = (alt["t"] > alt["t"][i] + 12) & (a < 200) & (a > 30)
    if desc.sum() > 10:
        m["descent rate, m/s"] = -np.polyfit(alt["t"][desc], a[desc], 1)[0]
    land = np.nonzero((alt["t"] > alt["t"][i]) & (a < 3))[0]
    m["landing, s"] = alt["t"][land[0]] if len(land) else np.nan
    return m


def plot(s, path: Path):
    plt.rcParams.update(
        {
            "font.size": 10,
            "axes.edgecolor": INK2,
            "axes.labelcolor": INK2,
            "xtick.color": INK2,
            "ytick.color": INK2,
            "axes.titlecolor": INK,
            "axes.titlesize": 11,
            "axes.titleweight": "bold",
        }
    )
    fig, ax = plt.subplots(2, 2, figsize=(12, 7.5), constrained_layout=True)
    panels = [
        (
            ax[0, 0],
            "accel",
            "Acceleration along the nose (burn)",
            "g",
            (-0.3, 2.0),
            None,
        ),
        (ax[0, 1], "vz", "Vertical speed (ascent)", "m/s", (-0.5, 10), None),
        (ax[1, 0], "alt", "Altitude (ascent)", "m", (-0.5, 10), 1),
        (ax[1, 1], "alt", "Altitude (ignition to landing)", "m", (-2, 60), 5),
    ]
    for a, key, title, unit, (x0, x1), smooth_s in panels:
        rt, rv, stt, sv = s[key]
        if (
            smooth_s
        ):  # baro noise: show the measured altitude lightly smoothed (3 samples)
            rv = _smooth(rv, 3)
        mr, ms = (rt >= x0) & (rt <= x1), (stt >= x0) & (stt <= x1)
        a.plot(rt[mr], rv[mr], color=BLUE, lw=2, label="Flight 2 (measured)")
        a.plot(stt[ms], sv[ms], color=ORANGE, lw=2, ls=(0, (5, 2)), label="Elodin sim")
        a.set_title(title, loc="left")
        a.set_xlabel("time since ignition, s")
        a.set_ylabel(unit)
        a.set_xlim(x0, x1)
        a.grid(True, color=GRID, lw=0.8)
        a.set_axisbelow(True)
        for sp in ("top", "right"):
            a.spines[sp].set_visible(False)
    handles, labels = ax[0, 0].get_legend_handles_labels()
    fig.legend(
        handles, labels, loc="upper right", ncol=2, frameon=False, labelcolor=INK
    )
    fig.suptitle(
        "AFS Flight 2 (Dec 5, 2026): measured vs. Elodin sim, aligned at ignition",
        x=0.01,
        ha="left",
        color=INK,
        fontsize=13,
        fontweight="bold",
    )
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=150)


def main():
    s = series()
    rt, ra, st, sa = s["accel"]
    real = metrics(
        rt,
        {"t": s["alt"][0], "v": _smooth(s["alt"][1], 3)},
        np.interp(rt, s["vz"][0], s["vz"][1]),
        ra,
    )
    sim = metrics(
        st,
        {"t": s["alt"][2], "v": s["alt"][3]},
        np.interp(st, s["vz"][2], s["vz"][3]),
        sa,
    )
    print(f"\n{'':28s} {'Flight 2':>10s} {'Sim':>10s} {'diff':>8s}")
    for k in real:
        r, m = real[k], sim.get(k, np.nan)
        print(f"{k:28s} {r:10.2f} {m:10.2f} {100 * (m - r) / r:+7.0f}%")
    out = ROOT / "results" / "flight2_overlay.png"
    plot(s, out)
    print(f"\n-> {out}")


if __name__ == "__main__":
    main()
