"""
Roll / fin-tab response fit for the AFS Flight Data Viewer (no user interface).

Fits the roll model the flight software uses (roll_params.h, roll_control.h) to a log with tab
deflections, the same way as AFS_Matlab/FinTabSim/afs_fit_roll_test.m:

    roll_accel = B_DELTA*qbar*tab - B_P*(qbar/V)*p + B_0*qbar          [deg/s^2]

    held tab ->  p_ss = RATE_PER_DEG_PER_MPS * V * (tab - TRIM_DEG)      RATE = B_DELTA/B_P
                 tau  = V / (B_P*qbar)                                   TRIM = -B_0/B_DELTA

1. Rows (roll_test == 1, or any time range) resampled to 300 Hz per contiguous stretch; roll
   acceleration from a Savitzky-Golay derivative of the roll rate (33 ms).
2. Equation error: linear least squares, scanning the servo delay and first-order lag.
3. Output error (final values): the three constants whose simulated roll rate best matches the
   measured one (no differentiation, so gyro noise doesn't bias them).
4. Checks, each a fit of one parameter against speed / dynamic pressure: per-doublet L_delta vs qbar,
   damping vs qbar/V, bias vs qbar, the time constant vs speed, and the steady roll rate of each
   held tab step vs speed and tab angle.

The desktop window is roll_fit.py (RollFitView); the web viewer has its own. Both call fit_roll,
report, roll_params_header and csv_texts from here.
"""
from __future__ import annotations

import csv
import datetime
import io
import math
import os

import numpy as np
from scipy.ndimage import uniform_filter1d
from scipy.optimize import least_squares
from scipy.signal import lfilter

FS = 300.0                 # resampling rate, Hz
SG_MS = 33.0               # Savitzky-Golay derivative window
GAP_S = 0.05               # a gap longer than this starts a new stretch
DELAYS_MS = np.arange(0, 82, 2)
LAGS_MS = (0, 10, 20, 30, 40)
RATE_COLS = ("roll_rate_dps", "q_dps")
R_AIR, T_STD = 287.05, 288.15


# ----------------------------------------------------------------------------------------------
# Selecting the rows
# ----------------------------------------------------------------------------------------------
class Selection:
    """Arrays of the usable rows and where they came from."""

    def __init__(self, t, p, V, q, tab, group, what, notes):
        self.t, self.p, self.V, self.q, self.tab, self.group = t, p, V, q, tab, group
        self.what, self.notes = what, notes


def select_rows(ds, mode, span=None, min_qbar=50.0, min_speed=5.0):
    """mode 'rolltest' (roll_test == 1) or 'range' (span = (t0, t1)). Raises ValueError with a reason."""
    df = ds.df
    notes = []
    rate_col = next((c for c in RATE_COLS if c in df), None)
    missing = [n for n, ok in (("roll_rate_dps", rate_col), ("tab_deg", "tab_deg" in df),
                               ("speed_mps", "speed_mps" in df)) if not ok]
    if missing:
        raise ValueError(f"{ds.label} has no {', '.join(missing)} column. This needs a nav log "
                         "(nav_NNN.csv) with tab deflections.")
    if rate_col != "roll_rate_dps":
        notes.append(f"roll rate from {rate_col}")
    t = ds.time
    p, V, tab = ds.array(rate_col), ds.array("speed_mps"), ds.array("tab_deg")
    if "qbar_pa" in df:
        q = ds.array("qbar_pa")
    elif "pressure_mbar" in df:
        q = 0.5 * ds.array("pressure_mbar") * 100 / (R_AIR * T_STD) * V ** 2
        notes.append("qbar from pressure_mbar and speed (15 °C air), no qbar_pa column")
    else:
        q = 0.5 * 1.2 * V ** 2
        notes.append("qbar from speed with 1.2 kg/m³ air, no qbar_pa column")
    use = np.isfinite(t) & np.isfinite(p) & np.isfinite(V) & np.isfinite(q) & np.isfinite(tab)
    use &= (q > min_qbar) & (V > min_speed)
    if mode == "rolltest":
        if "roll_test" not in df:
            raise ValueError(f"{ds.label} has no roll_test column. Pick a time range instead.")
        use &= ds.array("roll_test") == 1
        what = "roll-test rows (roll_test = 1)"
    else:
        a, b = span if span else (-math.inf, math.inf)
        use &= (t >= a) & (t <= b)
        what = ("rows " + (f"{a:.2f} → {b:.2f} s" if math.isfinite(a) and math.isfinite(b) else "of the whole file"))
    group = ds.array("doublet") if "doublet" in df else None
    if group is not None and not np.any(group[use] > 0):
        group = None
    n = int(use.sum())
    if n < 50:
        hint = (" Did the roll test run (roll_test = 1 rows)? Otherwise pick a time range with tab moves."
                if mode == "rolltest" else " Widen the range or lower the minimum qbar.")
        raise ValueError(f"Only {n} usable rows ({what}, qbar > {min_qbar:g} Pa, speed > {min_speed:g} m/s).{hint}")
    if np.ptp(tab[use]) == 0:
        raise ValueError(f"The tab never moves in the {what}: nothing to fit.")
    return Selection(t[use], p[use], V[use], q[use], tab[use], None if group is None else group[use], what, notes)


# ----------------------------------------------------------------------------------------------
# Resampling, derivative, servo model
# ----------------------------------------------------------------------------------------------
def _prev_interp(t_src, x_src, t_new, before=None):
    i = np.searchsorted(t_src, t_new, "right") - 1
    out = x_src[np.clip(i, 0, len(x_src) - 1)].astype(float)
    if before is not None:
        out[i < 0] = before
    return out


def resample(sel, fs=FS, sg_ms=SG_MS):
    m = max(1, round(sg_ms * 1e-3 * fs / 2))
    k = np.arange(-m, m + 1)
    c = k / np.sum(k ** 2) * fs                     # quadratic SG first-derivative coefficients
    t = sel.t
    brk = np.r_[0, np.flatnonzero(np.diff(t) > GAP_S) + 1, len(t)]
    G = []
    for s0, s1 in zip(brk[:-1], brk[1:]):
        r = slice(s0, s1)
        if s1 - s0 < 4 * m or t[s1 - 1] - t[s0] < 4 * m / fs:
            continue
        tg = np.arange(t[s0], t[s1 - 1], 1 / fs)
        if len(tg) < 4 * m:
            continue
        g = dict(t=tg, p=np.interp(tg, t[r], sel.p[r]), V=np.interp(tg, t[r], sel.V[r]),
                 q=np.interp(tg, t[r], sel.q[r]), tab=_prev_interp(t[r], sel.tab[r], tg))
        g["dbl"] = _prev_interp(t[r], sel.group[r], tg) if sel.group is not None else \
            np.floor((tg - tg[0]) / 1.0) + 1 + 1000 * len(G)          # 1 s windows without doublets
        g["alpha"] = np.correlate(g["p"], c, "same")                    # alpha[n] = sum_k c_k p[n+k]
        valid = np.zeros(len(tg), bool)
        valid[m:len(tg) - m] = True
        g["valid"] = valid
        G.append(g)
    if not G:
        raise ValueError("The selected rows are too short to fit (each stretch needs ~0.15 s).")
    return G, 2 * m + 1


def tab_eff(g, delay_ms, lag_ms):
    """Effective tab angle: the command delayed, then a first-order lag."""
    d = _prev_interp(g["t"], g["tab"], g["t"] - delay_ms * 1e-3, before=g["tab"][0])
    if lag_ms > 0:
        a = math.exp(-(g["t"][1] - g["t"][0]) / (lag_ms * 1e-3))
        d, _ = lfilter([1 - a], [1, -a], d, zi=[a * d[0]])
    return d


def _sm(x, w):
    return uniform_filter1d(np.asarray(x, float), w, mode="nearest")


def _regressors(G, delay, lag, w):
    X, y = [], []
    for g in G:
        de, ps, v = _sm(tab_eff(g, delay, lag), w), _sm(g["p"], w), g["valid"]
        X.append(np.column_stack([g["q"][v] * de[v], -(g["q"][v] / g["V"][v]) * ps[v], g["q"][v]]))
        y.append(g["alpha"][v])
    return np.vstack(X), np.concatenate(y)


def simulate(G, dEff, b):
    """Roll rate from p' = bD*q*d - bP*(q/V)*p + b0*q, exact over each sample, from the measured p0."""
    out = []
    for g, d in zip(G, dEff):
        dt = g["t"][1] - g["t"][0]
        a = b[1] * g["q"] / g["V"]
        u = b[0] * g["q"] * d + b[2] * g["q"]
        e = np.exp(-a * dt)
        ss = np.where(a > 1e-9, u / np.where(a > 1e-9, a, 1), 0.0)
        e_l, ss_l, u_l, a_l = e.tolist(), ss.tolist(), u.tolist(), a.tolist()
        pp = [float(g["p"][0])]
        x = pp[0]
        for k in range(len(e_l) - 1):
            if a_l[k] > 1e-9:
                x = x * e_l[k] + (1 - e_l[k]) * ss_l[k]
            else:
                x = x + u_l[k] * dt
            pp.append(x)
        out.append(np.array(pp))
    return out


def _r2(y, yhat):
    ss = np.sum((y - np.mean(y)) ** 2)
    return float(1 - np.sum((y - yhat) ** 2) / ss) if ss > 0 else float("nan")


def line_fit(x, y, through_zero=False):
    """Least-squares line. Returns dict slope, intercept, slope_se, r2, n."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    ok = np.isfinite(x) & np.isfinite(y)
    x, y = x[ok], y[ok]
    n = len(x)
    out = dict(slope=float("nan"), intercept=0.0, slope_se=float("nan"), r2=float("nan"), n=n)
    if n < (1 if through_zero else 2) or not np.any(x):
        return out
    if through_zero:
        s = float(np.sum(x * y) / np.sum(x * x))
        res = y - s * x
        dof = max(n - 1, 1)
        out.update(slope=s, slope_se=float(math.sqrt(np.sum(res ** 2) / dof / np.sum(x * x))) if n > 1 else float("nan"),
                   r2=float(1 - np.sum(res ** 2) / np.sum(y ** 2)) if np.any(y) else float("nan"))
    else:
        A = np.column_stack([x, np.ones(n)])
        (s, c), *_ = np.linalg.lstsq(A, y, rcond=None)
        res = y - (s * x + c)
        sxx = np.sum((x - x.mean()) ** 2)
        out.update(slope=float(s), intercept=float(c),
                   slope_se=float(math.sqrt(np.sum(res ** 2) / max(n - 2, 1) / sxx)) if n > 2 and sxx > 0 else float("nan"),
                   r2=_r2(y, s * x + c))
    return out


# ----------------------------------------------------------------------------------------------
# The fit
# ----------------------------------------------------------------------------------------------
def fit_roll(sel, delays_ms=DELAYS_MS, lags_ms=LAGS_MS, progress=None):
    G, w = resample(sel)
    # 1. equation error, scanning servo delay and lag
    best = None
    total = len(delays_ms) * len(lags_ms)
    for i, d in enumerate(delays_ms):
        for lag in lags_ms:
            X, y = _regressors(G, d, lag, w)
            b, *_ = np.linalg.lstsq(X, y, rcond=None)
            rss = float(np.sum((y - X @ b) ** 2))
            if best is None or rss < best["rss"]:
                best = dict(rss=rss, b=b, delay=float(d), lag=float(lag), r2=_r2(y, X @ b))
        if progress:
            progress((i + 1) * len(lags_ms) / total)
    bEE = best["b"]
    # 2. output error. The equation error trades servo delay against lag (both look like "later"), so
    #    the output-error fit is repeated along that ridge (delay + lag ~ constant) and the best kept.
    pm = np.concatenate([g["p"] for g in G])
    scale = np.abs(bEE) + 1e-3

    def oe_fit(delay, lag, z0):
        dEff = [tab_eff(g, delay, lag) for g in G]

        def resid(z):
            b = z * scale
            if b[1] <= 0:
                return np.full(len(pm), 1e6)
            return np.concatenate(simulate(G, dEff, b)) - pm

        sol = least_squares(resid, z0, x_scale="jac", method="lm", max_nfev=200)
        return float(np.sum(sol.fun ** 2)), sol.x, dEff

    z0 = bEE / scale
    if bEE[1] <= 0:
        z0[1] = 1.0
    ridge = best["delay"] + best["lag"]
    cands = sorted({(float(max(0.0, ridge - lag + dd)), float(lag)) for lag in lags_ms for dd in (-6, -3, 0, 3, 6)})
    oe = None
    for i, (d, lag) in enumerate(cands):
        cost, z, dEff = oe_fit(d, lag, oe["z"] if oe else z0)
        if oe is None or cost < oe["cost"]:
            oe = dict(cost=cost, z=z, dEff=dEff, delay=d, lag=lag)
        if progress:
            progress(1.0 + (i + 1) / len(cands))
    b, dEff = oe["z"] * scale, oe["dEff"]
    pSim = simulate(G, dEff, b)
    r2rate = _r2(pm, np.concatenate(pSim))
    best["delay"], best["lag"] = oe["delay"], oe["lag"]

    R = dict(bDelta=float(b[0]), bP=float(b[1]), b0=float(b[2]), delayMs=best["delay"], lagMs=best["lag"],
             r2Accel=best["r2"], r2Rate=r2rate, ee=dict(bDelta=float(bEE[0]), bP=float(bEE[1]), b0=float(bEE[2])),
             what=sel.what, notes=list(sel.notes), nRows=len(sel.t),
             V=(float(sel.V.min()), float(sel.V.max())), qbar=(float(sel.q.min()), float(sel.q.max())))
    R["K"] = R["bDelta"] / R["bP"]
    R["trim"] = -R["b0"] / R["bDelta"] if R["bDelta"] else float("nan")
    R["rho"] = float(np.median(2 * sel.q / sel.V ** 2))      # air density seen in the data, for tau(V)

    # 3. per-doublet (or per 1 s window) local fits
    D = []
    for g, de in zip(G, dEff):
        des, ps = _sm(de, w), _sm(g["p"], w)
        for k in np.unique(g["dbl"][g["valid"]]):
            r = g["valid"] & (g["dbl"] == k)
            if r.sum() < 0.5 * FS or len(np.unique(g["tab"][r])) < 2:
                continue
            Xd = np.column_stack([des[r], ps[r], np.ones(int(r.sum()))])
            L, *_ = np.linalg.lstsq(Xd, g["alpha"][r], rcond=None)
            D.append(dict(group=int(k) if sel.group is not None else len(D) + 1, L_delta=float(L[0]),
                          L_p=float(L[1]), L_0=float(L[2]), qbar_pa=float(g["q"][r].mean()),
                          speed_mps=float(g["V"][r].mean()), q_over_V=float((g["q"][r] / g["V"][r]).mean()),
                          amp_deg=float(np.max(np.abs(g["tab"][r]))), tau_s=float(-1 / L[1]) if L[1] < 0 else float("nan")))
    R["doublets"] = D
    R["grouping"] = "doublet" if sel.group is not None else "1 s window"

    # 4. steady roll rate of each held tab step
    S = []
    for g in G:
        edges = np.r_[0, np.flatnonzero(np.diff(g["tab"]) != 0) + 1, len(g["tab"])]
        for e0, e1 in zip(edges[:-1], edges[1:]):
            tab = float(g["tab"][e0])
            if tab == 0 or e1 - e0 < 0.15 * FS:
                continue
            Vm, qm = float(g["V"][e0:e1].mean()), float(g["q"][e0:e1].mean())
            tau = Vm / (R["bP"] * qm)
            dur = (e1 - e0) / FS
            if dur < 3 * tau + (R["delayMs"] + R["lagMs"]) * 1e-3:
                continue
            tail = slice(e0 + int(round(0.6 * (e1 - e0))), e1)
            pt, Vt = float(g["p"][tail].mean()), float(g["V"][tail].mean())
            S.append(dict(t_s=float(g["t"][e0]), tab_deg=tab, speed_mps=Vt, qbar_pa=float(g["q"][tail].mean()),
                          rate_dps=pt, rate_per_mps=pt / Vt, tau_model_s=tau, duration_s=dur,
                          K=pt / (Vt * (tab - R["trim"])) if tab != R["trim"] else float("nan")))
    R["steps"] = S

    # 5. one fit per parameter, from the points above
    Dv = {k: np.array([d[k] for d in D]) for k in ("L_delta", "L_p", "L_0", "qbar_pa", "q_over_V", "speed_mps", "tau_s")} \
        if D else None
    R["param_fits"] = pf = {}
    if Dv is not None:
        pf["L_delta"] = line_fit(Dv["qbar_pa"], Dv["L_delta"], through_zero=True)
        pf["L_delta_free"] = line_fit(Dv["qbar_pa"], Dv["L_delta"])
        pf["damping"] = line_fit(Dv["q_over_V"], -Dv["L_p"], through_zero=True)
        pf["L_0"] = line_fit(Dv["qbar_pa"], Dv["L_0"], through_zero=True)
        ok = np.isfinite(Dv["tau_s"]) & (Dv["tau_s"] > 0)
        # tau = 2/(B_P*rho*V) -> 1/tau linear in V through 0
        pf["inv_tau"] = line_fit(Dv["speed_mps"][ok], 1 / Dv["tau_s"][ok], through_zero=True)
    if S:
        Sv = {k: np.array([s[k] for s in S]) for k in ("tab_deg", "speed_mps", "rate_per_mps", "K")}
        pf["rate_vs_tab"] = line_fit(Sv["tab_deg"], Sv["rate_per_mps"])        # p/V = K*tab - K*trim
        pf["K_vs_speed"] = line_fit(Sv["speed_mps"], Sv["K"])                  # flat expected
        pf["K_median"] = float(np.nanmedian(Sv["K"]))
    R["G"], R["pSim"], R["dEff"] = G, pSim, dEff
    return R


# ----------------------------------------------------------------------------------------------
# Text, CSV and roll_params.h output
# ----------------------------------------------------------------------------------------------
def fmt(x, digits=4):
    return "—" if x is None or not np.isfinite(x) else f"{x:.{digits}g}"


def params_table(R):
    """[(name, value, unit, meaning)] in the order the firmware cares about."""
    rows = [
        ("ROLL_FIT_RATE_PER_DEG_PER_MPS", R["K"], "(deg/s)/(deg·m/s)",
         "steady roll rate per deg of tab per m/s (= B_DELTA/B_P); what the controller and roll test use"),
        ("ROLL_FIT_TRIM_DEG", R["trim"], "deg", "tab angle that cancels the built-in roll (= -B_0/B_DELTA)"),
        ("ROLL_FIT_B_DELTA", R["bDelta"], "(deg/s²)/(deg·Pa)", "tab effectiveness"),
        ("ROLL_FIT_B_P", R["bP"], "m²/kg", "roll damping: (1/s) per (Pa per m/s)"),
        ("ROLL_FIT_B_0", R["b0"], "(deg/s²)/Pa", "built-in roll (fin cant, motor)"),
        ("ROLL_FIT_SERVO_DELAY_MS", R["delayMs"], "ms", f"command to tab delay (+ {R['lagMs']:g} ms first-order lag)"),
        ("servo_lag_ms", R["lagMs"], "ms", "first-order servo lag (informational)"),
        ("ROLL_FIT_R2", R["r2Rate"], "", "share of the roll rate the model explains"),
        ("r2_roll_accel", R["r2Accel"], "", "share of the roll acceleration explained (equation error)"),
        ("ROLL_FIT_DOUBLETS", len(R["doublets"]), "", f"{R['grouping']}s used"),
        ("air_density", R["rho"], "kg/m³", "median 2·qbar/V² in the data (for tau vs speed)"),
    ]
    return rows


def report(R, source):
    pf = R["param_fits"]
    K, trim, bD, bP, b0 = R["K"], R["trim"], R["bDelta"], R["bP"], R["b0"]
    L = []
    a = L.append
    a(f"Roll / fin-tab fit: {source}")
    a(f"  {R['nRows']} {R['what']}, {len(R['doublets'])} {R['grouping']}s, {len(R['steps'])} steady tab steps")
    a(f"  speed {R['V'][0]:.0f}..{R['V'][1]:.0f} m/s, qbar {R['qbar'][0]:.0f}..{R['qbar'][1]:.0f} Pa")
    for n in R["notes"]:
        a(f"  note: {n}")
    a(f"  servo: delay {R['delayMs']:g} ms, lag {R['lagMs']:g} ms (best fit)")
    a("")
    a("FOR THE FIRMWARE (roll_params.h)")
    a(f"  {'':34s} {'fit':>12s} {'eq. error':>12s}")
    ee = R["ee"]
    for name, v, vee in (("RATE_PER_DEG_PER_MPS", K, ee["bDelta"] / ee["bP"]),
                         ("TRIM_DEG", trim, -ee["b0"] / ee["bDelta"]),
                         ("B_DELTA  (deg/s²)/(deg·Pa)", bD, ee["bDelta"]),
                         ("B_P      m²/kg", bP, ee["bP"]),
                         ("B_0      (deg/s²)/Pa", b0, ee["b0"])):
        a(f"  {name:34s} {fmt(v):>12s} {fmt(vee):>12s}")
    a(f"  model explains {100 * R['r2Rate']:.1f}% of the roll rate, {100 * R['r2Accel']:.1f}% of the roll acceleration")
    a("")
    a("EQUATIONS (deg, deg/s, m/s, Pa; tab = tab_deg, the same on all four tabs)")
    a(f"  roll acceleration   p' = {fmt(bD)}·qbar·tab − {fmt(bP)}·(qbar/V)·p + {fmt(b0)}·qbar")
    a(f"  steady roll rate    p_ss(V, tab) = {fmt(K)} · V · (tab − {fmt(trim)})")
    a(f"  time constant       tau = V / ({fmt(bP)}·qbar)  ≈ {fmt(2 / (bP * R['rho']))} / V  s  (air {R['rho']:.3f} kg/m³)")
    a(f"  step response       p(t) = p_ss + (p0 − p_ss)·exp(−(t − {R['delayMs'] / 1000:g} s)/tau)")
    a(f"  tab for a rate      tab = p_wanted / ({fmt(K)} · V) + {fmt(trim)}")
    a(f"  positive tab_deg gives {'positive' if bD > 0 else 'negative'} roll_rate_dps")
    a("")
    a("PARAMETER FITS FROM THE TEST POINTS (each should agree with the model above)")
    if "L_delta" in pf:
        f, ff = pf["L_delta"], pf["L_delta_free"]
        a(f"  tab effectiveness   L_delta = {fmt(f['slope'])}·qbar   (R² {fmt(f['r2'], 3)}, n {f['n']}; "
          f"model B_DELTA {fmt(bD)})")
        a(f"                      free line: {fmt(ff['slope'])}·qbar {ff['intercept']:+.3g}  (should pass near 0)")
        f = pf["damping"]
        a(f"  roll damping        −L_p = {fmt(f['slope'])}·qbar/V   (R² {fmt(f['r2'], 3)}; model B_P {fmt(bP)})")
        f = pf["L_0"]
        a(f"  built-in roll       L_0 = {fmt(f['slope'])}·qbar   (model B_0 {fmt(b0)})")
        f = pf["inv_tau"]
        if np.isfinite(f["slope"]):
            a(f"  time constant       tau = 1/({fmt(f['slope'])}·V)   (model 1/({fmt(bP * R['rho'] / 2)}·V))")
    else:
        a(f"  (no {R['grouping']} had enough tab movement for a local fit)")
    if "rate_vs_tab" in pf:
        f = pf["rate_vs_tab"]
        trim_s = -f["intercept"] / f["slope"] if f["slope"] else float("nan")
        a(f"  steady rate / V     p_ss/V = {fmt(f['slope'])}·tab {f['intercept']:+.3g}  → K {fmt(f['slope'])}, "
          f"trim {fmt(trim_s)} deg  (R² {fmt(f['r2'], 3)}, {f['n']} steps)")
        f = pf["K_vs_speed"]
        a(f"  K vs speed          K = {fmt(pf['K_median'])} (median); trend {f['slope']:+.3g} ± {fmt(f['slope_se'], 2)} per m/s "
          f"({k_trend_verdict(f)})")
    else:
        a("  (no tab step was held long enough to reach a steady roll rate)")
    a("")
    a("WHAT THAT MEANS")
    for V in (80, 50, 30):
        a(f"  at {V} m/s: 1° of tab → {abs(K) * V:.0f} deg/s;  tau {V / (bP * 0.5 * R['rho'] * V * V) * 1000:.0f} ms;  "
          f"180 deg/s needs {180 / (abs(K) * V):.2f}° of tab")
    warn = []
    if R["r2Rate"] < 0.8:
        warn.append(f"the model explains only {100 * R['r2Rate']:.0f}% of the roll rate")
    if len(R["doublets"]) < 2:
        warn.append(f"only {len(R['doublets'])} {R['grouping']}(s)")
    if warn:
        a("")
        a("WARNING: weak fit (" + "; ".join(warn) + "). Check the plots before flying the controller.")
    return "\n".join(L)


def k_trend_verdict(f):
    """Is the steady-rate constant the same at every speed (what the 1/V schedule assumes)?"""
    if f["n"] < 5 or not np.isfinite(f["slope_se"]):
        return f"too few steps ({f['n']}) to judge a trend"
    if abs(f["slope"]) < 3 * f["slope_se"]:
        return "flat: one K fits every speed"
    return "NOT flat: K changes with speed, the 1/V schedule is only approximate"


def _cfloat(x):
    s = f"{x:.6g}"
    if not any(ch in s for ch in ".eEn"):
        s += ".0"
    return s + "f"


def roll_params_header(R, source):
    now = datetime.datetime.now().strftime("%Y-%m-%d %H:%M")
    return f"""/**
 * roll_params.h - The rocket's measured roll response, used by the roll test and the roll controller.
 *
 * WRITTEN BY the CSV Viewer's roll / fin-tab fit (Tools > Roll / tab fit; same method as
 * AFS_Matlab/FinTabSim/afs_fit_roll_test.m). Rebuild the firmware after updating it.
 *
 * Model (all four tabs at the same angle tab_deg; roll rate p in deg/s about the nose axis):
 *     roll_accel = B_DELTA*qbar*tab_deg - B_P*(qbar/V)*p + B_0*qbar        [deg/s^2]
 * so at a held tab angle the roll rate settles at
 *     p = RATE_PER_DEG_PER_MPS * V * (tab_deg - TRIM_DEG)
 */
#pragma once

// true: fitted from a flight log (the tab direction is known from the sign of B_DELTA)
constexpr bool        ROLL_FIT_MEASURED = true;
constexpr const char* ROLL_FIT_SOURCE   = "{source}, fitted {now}";

constexpr float ROLL_FIT_B_DELTA  = {_cfloat(R['bDelta'])};   // (deg/s^2) per (deg of tab * Pa)
constexpr float ROLL_FIT_B_P      = {_cfloat(R['bP'])};   // m^2/kg, roll damping: (1/s) per (Pa / (m/s))
constexpr float ROLL_FIT_B_0      = {_cfloat(R['b0'])};   // (deg/s^2) per Pa, built-in roll (fin cant)

// Derived (what the controller and the roll test use)
constexpr float ROLL_FIT_RATE_PER_DEG_PER_MPS = {_cfloat(R['K'])};   // = B_DELTA/B_P: steady roll rate, (deg/s) per deg of tab per m/s
constexpr float ROLL_FIT_TRIM_DEG             = {_cfloat(R['trim'])};   // = -B_0/B_DELTA: tab angle that cancels the built-in roll

// Fit quality (informational)
constexpr float ROLL_FIT_SERVO_DELAY_MS = {_cfloat(R['delayMs'])};   // best-fit delay from commanded to effective tab angle (+ {R['lagMs']:g} ms lag)
constexpr float ROLL_FIT_R2             = {_cfloat(R['r2Rate'])};   // share of the roll rate the model explains
constexpr int   ROLL_FIT_DOUBLETS       = {len(R['doublets'])};      // doublets used
"""


POINT_COLUMNS = ["kind", "group", "t_s", "speed_mps", "qbar_pa", "q_over_V", "tab_deg", "amp_deg", "L_delta", "L_p",
                 "L_0", "tau_s", "rate_dps", "rate_per_mps", "K", "tau_model_s", "duration_s"]


def csv_texts(R):
    """(parameters CSV, test points CSV) as text: the parameters with the per-parameter fits, and every
    doublet and steady step."""
    a = io.StringIO()
    w = csv.writer(a, lineterminator="\r\n")
    w.writerow(["parameter", "value", "unit", "meaning"])
    for name, v, unit, meaning in params_table(R):
        w.writerow([name, f"{v:.6g}" if isinstance(v, float) else v, unit, meaning])
    pf = R["param_fits"]
    for key, label in (("L_delta", "fit L_delta = a*qbar"), ("damping", "fit -L_p = a*qbar/V"),
                       ("L_0", "fit L_0 = a*qbar"), ("inv_tau", "fit 1/tau = a*V"),
                       ("rate_vs_tab", "fit p_ss/V = a*tab + b"), ("K_vs_speed", "fit K = a*V + b")):
        if key in pf:
            f = pf[key]
            w.writerow([label, f"{f['slope']:.6g}", f"b={f['intercept']:.6g}",
                        f"slope_se={f['slope_se']:.3g} r2={f['r2']:.4g} n={f['n']}"])
    b = io.StringIO()
    w = csv.DictWriter(b, fieldnames=POINT_COLUMNS, extrasaction="ignore", lineterminator="\r\n")
    w.writeheader()
    for d in R["doublets"]:
        w.writerow({"kind": R["grouping"], **{k: (f"{v:.6g}" if isinstance(v, float) else v) for k, v in d.items()}})
    for st in R["steps"]:
        w.writerow({"kind": "steady step", **{k: (f"{v:.6g}" if isinstance(v, float) else v) for k, v in st.items()}})
    return a.getvalue(), b.getvalue()


def write_csv(R, path):
    """Parameters to path; test points (doublets and steady steps) to <path>_points.csv. Returns both paths."""
    params, points = csv_texts(R)
    base, ext = os.path.splitext(path)
    pts = f"{base}_points{ext or '.csv'}"
    for p, text in ((path, params), (pts, points)):
        with open(p, "w", newline="", encoding="utf-8-sig") as fh:   # BOM: Excel reads the units right
            fh.write(text)
    return path, pts


# ----------------------------------------------------------------------------------------------
# What the roll fit window shows (both front ends draw from these)
# ----------------------------------------------------------------------------------------------
RANGES = [("rolltest", "Roll-test rows (roll_test = 1)"), ("crop", "Crop range"),
          ("visible", "Visible range"), ("ab", "A–B range"), ("all", "Whole file")]

# (key, row, col, title, x label, y label, colspan) of the plot grid; "tab" shares the time axis of "rate"
ROLL_PLOTS = [
    ("rate", 0, 0, "Roll rate: measured vs fitted model", "t (s)", "roll rate (deg/s)", 3),
    ("tab", 1, 0, "Tab angle", "t (s)", "tab (deg)", 3),
    ("Ld", 2, 0, "Tab effectiveness", "qbar (Pa)", "L_δ ((deg/s²)/deg)", 1),
    ("Lp", 2, 1, "Roll damping", "qbar / V (Pa·s/m)", "−L_p (1/s)", 1),
    ("L0", 2, 2, "Built-in roll", "qbar (Pa)", "L_0 (deg/s²)", 1),
    ("map", 3, 0, "Roll rate per degree of tab vs speed", "speed (m/s)", "p_ss / (δ − trim) ((deg/s)/deg)", 1),
    ("pv", 3, 1, "Steady rate per m/s vs tab angle", "tab (deg)", "p_ss / V ((deg/s)/(m/s))", 1),
    ("tau", 3, 2, "Time constant vs speed", "speed (m/s)", "tau (s)", 1),
]
ROLL_PLOT_ROW_STRETCH = (3, 2, 4, 4)


def pick_dataset(datasets):
    """Id of the file with the most roll-test rows among those with a tab_deg column (None if none)."""
    best, best_rows = None, -1
    for ds in datasets.values():
        if "tab_deg" not in ds.df:
            continue
        rows = int(np.sum(ds.array("roll_test") == 1)) if "roll_test" in ds.df else 0
        if rows > best_rows:
            best, best_rows = ds.id, rows
    return best


def default_range(ds, cropped):
    """Roll-test rows when the file has them, else the crop / whole file."""
    has_test = "roll_test" in ds.df and np.any(ds.array("roll_test") == 1)
    return "rolltest" if has_test else ("crop" if cropped else "all")


def status_html(R, label):
    weak = R["r2Rate"] < 0.8 or len(R["doublets"]) < 2
    return (f"<b>{label}</b>: {R['nRows']} {R['what']}, {len(R['doublets'])} {R['grouping']}s, "
            f"{len(R['steps'])} steady steps · model explains <b>{100 * R['r2Rate']:.1f}%</b> of the roll rate"
            + (" · <span style='color:#e34948'>weak fit, check the plots</span>" if weak else ""))


def is_weak(R):
    return R["r2Rate"] < 0.8 or len(R["doublets"]) < 2


def plot_data(R):
    """Curves of every plot: {key: {"title": str or None (keep the default), "yrange": (lo, hi) or None,
    "items": [{"type": "line" | "points", "x", "y", "color": series index or "fg2", "width", "dash",
    "name", "finite": break the line at NaNs}]}}."""
    out = {k: dict(title=None, yrange=None, items=[]) for k, *_ in ROLL_PLOTS}

    def line(key, x, y, color, name=None, width=2.0, dash=False, finite=False):
        out[key]["items"].append(dict(type="line", x=np.asarray(x, float), y=np.asarray(y, float), color=color,
                                      width=width, dash=dash, name=name, finite=finite))

    def points(key, x, y, color, name):
        out[key]["items"].append(dict(type="points", x=np.asarray(x, float), y=np.asarray(y, float), color=color,
                                      width=0, dash=False, name=name, finite=False))

    # time histories (stretches joined with gaps)
    def joined(k):
        return np.concatenate([np.r_[g[k], np.nan] for g in R["G"]])
    t = np.concatenate([np.r_[g["t"], g["t"][-1]] for g in R["G"]])
    line("rate", t, joined("p"), "fg2", "measured", width=1, finite=True)
    line("rate", t, np.concatenate([np.r_[s, np.nan] for s in R["pSim"]]), 0, f"model (R² {R['r2Rate']:.3f})",
         finite=True)
    line("tab", t, joined("tab"), 1, "commanded", width=1.5, finite=True)
    line("tab", t, np.concatenate([np.r_[d, np.nan] for d in R["dEff"]]), 1,
         f"effective (+{R['delayMs']:g} ms, lag {R['lagMs']:g} ms)", width=1, dash=True, finite=True)
    out["rate"]["title"] = (f"Roll rate: measured vs model   p' = {fmt(R['bDelta'])}·q·δ − {fmt(R['bP'])}·(q/V)·p + "
                            f"{fmt(R['b0'])}·q")

    D, St, pf = R["doublets"], R["steps"], R["param_fits"]

    def arr(lst, k):
        return np.array([d[k] for d in lst], float)

    grp = R["grouping"]
    if D:
        q, qv, V = arr(D, "qbar_pa"), arr(D, "q_over_V"), arr(D, "speed_mps")
        qq = np.linspace(0, q.max() * 1.1, 20)
        points("Ld", q, arr(D, "L_delta"), 0, f"per {grp}")
        f = pf["L_delta"]
        line("Ld", qq, f["slope"] * qq, 0, f"points: {fmt(f['slope'])}·q (R² {fmt(f['r2'], 3)})")
        line("Ld", qq, R["bDelta"] * qq, "fg2", f"model B_δ {fmt(R['bDelta'])}", dash=True)
        out["Ld"]["title"] = f"Tab effect.  L_δ = {fmt(f['slope'])}·qbar"
        xx = np.linspace(0, qv.max() * 1.1, 20)
        points("Lp", qv, -arr(D, "L_p"), 2, f"per {grp}")
        f = pf["damping"]
        line("Lp", xx, f["slope"] * xx, 2, f"points: {fmt(f['slope'])}·q/V")
        line("Lp", xx, R["bP"] * xx, "fg2", f"model B_p {fmt(R['bP'])}", dash=True)
        out["Lp"]["title"] = f"Damping  −L_p = {fmt(f['slope'])}·qbar/V"
        points("L0", q, arr(D, "L_0"), 3, f"per {grp}")
        f = pf["L_0"]
        line("L0", qq, f["slope"] * qq, 3, f"points: {fmt(f['slope'])}·q")
        line("L0", qq, R["b0"] * qq, "fg2", f"model B_0 {fmt(R['b0'])}", dash=True)
        out["L0"]["title"] = f"Built-in roll  L_0 = {fmt(f['slope'])}·qbar"
        tau = arr(D, "tau_s")
        ok = np.isfinite(tau) & (tau > 0)
        points("tau", V[ok], tau[ok], 6, f"per {grp}")
        vv = np.linspace(max(1.0, R["V"][0] * 0.8), R["V"][1] * 1.1, 60)
        model = 2 / (R["bP"] * R["rho"] * vv)
        line("tau", vv, model, 6, f"model {fmt(2 / (R['bP'] * R['rho']))}/V")
        out["tau"]["title"] = f"Time constant  tau ≈ {fmt(2 / (R['bP'] * R['rho']))}/V  s"
        out["tau"]["yrange"] = (0.0, float(np.nanmax(np.r_[tau[ok], model[vv > R['V'][0]]])) * 1.15)

    # speed dependence: roll rate per degree of tab (from trim) should be K*V, one line for every angle
    vv = np.linspace(0, R["V"][1] * 1.15, 40)
    K, trim = R["K"], R["trim"]
    line("map", vv, K * vv, 5, f"model {fmt(K)}·V")
    out["map"]["title"] = f"Rate per deg of tab   p_ss/(δ − trim) = {fmt(K)}·V"
    if St:
        tabs = arr(St, "tab_deg")
        points("map", arr(St, "speed_mps"), arr(St, "rate_dps") / (tabs - trim), 5, "measured steps")
        points("pv", tabs, arr(St, "rate_per_mps"), 4, "measured steps")
        xs = np.linspace(min(tabs.min(), 0) * 1.2 - 0.5, max(tabs.max(), 0) * 1.2 + 0.5, 20)
        f = pf["rate_vs_tab"]
        line("pv", xs, f["slope"] * xs + f["intercept"], 4, f"points: {fmt(f['slope'])}·δ {f['intercept']:+.3g}")
        line("pv", xs, K * xs - K * trim, "fg2", f"model K {fmt(K)}, trim {fmt(trim)}", dash=True)
        out["pv"]["title"] = f"Angle  p_ss/V = {fmt(f['slope'])}·δ {f['intercept']:+.3g}"
    else:
        out["pv"]["title"] = "Angle: no tab step was held long enough"
    return out


def calculator(R, V, d, want, rho):
    """HTML answer of the calculator: steady rate and time constant at speed V for tab d, and the tab for a
    wanted rate."""
    K, trim, bP = R["K"], R["trim"], R["bP"]
    q = 0.5 * rho * V * V
    pss = K * V * (d - trim)
    tau = V / (bP * q)
    need = want / (K * V) + trim
    lag = (R["delayMs"] + R["lagMs"]) / 1000
    out = V < R["V"][0] or V > R["V"][1]
    return (f"<p>At <b>{V:g} m/s</b> (qbar {q:.0f} Pa):</p>"
            f"<p>Tab <b>{d:g}°</b> held → steady roll rate <b>{pss:+.0f} deg/s</b><br>"
            f"&nbsp;&nbsp;reached with time constant tau = <b>{tau * 1000:.0f} ms</b> after ~{lag * 1000:.0f} ms of servo "
            f"delay/lag: 63% at {(lag + tau) * 1000:.0f} ms, 95% at {(lag + 3 * tau) * 1000:.0f} ms</p>"
            f"<p>For <b>{want:+g} deg/s</b> you need a tab of <b>{need:+.2f}°</b></p>"
            f"<p>Roll rate per degree of tab here: <b>{abs(K) * V:.0f} deg/s per °</b></p>"
            + (f"<p style='color:#e34948'>{V:g} m/s is outside the tested {R['V'][0]:.0f}–{R['V'][1]:.0f} m/s: "
               "this is an extrapolation.</p>" if out else "")
            + "<p style='color:gray'>p_ss = K·V·(δ − trim), tau = V/(B_p·qbar), δ = p/(K·V) + trim</p>")
