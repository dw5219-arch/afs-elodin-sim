"""Fit drag and the as-flown thrust curve from Flight 2's log.

    uv run python -m afs_sim.fit_flight2      # -> data/flight2_drag.json, data/flight2_thrust.csv

The accelerometer along the nose measures (thrust - drag) / mass.
  1. Coast (motor out): accel = -drag / mass, so CD = -mass * accel / (qbar * A).
  2. Burn: thrust = mass * accel + drag, with drag from step 1.
Speed and altitude come from the team's corrected replay of Flight 2 (the board's own velocity was
corrupted by its magnetometer). Mass is OpenRocket's (2.318 kg at liftoff, 0.162 kg propellant),
burned in proportion to the impulse delivered.

Thrust and drag both scale with the assumed mass, so a wrong mass changes the newtons but not the
trajectory: the sim flies the same accelerations.
"""

from __future__ import annotations

import json

import numpy as np
import polars as pl

from . import vehicle as V
from .overlay import REAL, REPLAY, _ignition, _load
from .run import ROOT
from .scenario import flight1

DATA = ROOT / "data"
COAST = (1.0, 5.6)  # s after ignition: motor out, before apogee slows it below ~20 m/s


def main() -> None:
    root = V.afselec_root()
    real, rep = _load(root / REAL), _load(root / REPLAY)
    scale = 1 + flight1().accel_scale_err  # the board's accelerometer reads 0.47% low
    t = real["t_us"].to_numpy() * 1e-6
    a = (real["ay_mps2"] + real["ba_y_mps2"]).to_numpy() / scale
    t0 = _ignition(t, a)
    pt = rep["t_us"].to_numpy() * 1e-6
    p0 = _ignition(pt, (rep["ay_mps2"] + rep["ba_y_mps2"]).to_numpy())
    tt = t - t0
    spd = np.interp(tt, pt - p0, rep["speed_mps"].to_numpy())
    alt = np.interp(tt, pt - p0, rep["alt_m"].to_numpy())
    _, rho = V.isa(V.SITE_ALT_M + alt)
    qa = 0.5 * rho * spd**2 * V.REF_AREA_M2  # dynamic pressure x reference area

    m0, m_prop = 2.318, 0.162
    m_dry = m0 - m_prop

    # 1. Drag from the coast (least squares, weighted toward high speed where drag is large)
    c = (tt > COAST[0]) & (tt < COAST[1])
    cd = float(-np.sum(m_dry * a[c] * qa[c]) / np.sum(qa[c] ** 2))
    bins = {}
    for lo in range(20, 90, 10):
        k = c & (spd >= lo) & (spd < lo + 10)
        if k.sum() > 10:
            bins[f"{lo}-{lo + 10} m/s"] = round(
                float(np.median(-m_dry * a[k] / qa[k])), 3
            )
    print(f"Drag: CD = {cd:.3f} over the coast ({COAST[0]}-{COAST[1]} s, 80 -> 25 m/s)")
    for k, v in bins.items():
        print(f"  {k:10s} CD {v:.2f}")

    # 2. Thrust from the burn. tt is time since ignition (the start of the first thrusting row;
    # the row before it still reads 1 g). The board logs the IMU averaged per row, so each value
    # belongs to the middle of its row.
    i0 = int(np.argmax(tt > 0))  # first thrusting row (63 ms long on Flight 2)
    end = int(
        np.argmax((tt > 0.5) & (a < 0))
    )  # burnout: accel turns negative (drag only)
    idx = np.arange(i0, end + 1)
    mid = (tt[idx] + tt[idx - 1]) / 2
    mass = np.full(len(idx), m0)
    for _ in range(3):  # mass depends on the impulse delivered so far
        thrust = np.clip(mass * a[idx] + cd * qa[idx], 0, None)
        imp = np.concatenate(
            [[0], np.cumsum(np.diff(mid) * (thrust[1:] + thrust[:-1]) / 2)]
        )
        mass = m0 - m_prop * imp / imp[-1]
    t_out = np.concatenate([[0.0], mid, [tt[end]]])
    thrust_out = np.concatenate([[thrust[0]], thrust, [0.0]])
    mass_out = np.concatenate([[m0], mass, [m_dry]])
    total = float(np.trapezoid(thrust_out, t_out))

    DATA.mkdir(exist_ok=True)
    pl.DataFrame({"t_s": t_out, "thrust_n": thrust_out, "mass_kg": mass_out}).write_csv(
        DATA / "flight2_thrust.csv", float_precision=4
    )
    (DATA / "flight2_drag.json").write_text(
        json.dumps(
            {"cd": round(cd, 4), "coast_s": COAST, "cd_by_speed": bins}, indent=2
        )
        + "\n"
    )
    print(
        f"Thrust: {total:.0f} N s over {t_out[-1]:.2f} s, peak {thrust_out.max():.0f} N, "
        f"average {total / t_out[-1]:.0f} N (229H255 nominal: 229 N s, 255 N average)"
    )
    print(f"-> {DATA / 'flight2_thrust.csv'}, {DATA / 'flight2_drag.json'}")


if __name__ == "__main__":
    main()
