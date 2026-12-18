"""Elodin history -> a nav-log CSV that the flight software's replay simulator (navsim) reads.

Like the board's log, each row holds the IMU averaged since the previous row, plus the latest
barometer and KX134 readings. Only t_us, the gyro, the accelerometer and pressure_mbar are
required by navsim. alt_m / speed_mps / mach are filled from the truth: navsim reads mach and
speed_mps to recover the pad temperature the board used, and they make the comparison easy.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import polars as pl

from . import vehicle as V
from .world import SIM_HZ

ROW_HZ = 200.0


def _arr(df: pl.DataFrame, col: str) -> np.ndarray:
    return np.asarray(df[col].to_list(), dtype=float)


def truth(df: pl.DataFrame) -> pl.DataFrame:
    """Per-tick truth: time, altitude, vertical speed, speed, phase."""
    pos, vel = _arr(df, "afs.world_pos"), _arr(df, "afs.world_vel")
    return pl.DataFrame(
        {
            "t_s": _arr(df, "afs.sim_time"),
            "alt_m": pos[:, 6],
            "vz_mps": vel[:, 5],
            "speed_mps": np.linalg.norm(vel[:, 3:6], axis=1),
            "phase": _arr(df, "afs.phase"),
        }
    )


def nav_csv(df: pl.DataFrame, path: Path, t_ignition: float) -> pl.DataFrame:
    t = _arr(df, "afs.sim_time")
    gyro, accel = _arr(df, "afs.gyro"), _arr(df, "afs.accel")
    pres, high_g = _arr(df, "afs.pressure"), _arr(df, "afs.high_g")
    tr = truth(df)

    k = int(round(SIM_HZ / ROW_HZ))
    n = (len(t) - 1) // k  # skip tick 0 (sensors not computed yet)
    sl = slice(1, 1 + n * k)

    def avg(a):
        return a[sl].reshape(n, k, *a.shape[1:]).mean(axis=1)

    def last(a):
        return a[sl].reshape(n, k, *a.shape[1:])[:, -1]

    g, a = avg(gyro), avg(accel)
    alt, spd = last(tr["alt_m"].to_numpy()), last(tr["speed_mps"].to_numpy())
    t_k = V.SITE_T_K - V.LAPSE_K_PER_M * alt
    out = pl.DataFrame(
        {
            "t_us": np.round(last(t) * 1e6).astype(np.int64),
            "p_dps": g[:, 0],
            "q_dps": g[:, 1],
            "r_dps": g[:, 2],
            "ax_mps2": a[:, 0],
            "ay_mps2": a[:, 1],
            "az_mps2": a[:, 2],
            "pressure_mbar": last(pres),
            "high_g_accel_g": last(high_g),
            "alt_m": alt,
            "speed_mps": spd,
            "mach": spd / np.sqrt(1.4 * 287.05 * t_k),
        }
    )
    path.parent.mkdir(parents=True, exist_ok=True)
    out.write_csv(path, float_precision=5)
    return out
