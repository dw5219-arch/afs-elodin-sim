"""AFS rocket: mass, motor, aerodynamics and launch site.

The airframe comes from the team's OpenRocket file (AFSElec AFS_Matlab/FinTabSim/AFS_rocket.ork),
the launch site from the team's Flight 2 calibration (FLIGHT2_CAL in afs_params.m). Thrust and drag
are fitted to Flight 2's own log by fit_flight2.py (data/): the as-flown thrust curve (219 N s,
253 N average; a 229H255 is rated 229 N s, 255 N) and CD 1.30 from the coast, about OpenRocket's
value for the 20 mm servo fins. The team's calibration (OpenRocket's curve scaled down, CD 0.73)
is kept as load_motor("ork") / CD_TEAM_CAL for comparison.
"""

from __future__ import annotations

import json
import os
import xml.etree.ElementTree as ET
import zipfile
from dataclasses import dataclass
from pathlib import Path

import numpy as np

G0 = 9.80665  # m/s^2

DATA = Path(__file__).resolve().parent.parent / "data"

# FLIGHT2_CAL (afs_params.m)
THRUST_SCALE = 0.9540  # x OpenRocket's thrust
TIME_SCALE = 0.6424  # x OpenRocket's burn time
SITE_ALT_M = 198.2  # pad pressure altitude (989.66 mbar)
SITE_DT_K = 17.39  # air temperature above ISA (31.1 C at the pad)

# Airframe
DIAMETER_M = 0.08255
REF_AREA_M2 = np.pi * (DIAMETER_M / 2) ** 2
CD = json.loads((DATA / "flight2_drag.json").read_text())[
    "cd"
]  # 1.30, from Flight 2's coast
CD_TEAM_CAL = (
    0.73  # 0.56 x OpenRocket's (FLIGHT2_CAL dragScale): too low; it offset weak thrust
)
STABILITY_MARGIN_M = 1.76 * DIAMETER_M  # CP - CG from OpenRocket, about 1.76 calibers
CN_ALPHA = 10.0  # normal-force slope [1/rad], rough value for 4 fins + ogive nose

# Inertia about the board's axes (+y = nose). Roll from afs_params.m, pitch/yaw from OpenRocket.
I_ROLL = 1.5e-3  # kg m^2
I_TRANSVERSE = 0.20  # kg m^2

# Recovery: one 0.91 m parachute, deployed 9 s after launch (the .ork's setting; Flight 2's opening
# shock was at 8.99 s). Drag area fitted to Flight 2's 7.4 m/s descent (OpenRocket's 0.51 gave 8.6).
CHUTE_CDA_M2 = 0.68
CHUTE_DELAY_S = 9.0


def afselec_root() -> Path:
    """The AFSElec repo: $AFSELEC, else the afselec/ submodule, else ~/AFSElec."""
    if "AFSELEC" in os.environ:
        return Path(os.environ["AFSELEC"])
    sub = Path(__file__).resolve().parent.parent / "afselec"
    return sub if (sub / "Code").is_dir() else Path.home() / "AFSElec"


@dataclass(frozen=True)
class Motor:
    """Thrust and mass vs. time since ignition (calibrated)."""

    t: np.ndarray  # s
    thrust: np.ndarray  # N
    mass: np.ndarray  # kg, whole rocket

    @property
    def burn_time(self) -> float:
        return float(self.t[-1])

    @property
    def impulse(self) -> float:
        return float(np.trapezoid(self.thrust, self.t))


def load_motor(source: str = "flight2") -> Motor:
    """Thrust and mass vs. time since ignition.

    "flight2": the as-flown curve backed out of Flight 2's accelerometer (data/flight2_thrust.csv).
    "ork":     OpenRocket's stored curve, scaled by the team's FLIGHT2_CAL (use with CD_TEAM_CAL).
    """
    if source == "flight2":
        d = np.loadtxt(DATA / "flight2_thrust.csv", delimiter=",", skiprows=1)
        return Motor(t=d[:, 0], thrust=d[:, 1], mass=d[:, 2])
    if source != "ork":
        raise ValueError(f"unknown motor source {source!r}")
    ork = afselec_root() / "AFS_Matlab/FinTabSim/AFS_rocket.ork"
    with zipfile.ZipFile(ork) as z:
        root = ET.fromstring(z.read("rocket.ork"))
    branch = root.find(".//simulation/flightdata/databranch")
    if branch is None:
        raise ValueError(f"{ork}: no stored simulation data")
    names = branch.attrib["types"].split(",")
    data = np.array(
        [[float(v) for v in dp.text.split(",")] for dp in branch.iter("datapoint")]
    )
    col = {n: i for i, n in enumerate(names)}
    t, thrust, mass = data[:, col["Time"]], data[:, col["Thrust"]], data[:, col["Mass"]]

    burning = np.nonzero(thrust > 0)[0]
    end = burning[-1] + 1  # first sample at zero thrust
    t, thrust, mass = t[: end + 1], thrust[: end + 1], mass[: end + 1]
    return Motor(t=t * TIME_SCALE, thrust=thrust * THRUST_SCALE, mass=mass)


LAPSE_K_PER_M = 0.0065
_EXP = G0 / (287.05 * LAPSE_K_PER_M)  # 5.2559
SITE_P_MBAR = 1013.25 * (1 - LAPSE_K_PER_M * SITE_ALT_M / 288.15) ** _EXP  # 989.66
SITE_T_K = 288.15 - LAPSE_K_PER_M * SITE_ALT_M + SITE_DT_K  # 304.2 K = 31.1 C


def isa(h_m):
    """Pressure [mbar] and density [kg/m^3] at height h_m above sea level, in the day's air:
    the pad's pressure and temperature with the standard lapse rate above it (so pressure falls
    with height as slowly as warm air makes it). Works on numpy and jax arrays."""
    t_k = SITE_T_K - LAPSE_K_PER_M * (h_m - SITE_ALT_M)
    p_mbar = SITE_P_MBAR * (t_k / SITE_T_K) ** _EXP
    return p_mbar, p_mbar * 100.0 / (287.05 * t_k)
