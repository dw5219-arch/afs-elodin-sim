"""Run scenarios through Elodin, then through the flight software, and report what it detected.

    uv run python -m afs_sim.run flight1 flight2                 # both firmware builds
    uv run python -m afs_sim.run flight1 --firmware 4af4ae6      # one build

Writes out/<scenario>.csv (sensor log), out/<scenario>_truth.csv and
out/<scenario>_<firmware>.csv (navsim's output, same columns as the board's nav log).
"""

from __future__ import annotations

import argparse
import re
import subprocess
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from . import export
from .scenario import PRESETS, Scenario
from .world import run as run_world

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "out"
FIRMWARE = ("4af4ae6", "master")  # the build that flew Flight 1, current
EXPECTED = ["POWERED_ASCENT", "CRUISING", "DESCENT", "LANDED"]

_EVENT = re.compile(
    r"^\s*([\d.]+) s\s+STATE -> (\w+) \(alt ([-\d.]+) m, vs ([-\d.]+) m/s"
)


@dataclass
class Detection:
    firmware: str
    states: list[tuple[float, str, float, float]]  # (t, state, alt, vertical speed)

    @property
    def sequence(self) -> list[str]:
        return [s for _, s, _, _ in self.states]

    @property
    def ok(self) -> bool:
        return self.sequence == EXPECTED

    def at(self, state: str):
        return next((x for x in self.states if x[1] == state), None)


def navsim(firmware: str) -> Path:
    exe = ROOT / "build" / f"navsim-{firmware}" / "navsim"
    if not exe.exists():
        subprocess.run([ROOT / "scripts" / "build_navsim.sh", firmware], check=True)
    return exe


def detect(firmware: str, sensor_csv: Path) -> Detection:
    out_csv = sensor_csv.with_name(f"{sensor_csv.stem}_{firmware}.csv")
    res = subprocess.run(
        [navsim(firmware), sensor_csv, out_csv],
        capture_output=True,
        text=True,
        check=True,
    )
    sim_part = res.stdout.split("Simulation:")[-1]
    states = []
    for line in sim_part.splitlines():
        m = _EVENT.match(line)
        if m:
            states.append((float(m[1]), m[2], float(m[3]), float(m[4])))
    return Detection(firmware, states)


@dataclass
class Truth:
    apogee_m: float
    apogee_t: float  # s since power-up
    peak_speed: float


def simulate(s: Scenario, out: Path = OUT, verbose: bool = True) -> tuple[Path, Truth]:
    t0 = time.time()
    hist = run_world(s)
    csv = out / f"{s.name}.csv"
    export.nav_csv(hist, csv, s.t_ignition)
    tr = export.truth(hist)
    if verbose:
        tr.write_csv(out / f"{s.name}_truth.csv", float_precision=4)
    alt = tr["alt_m"].to_numpy()
    i = int(np.argmax(alt))
    truth = Truth(float(alt[i]), float(tr["t_s"][i]), float(tr["speed_mps"].max()))
    if verbose:
        print(
            f"{s.name}: simulated {s.t_end:.0f} s in {time.time() - t0:.1f} s. Truth: ignition "
            f"{s.t_ignition:.2f} s, apogee {truth.apogee_m:.0f} m at {truth.apogee_t:.2f} s, "
            f"peak speed {truth.peak_speed:.0f} m/s"
        )
    return csv, truth


def report(s: Scenario, d: Detection) -> None:
    launch, apogee = d.at("POWERED_ASCENT"), d.at("DESCENT")
    verdict = "OK  " if d.ok else "FAIL"
    parts = [f"  {verdict} {d.firmware:8s} " + " -> ".join(d.sequence)]
    if launch:
        parts.append(
            f"launch +{launch[0] - s.t_ignition:.3f} s, vs {launch[3]:.1f} m/s"
        )
    if apogee:
        parts.append(
            f"descent at {apogee[0] - s.t_ignition:.2f} s (alt {apogee[2]:.0f} m)"
        )
    print(" | ".join(parts))


def main() -> None:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("scenarios", nargs="+", choices=sorted(PRESETS))
    ap.add_argument("--firmware", nargs="+", default=list(FIRMWARE))
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()

    for name in args.scenarios:
        s = PRESETS[name]().with_(seed=args.seed)
        csv, _ = simulate(s)
        for fw in args.firmware:
            report(s, detect(fw, csv))


if __name__ == "__main__":
    main()
