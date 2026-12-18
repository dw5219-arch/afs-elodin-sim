# AFS Elodin sim

An Elodin simulation of the AFS rocket from board power-up to landing. Its synthetic IMU and
barometer data runs through the AFS flight software (the real NavEKF, pad hold and flight state
machine), to test whether launch → ascent → apogee → descent → landed are detected in order.

Flight 1 (Nov 14, 2026) waited about 625 s on the pad. The rocket was twisted about its long axis at
the end of the board's 5 s power-up alignment, so the flown firmware learned a −15.5 °/s roll-gyro
bias. Pad hold judged stillness with that wrong bias, so it never fired and never corrected it. The tilt
and velocity estimates ran away, and the board detected DESCENT 0.3 s after launch. The fix is in
AFSElec `a4a4148`.

## Quick start

```bash
git clone --recursive git@github.com:dw5219-arch/afs-elodin-sim.git   # --recursive: also the team's AFSElec
cd afs-elodin-sim
uv sync                                          # Python 3.13 + Elodin SDK into .venv
uv run python -m afs_sim.run flight1 flight2     # simulate, then run both firmware builds
```

```
flight1: simulated 703 s in 16.5 s. Truth: ignition 628.30 s, apogee 273 m at 635.55 s, peak speed 85 m/s
  FAIL 4af4ae6  POWERED_ASCENT -> DESCENT | launch +0.046 s, vs -51.0 m/s | descent at 0.35 s (alt -93676 m)
  OK   master   POWERED_ASCENT -> CRUISING -> DESCENT -> LANDED | launch +0.046 s, vs 5.8 m/s | descent at 7.58 s (alt 272 m)
flight2: simulated 553 s in 12.8 s. Truth: ignition 478.00 s, apogee 274 m at 485.27 s, peak speed 85 m/s
  OK   4af4ae6  POWERED_ASCENT -> CRUISING -> DESCENT -> LANDED | launch +0.046 s, vs 5.9 m/s | descent at 7.57 s (alt 274 m)
  OK   master   POWERED_ASCENT -> CRUISING -> DESCENT -> LANDED | launch +0.046 s, vs 5.9 m/s | descent at 7.55 s (alt 274 m)
```

Outputs in `out/` (git-ignored):

| File | What |
|---|---|
| `<scenario>.csv` | Synthetic sensor log in the board's nav-log format (200 Hz rows) |
| `<scenario>_truth.csv` | True altitude, vertical speed, speed and phase at 1 kHz |
| `<scenario>_<firmware>.csv` | navsim's output: everything the firmware estimated and decided. Opens in AFSElec's CSV Viewer |

## How it works

```
afs_sim/scenario.py   pad scenario: handling script (Wobble, Twist, LayDown, Bump), rail, shake,
                      sensor errors. Presets flight1 / flight2 are rebuilt from the flight logs
afs_sim/vehicle.py    mass, motor, drag, atmosphere: the team's .ork + their Flight 2 calibration
afs_sim/world.py      Elodin world (1 kHz, RK4 6DOF): held / rail / flight / parachute / ground,
                      and the ICM45686 + MS5611 + KX134 readings in the board's axes
afs_sim/export.py     Elodin history -> nav-log CSV for navsim
afs_sim/run.py        runs it all and reports the detected states
scripts/build_navsim.sh <commit>   builds navsim from any AFSElec commit (git archive, read-only)
```

The firmware, the `.ork` and the flight logs come from the team's repo, rice-eclipse/AFSElec, included
as the `afselec/` submodule (pinned to `01ef78a`; update it with `git -C afselec pull` and commit the new
pin). Set `AFSELEC` to use another checkout. If the submodule is missing, `~/AFSElec` is used. Its replay simulator, navsim, compiles
the firmware's own NavEKF, flight state machine and nav loop for the host. `4af4ae6` is the build that
flew Flight 1; `master` is current.

### Where the numbers come from

| | Value | Source |
|---|---|---|
| Motor | 219 N·s over 0.86 s, 254 N average | Backed out of Flight 2's accelerometer: thrust = mass × accel + drag (`fit_flight2.py`, `data/flight2_thrust.csv`). A 229H255 is rated 229 N·s, 255 N average |
| Drag | CD 1.30 | Flight 2's coast: CD = −mass × accel / (q·A), 80 → 25 m/s (`data/flight2_drag.json`). OpenRocket gives ~1.3 for the 20 mm servo fins |
| Parachute | 0.68 m² drag area, opens 9 s after launch | Fitted to Flight 2's 7.4 m/s descent; opening shock at 8.99 s |
| Site | 989.66 mbar, 31.1 °C | FLIGHT2_CAL |
| Gyro bias | 0.52, 0.15, −0.15 °/s | Flight 1 and 2 pads (raw = logged + bg_*); within 0.05 °/s on both days |
| Accel scale | −0.47 % | \|accel\| read 9.761 m/s² standing still on both pads |
| Baro noise | 0.11 mbar per sample | Flight 1 and 2 pads |
| Rail shake | 0.012° / 0.12 mm (Flight 1), 0.03° / 0.3 mm (Flight 2) | Tuned to the 10 Hz pad-row jitter: Flight 1 0.08–0.16 °/s, Flight 2 0.2–0.34 °/s |
| Sensor noise | 3.8 mdps/√Hz, 70 µg/√Hz | Approximate ICM-45686 datasheet values. Far below the rail shake, so they matter little |
| Flight 1 handling | twists at 3–5 s (−23 °/s), 7–9 s, 14–16 s; laid flat 16–42 s; knocks until ~290 s | Flight 1's raw gyro and accelerometer |

Checks against reality: apogee 273–274 m (Flight 2 flew 272 m). Old firmware on synthetic Flight 1
learns a −14.5 °/s roll bias (−15.5 on the real log) and detects DESCENT 0.35 s after launch (0.31 s on
the real board).

The team's FLIGHT2_CAL (OpenRocket's curve scaled to 194 N·s, CD cut to 0.73) also hits apogee, but by
pairing too little thrust with too little drag. Flight 2's coast says CD is ~1.3, so the 20 mm fins are
real, not a typo. The old pair is still available as `load_motor("ork")` / `CD_TEAM_CAL`.

### Known differences

- On synthetic Flight 1 the old firmware's tilt estimate settles around 10°, against 42° on the real
  log. Its velocity therefore runs away more slowly (−50 m/s at launch, against −1340 m/s), but the
  failure mode and the timing match.
- No IMU lever arm, no wind in flight, a simple weathercocking model, a parachute at launch + 9 s, and no
  tab or roll control. These are all fine for the state machine, but not for studying roll control
  (use the team's FinTabSim for that).
- The flight software only sees data through files (open loop). That's fine for the pad, where the
  estimator doesn't change what the rocket does.

## Monte Carlo

```bash
uv run python -m afs_sim.montecarlo -n 200                  # ~10 min on 6 workers
uv run python -m afs_sim.montecarlo -n 150 --start 50       # or in slices...
uv run python -m afs_sim.montecarlo --summarize results/mc_seed0_n200.csv   # ...and combine
```

Each run draws random pad handling: sway at power-up, twists about the long axis (0–18 s, ±35 °/s),
lay-downs and knocks. It also draws rail tilt (0–6°) and direction, shake (0.5–3× Flight 1's), sensor
biases and the wait before ignition (2–15 min). Run i always draws the same scenario for a given
`--seed`. A run passes if the firmware detects launch within 0.5 s after ignition (never before it),
then CRUISING, then DESCENT within 3 s of the true apogee. Results go to `out/mc/`, with the sensor
logs of failed runs beside them. The batch below is saved in `results/mc_seed0_n200.csv`.

200 runs (seed 0):

| Firmware | Failed | Launch detected | Apogee altitude error |
|---|---|---|---|
| `master` | **0/200** (95% CI 0–2%) | +0.046–0.051 s | ≤ 0.8 m |
| `4af4ae6` (Flight 1) | 12/200 (6%), all POWERED_ASCENT → DESCENT | +0.046–0.051 s | up to 18 m on runs that passed |

Every old-firmware failure had the rocket twisted about its long axis during the ~5.5 s power-up
alignment (12/75 such runs; 0/125 without). It depends on how far the rocket turned within the window:

| Net twist during alignment | Old firmware failed |
|---|---|
| < 10° | 0/13 |
| 10–20° | 0/21 |
| 20–40° | 5/17 |
| 40–80° | 7/21 |
| > 80° | 0/3 (too few to say) |

The current firmware judges stillness from the raw sensor readings, so it re-learns the bias on the
pad, and none of these break it. The practical rule still stands: don't handle the rocket for the
first ~10 s after power-up.

LANDED is reported but not scored. In this sim, the old firmware misses LANDED in 101/200 runs: after
touchdown its roll estimate is off, and the old build has no leveling after apogee. But it landed
fine on the real Flight 2 log, so the sim's touchdown (a stiff ground spring and a topple, against
about 3.5 g on Flight 2) is the likely culprit. It needs a validated landing model before it can be
judged. `master` detects LANDED in 200/200.

## Sim vs. Flight 2

```bash
uv run python -m afs_sim.overlay      # -> results/flight2_overlay.png
```

![Flight 2 vs sim](results/flight2_overlay.png)

Lined up on ignition (the start of the first logged row above 2 g). Measured: the board's raw
accelerometer and barometer altitude, plus the team's corrected replay for vertical speed (the
board's own velocity was corrupted by the magnetometer).

| | Flight 2 | Sim | Difference |
|---|---|---|---|
| Burn (until accel < 0) | 0.86 s | 0.86 s | 0% |
| Peak axial accel | 14.7 g | 14.6 g | −1% |
| Peak vertical speed | 81.4 m/s | 84.6 m/s | +4% |
| Apogee | 271.8 m at 7.24 s | 273.9 m at 7.27 s | +1% / 0% |
| Descent rate | 7.42 m/s | 7.41 m/s | fitted |
| Landing | 39.6 s | 42.8 s | +8% |

- **The burn matches by construction**: the thrust curve was backed out of this same accelerometer
  trace. The independent checks are what follows from it. Apogee comes out within 1% (2 m) and
  30 ms, and the coast tracks the real flight.
- **Peak speed is 4% above the team's replay.** The replay is an EKF estimate; the team's notes put the
  real peak at about 83 m/s.
- **The parachute** opens at 9 s in both. The real rocket falls faster for the first second or so
  while the parachute opens, so the sim lands 3 s late.
- **Before this fit** the sim used the team's calibration: a 17 g start spike that then fell off, where
  the real motor holds 12–14 g and rises mid-burn. Its burn ended about 0.1 s early, and peak speed
  was 5% low.

## Next

1. Wider ranges: harder knocks near ignition, longer waits, bigger rail tilt.
2. A landing model checked against Flight 2's touchdown.
3. Watch a run in the Elodin editor (needs the `elodin` CLI).
