# FinTabSim: 6DOF flight of a fin-tab controlled rocket

A Simulink model (`AFS_FinTabSim.slx`) of a rocket whose roll is controlled by servo-driven
tabs on its four fins, with the flight computer's roll law. (A pitch/yaw hold is in the
controller too, switched off for now: `P.ctrl.py.enable`.)

## Quick start

```matlab
cd AFS_Matlab/FinTabSim
run_AFS_FinTabSim        % active vs. passive flight, summary table + plots
```

`build_AFS_FinTabSim` regenerates the `.slx` from scratch. Run it after you
change the block structure. Parameter changes only need `afs_params.m`.

## Model structure

| Block | What it does | Code |
|---|---|---|
| Roll Program | Roll-angle command vs. time (`P.ctrl.rollProg`) | lookup table |
| Sensors | Gyro rates + bias + noise, attitude quaternion, noisy dynamic pressure | blocks |
| Flight Computer | 100 Hz ZOH + control law. Roll: **the flight computer's own law** (`roll_control.cpp`, gains read from `config.h`): rate command from the gyro-integrated roll angle, roll-rate feedback, 1/V schedule from `roll_params.h`; all four tabs at the same angle. Pitch/yaw: **off** (`P.ctrl.py.enable = 0`, as the firmware); when on, a PID holding `P.ctrl.targetDir`, gain-scheduled by 1/q̄, mixed onto 4 tabs with `pinv(B0)` in the tab travel roll leaves free. Or (`P.ctrl.replay`) replays logged tab commands | `afs_controller.m` |
| Fin Tab Servos | Pure delay, then a first-order servo with slew and travel limits (vector of 4). Delay + lag = the servo delay measured by the roll test | blocks |
| Wind Model | Steady wind + filtered gusts | blocks |
| Rocket Plant | Thrust curve, variable mass/CG/inertia, ISA atmosphere, axial drag(Mach), body lift, per-fin aero, including the local flow from body rotation (gives roll/pitch damping), fin cant, and tab force. 6DOF quaternion EOM with a launch-rail constraint | `afs_aero.m`, `afs_eom.m`, `afs_mass_props.m`, `afs_atmosphere.m` |
| Apogee Stop | Ends the run at apogee | blocks |

Frames: inertial ENU at the pad; body x out the nose; fin *i* at roll angle
`P.geo.finAngle(i)`. A positive tab pushes its fin along `x_b × e_r`. With all four tabs
positive, the rocket rolls in the +x direction.

## Flight 2: the sim flies the real flight

`afs_params` starts from the OpenRocket design and then applies a **flight calibration** fitted to
Flight 2 (Dec 5) by `afs_calibrate_flight` (on the navsim replay `Flight Data/Flight 2/AFS Flight 2(Dec 5th)_sim.csv`,
whose speed and attitude are corrected). The constants are in `FLIGHT2_CAL` at the bottom of
`afs_params.m`; `afs_params([], [], [])` gives the uncalibrated OpenRocket vehicle.

| | Flight 2 | Sim | OpenRocket (uncalibrated) |
|---|---|---|---|
| Peak speed | 82 m/s at 0.76 s | 77 m/s at 0.73 s | 116 m/s at 1.1 s |
| Apogee | 272 m at 7.2 s | 270 m at 7.4 s | 415 m at 8.6 s |

What the calibration sets:

- **Motor:** thrust ×0.95 and burn time ×0.64 on OpenRocket's curve. That gives 194 N·s over 0.80 s. OpenRocket's curve has 316 N·s over 1.25 s, while a 229H255 is nominally 229 N·s; the fit trades thrust against mass, so a heavier real rocket would explain the gap.
- **Drag:** ×0.56, so CD ≈ 0.73 instead of OpenRocket's 1.3. This supports the suspicion that the `.ork`'s 20 mm-thick fins are a typo.
- **Launch site:** the pad's 989.7 mbar (→ 198 m ISA pressure altitude) and 31 °C air (the barometer at power-up).
- **Rail lean:** 2.6° toward 116°, as pad hold measured it.
- **Roll under thrust:** −0.0033 N·m. With the tabs centered the rocket rolled at about −30°/s during the burn (motor swirl or an asymmetry).

**Check against the log:** `afs_compare_flight` flies the Simulink model with Flight 2's logged tab
commands (the roll-test doublets) and overlays the log.

- Speed: 1.9 m/s RMS error. Barometric altitude: 3.6 m RMS error.
- Roll rate: the sim explains **97%** of the logged roll rate during the roll test, with peaks of 125 vs 124°/s, and reproduces the boost-phase roll.

The logged speed drops from 82 to 57 m/s in the second after burnout, then slows less than
gravity alone would allow. No drag model gives both, so the sim splits the difference there.
The two Flight 2 logs disagree on tilt (4° vs 18° at 3 s), so the wind isn't fitted (OpenRocket's 2 m/s).

## Vehicle: driven by the OpenRocket file

`afs_params.m` reads [AFS_rocket.ork](AFS_rocket.ork) through `afs_import_ork.m`. To
update the vehicle:

1. Edit the design in OpenRocket.
2. Run its simulation and save the file.
3. Copy the `.ork` over this one, or call `afs_params('path/to/file.ork')`.

The following come from the file:

- **From the design:** body diameter and length, nose shape and length, fin
  planform and position.
- **From the simulation conditions:** rail length and angle, wind speed,
  direction and turbulence.
- **From OpenRocket's stored flight data:** thrust curve, mass, CG and pitch
  inertia vs. time, and axial drag coefficient vs. Mach (power-on and power-off).

`afs_params.m` computes the normal-force slopes and CPs with Barrowman's equations
from the same geometry. For the current design they give CP = 0.887 m and CNα = 14.5/rad;
OpenRocket gives 0.886 m and about 14.6/rad.

**From the roll test** (the firmware's `Code/MainSoftware/Main/roll_params.h`, read by
`afs_read_roll_params.m` and converted by `afs_roll_fit_to_sim.m`), when `ROLL_FIT_MEASURED`:

- tab effectiveness `P.aero.tauTab` (and its sign)
- fin roll damping `P.aero.rollDampScale`, as a fraction of the strip theory in `afs_aero`
- built-in roll (fin cant) `P.aero.finCant`
- servo delay: `P.servo.delay` + `P.servo.tau` = `ROLL_FIT_SERVO_DELAY_MS`

After a new roll-test fit, just re-run: `afs_params` picks up the new header. Use
`afs_params([], '')` to ignore it and use the hand-set prior instead.

The roll test measures the response per unit roll inertia (B_δ, B_p and B₀ all scale with
1/Ixx), so Ixx itself can't come from it. `afs_params` keeps Ixx at a parts estimate and scales
the fin roll damping to match B_p. Putting all of it in Ixx instead (damping at strip theory)
would need Ixx ≈ 0.012 kg m². That is 3× more than this airframe could have even with all its
mass at the skin. Either way the roll dynamics are identical; only the tab's pitch/yaw force
depends on the choice (see below).

**Hand-set parameters** are at the bottom of `afs_params.m`:

- servo slew rate and travel limits
- sensor noise
- controller gains and roll program
- thrust misalignment
- roll inertia: OpenRocket stores it to only 3 decimals (it reads 0.002/0.001), so it is set from a parts estimate (~1.5e-3 kg m²)
- the roll values used when `roll_params.h` holds no measurement

**Validation against OpenRocket** (uncalibrated, `afs_params([], [], [])`): with the tabs locked the
model reaches **416 m at 8.60 s**; OpenRocket's own simulation reaches **415 m at 8.60 s**.

**Active control results** (Simulink model, calibrated to Flight 2, firmware roll law):

- The roll program (0 → 90° at 2.0 s → 0 at 3.5 s) moves at the 200°/s rate limit with about 10°
  overshoot, then holds 0. Roll error ~8° RMS against the slewed command. The tabs also cancel
  the boost-phase roll torque, which rolls the passive rocket −25°. Peak tab: 10° (the limit),
  only while braking at the end of each move; otherwise under ~2°.
- Pitch/yaw control is off. The measured tabs are weak: 0.027 of the fin's lift slope per radian
  (the old guess was 0.30). Against this rocket's static stability they can trim only about 0.5°
  of angle of attack. When the pitch/yaw hold was on it ran at its travel limit most of the flight,
  and cut the tilt at apogee only from 46° to 37°. Tilt at apogee is now 46° in both runs: near
  apogee the rocket is slow, and the 2.6° rail lean and the wind take over.
- With the tabs locked the rocket rolls only during the burn (the calibrated motor torque): the
  measured built-in roll from the fins is tiny (trim −0.006°).

The MATLAB copy of the roll law is checked against the firmware code itself below.

## Roll test → fit → roll control (flight computer)

The flight computer measures the roll response in flight (the roll test) and uses that measurement to hold roll at 0 (roll control). These scripts close that loop:

| Script | What it does |
|---|---|
| `afs_fit_roll_test('nav_NNN.csv')` | Fits the roll response from a roll-test flight log. Prints and plots the result and **writes the firmware's `roll_params.h`**. Rebuild the firmware afterwards. `afs_params` reads the same header, so the sims update too. |
| `afs_sim_roll_flight(mode)` | A 6DOF flight (the same `afs_aero`/`afs_eom` as the Simulink model, RK4 at 1 kHz) whose tabs are driven by **the firmware's own code**: `'test'` (roll test), `'control'` (roll control) or `'none'`. The servo path is modeled: 1 µs pulse steps, a 50 Hz frame, deadband, the measured delay, lag and slew. It flies `afs_params`, i.e. Flight 2's calibrated motor, drag and launch site (271 m apogee, as the real flight). With `opts.truth` you choose a "real" rocket that differs from `afs_params`, and `opts.csv` writes a board-style log. |
| `afs_roll_pipeline_check()` | Runs everything end to end: a roll-test flight, the fit (into a temp file, so `roll_params.h` isn't touched), then roll-control flights holding 0 and flying the 0 → 90 → 0 program. |
| `afs_build_fw_mex` | Compiles `afs_fw_mex` from `Code/MainSoftware/Main/src` (flight_state, roll_test, roll_control) with the firmware's `config.h` (bench switches forced off, so the sim flies flight settings) and `roll_params.h`. It runs automatically when a source file changes. `afs_roll_step_metrics(S)` scores a roll-control flight against the program's real target. Needs `mex -setup C++` (Visual Studio 2022). |

The model the fit uses (the four tabs at the same angle δ, roll rate p):

```
roll_accel = B_δ·q̄·δ − B_p·(q̄/V)·p + B₀·q̄          steady roll rate p = (B_δ/B_p)·V·(δ − trim)
```

**The roll rate lags the tab.** Flight 2 measured weak fin roll damping: the roll rate settles
with the time constant τ = V/(B_p·q̄), about 0.25 s at burnout and ~1 s near apogee, plus a 42 ms
servo delay. The first controller only inverted the steady state (tab = wanted rate / ((B_δ/B_p)·V)
+ trim), which assumes the rate follows the tab at once. On the measured rocket it oscillated on
hold 0 and aborted the roll program.

**The controller** (`roll_control.cpp`, settings in `config.h` "Roll control"), every 10 ms:

```
1. cmd     → target at ≤ 180°/s, speeding up / braking at ≤ 720°/s²      (smooth moves)
2. p       = mean gyro rate since the last update
3. roll', p' = roll and p predicted 42 ms ahead, from the tab commands     (servo-delay prediction)
             still on their way: dp/dt = a·(kv·(tab − trim) − p), a = B_p·q̄/V
4. p_cmd   = d(cmd)/dt + 0.1 s·d²(cmd)/dt² + KP·(cmd − roll')             KP = 8/s
5. G       = τ/RATE_TAU_S − 1, within 0..10, τ = V/(B_p·q̄)                (roll-rate feedback)
6. tab     = (p_cmd + G·(p_cmd − p'))/kv + trim + I,   kv = (B_δ/B_p)·V   KI = 1/s²
```

The roll angle is the controller's own integral of (gyro − EKF gyro bias) along the rocket axis,
not the EKF's roll. Results (firmware code in the 6DOF, calibrated to Flight 2, roll program
0 → 90° at 2.0 s → 0 at 3.5 s; overshoot past the real target, not the shaped command):

| | Move overshoot | Settled (±5°) | Peak tab | Hold 0 |
|---|---|---|---|---|
| Original (KP 10, KI 8, no rate feedback) | 107°, aborts | — | | 10.6° RMS, aborts |
| Rate feedback (KP 4, τ 0.1 s) | 10.4° | 0.87 s | 10° (limit) | 1.9° RMS |
| **+ smooth moves + prediction** (KP 8, τ 0.1 s) | **1.8°** | **0.65 s** | **6.3°** | **1.15° RMS** (max 2.8°) |

Smooth moves are the bigger part (alone: ~7° overshoot); prediction alone gets ~10°, both
together let KP go to 8. Robustness (a rocket different from what the controller assumes):
with the tabs 0.5×/2×, the roll damping 0.5×/2×, the inertia 2× or the servo delay 25/70 ms,
nothing aborts and hold 0 stays within 3.7°. The moves overshoot more only where the tabs are too
weak to roll that fast (0.5× tabs: 9°, 2× inertia: 13°).

The sim always builds the firmware with **flight settings**: `afs_build_fw_mex` compiles a copy
of `config.h` with the bench switches (`NAV_SERIAL_STATE_CMD` / `_MANUAL`) forced off, because
bench mode pins the controller to 40 m/s and skips its q̄ cutoff. (The rate-feedback numbers
reported earlier came from a bench-mode build; the table above is the corrected comparison.)

Checked on simulated flights (firmware code, measured roll response, `afs_roll_pipeline_check`):

- **Fit:** fitting a simulated roll-test flight recovers `roll_params.h`: B_δ within 3%, B_p within
  6–10%, B_δ/B_p within 8%, servo delay 44 vs 42 ms. With a deliberately different rocket (weaker
  tabs, reversed servo, cant, motor spin) it still gets the sign right and B_δ/B_p within 13%.
- **Fitted values → controller:** after fitting the simulated roll test, the controller with the
  fitted values holds 0 within 1.2° RMS and flies the program within 3.0° RMS (max 9°). On the
  mismatched rocket (tabs 40% weaker, servo reversed, cant, motor spin) it holds 0.8° RMS and
  flies the program at 4.7° RMS, at the travel limit during the moves.
- **Limit:** the servo's resolution sets the floor. One µs is 0.11° of tab, which is about 30°/s of roll rate at 80 m/s.

## Assumptions and limitations

- The controller is given the true attitude quaternion; there is no attitude estimator.
- The aero model is linear (CNα, small angles) with a capped Prandtl–Glauert
  correction. Tab effectiveness is a fixed fraction of fin CNα.
- The tab's pitch/yaw force uses the same effectiveness as its roll moment. Its absolute size
  rests on the assumed roll inertia, because the roll test only measures the ratio. At the
  largest inertia this airframe could have (~0.0037 kg m²), the tabs would be 2.5× stronger.
- There is no jet damping, no Ixx/Iyy rate terms, no fin flutter and no servo backlash.
