# AFS flight software

Firmware for the AFS (Active Flight Stabilization) flight computer (RP2350B, Version 2 board). It uses the Pico SDK 2.x, C++17, and FreeRTOS SMP on both cores.

What happens during a flight, and what every log column means: **[FLIGHT_LOG_REFERENCE.md](FLIGHT_LOG_REFERENCE.md)**. Read that first if you're analyzing data.

---

## Build and flash

1. Install VS Code with the **Raspberry Pi Pico** extension. Open **this folder** by itself (File → Open Folder). The extension installs the SDK 2.3.1, the toolchain and CMake the first time.
2. Press **Compile**. The output is `build/Main.uf2`.
3. To flash, hold **BOOTSEL** while plugging in USB and copy `Main.uf2` to the drive that appears. Or press **Run**.
4. Serial console: **UART0**, GPIO 12 (TX) / 13 (RX), **115200 baud**. USB serial is off.

Command line (PowerShell), with the extension's CMake and Ninja on `PATH`:

```powershell
cmake --build build
```

**Build notes**
- **Always optimized:** the code builds at `-O2` even in a Debug configuration (`add_compile_options(-O2)` in `CMakeLists.txt`). Unoptimized, the filter's matrix code is several times slower.
- **Runs from RAM:** `copy_to_ram`. The program is stored in flash and copied to RAM at every boot, so it doesn't wait on the flash cache. Flashing works as usual, and nothing extra is needed at power-up. It uses about 410 kB of the 520 kB RAM.

---

## What it does at power-up

The steps run in order (see `Main.cpp`); each can be switched in `config.h`:

1. **Bench tests** of every sensor, the SD card (and optionally FreeRTOS, the radio and a simulated flight through the EKF). Green LED = all passed.
2. **Sensors** set to their maximum rates. `cal/mag_cal.txt` is loaded.
3. **Magnetometer calibration** (`RUN_MAG_CAL`, optional): turn the assembled rocket through every orientation for 30 s.
4. **Speed test** (`RUN_SPEED_TEST`, `RUN_SPEED_TEST_NAV`, optional, 30 s each): every sensor at full rate to `speedTestLog/log_NNN.csv` (`LOG_PREFIX`), then again with all the in-flight navigation calculations running. That second run writes one row per 1/`NAV_LOG_FLIGHT_HZ` and reads the TMP117/INA219 on core 1, as in flight. It prints the rates and the CPU load.
5. **Servo sweep and tuning console** (optional).
6. **Start delay** (`NAV_START_DELAY_MS`, 5 s): time to finish setting the rocket on the rail, with the servos released.
7. **Navigation, forever:**
   - alignment (keep it still);
   - pad hold and the ready signals on the fin tabs;
   - pad re-calibration;
   - then LAUNCHPAD → POWERED_ASCENT → CRUISING → DESCENT → LANDED, logged to `flights/nav_NNN.csv` at `NAV_LOG_IDLE_HZ` (10) on the ground and `NAV_LOG_FLIGHT_HZ` (500) in flight;
   - roll test or roll control during flight, if enabled.

### Tasks and cores

| Core | Task | Does |
|---|---|---|
| 0 | `nav` | Reads the IMU, KX134, magnetometer and barometer and feeds every sample to the EKF. Also runs the flight state machine, pad hold, roll test / roll control, servos, and the ready signals. |
| 1 | logger (the boot task) | Writes nav rows to the SD card. It also reads the TMP117 (`NAV_TEMP_HZ`, 50) and INA219 (`NAV_POWER_HZ`, 200), writes calibration files, handles the serial `state` command, and prints a status line every `NAV_STATUS_PERIOD_MS` (2 s). |
| 1 | `telemetry` (if `TELEMETRY_ENABLED`) | Sends the newest nav row over the RFM95W. |

**Performance** (bench, speed test with navigation):
- The filter takes about **3,900 IMU samples a second** at about **21 % of core 0**.
- The magnetometer and barometer are each fused at up to 100 Hz (`magFusePeriodS` / `baroFusePeriodS` in `NavEKF::Config`). Each fusion needs a full 15×15 covariance step.
- The SD card can keep up to about 1,000 short rows a second(Usually limited to a lower value than that by NAV_LOG_FLIGHT_HZ).

---

## Folder layout

| Path | Contents |
|---|---|
| `config.h` | **Every setting**: boot steps, sensor rates, flight-state thresholds, pad hold, roll test, roll control, servos, logging, tasks and stacks. Each setting is commented. |
| `roll_params.h` | The measured roll response of the fin tabs, written by `AFS_Matlab/FinTabSim/afs_fit_roll_test.m` or the CSV Viewer's Roll / tab fit. **Now measured** from Flight 2's roll test (`ROLL_FIT_MEASURED = true`): 2.61 °/s of roll per degree of tab per m/s, R² 0.98, so `ROLL_CTRL_ENABLE` can be built. Refit after each roll-test flight. |
| `Main.cpp` | The boot sequence. |
| `src/nav/loop.cpp` | The flight loop: the navigation task on core 0 (EKF, flight state machine, roll test / roll control, pad hold, leveling). |
| `src/nav/nav_logger.*` | The navigation logger on core 1: SD rows, `cal/nav_cal.txt`, status lines, `state` command. |
| `src/nav/telemetry.*` | RFM95W downlink. |
| `src/speed_test/` | The boot speed test (sensor and logger tasks, report) and its with-navigation variant. |
| `src/flight/flight_state.*` | Flight state machine and event detection. |
| `src/flight/roll_test.*` | In-flight roll test (tab doublets during coast, scheduled by speed, with an abort). |
| `src/flight/roll_control.*` | Roll hold: rate command, 1/V gain schedule, integral in tab degrees, optional roll program. |
| `src/flight/pad_indicator.*` | The ready signals on the fin tabs. |
| `src/mag_cal/` | Magnetometer calibration routine and its least-squares sphere/ellipsoid fit. |
| `src/servo/` | Servo PWM, startup sweep, serial tuning console. |
| `src/system/boot.*` | Startup tests, sensor setup, log files. |
| `src/system/shared.*` | Data passed between tasks (queues, rows, stats). |
| `src/system/` (others) | Sensor objects, TMP117/INA219 poller, LEDs, serial line input. |
| `include/board_pins.h` | **Every pin** on the Version 2 board. |
| `boards/` | The custom board definition (`rp2350b_16mb`). |
| `lib/` | Drivers, SD card, FreeRTOS, the EKF, radio. Each has its own README ([index](lib/README.md)). |
| `sim/` | **navsim**: replays a nav log through this code on the PC ([README](sim/README.md)). |
| `FLIGHT_LOG_REFERENCE.md` / `.pdf` | Flight sequence, state transitions, every log column, calibration files. |

---

## Navigation in short

- **Filter:** a 15-state error-state EKF (`lib/EKF/NavEKF`) for position, velocity, attitude, accelerometer bias and gyro bias. It integrates the IMU on every sample and fuses the barometer for altitude and the magnetometer for heading.
- **Stillness:** judged from the raw readings, never from the bias estimates. Alignment and pad hold only learn biases while the rocket is really still.
- **Pad hold:** tells the filter it isn't moving, holds the tilt measured from gravity, and keeps the altitude zero following the weather.
- **In flight:** the biases are frozen at their pad values (`FREEZE_BIASES_IN_FLIGHT`). The magnetometer only corrects heading (`MAG_FLIGHT_HEADING_ONLY`) and never the gyro bias.
- **Transonic:** the barometer is ignored between Mach 0.9 and 1.1.
- **High g:** the KX134 blends in above 13 g and takes over completely at 15 g.
- **After apogee:** leveling, plus a weak "horizontal velocity ≈ 0", keep the horizontal estimate from running away.

Details and the reasons for each choice: [FLIGHT_LOG_REFERENCE.md §3, §8](FLIGHT_LOG_REFERENCE.md#3-other-automatic-behaviour).

---

## Testing on the bench

- **`state` over serial** (`NAV_SERIAL_STATE_CMD`): steps through the flight states by hand. With `NAV_SERIAL_STATE_MANUAL` the automatic detectors are paused. **Turn both off for flight.**
- **Speed test with navigation** (`RUN_SPEED_TEST_NAV`): measures the real CPU load of flight navigation.
- **`RUN_EKF_TEST`**: a simulated flight through the EKF on the board (~1 s).
- **navsim** (`sim/`): replays a real flight with changed settings. It compiles this folder's `NavEKF`, `flight_state`, `roll_test` and `roll_control`, so it behaves like the board.
- **MATLAB check** (`AFS_Matlab/FinTabSim/afs_roll_pipeline_check.m`): flies the 6DOF model with this firmware's roll test and roll control compiled in as a MEX.
