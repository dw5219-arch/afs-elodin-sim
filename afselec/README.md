# Rice ECLIPSE AFS: Active Flight Stabilization

This is the official GitHub repository for Rice ECLIPSE AFS (Active Flight Stabilization): a flight computer for a model rocket that has servo-driven **tabs on its fins**.

The custom RP2350B board does the following:
- reads an IMU, a high-g accelerometer, a magnetometer, a barometer, a temperature sensor and a power monitor;
- runs a navigation Kalman filter (attitude, position, velocity);
- detects the flight states (launch, burnout, apogee, landing);
- logs everything to an SD card;
- drives the fin tabs, either to **measure** how the rocket responds in roll (the roll test) or to **hold roll at 0** (roll control).

The repo also holds:
- the PCB designs;
- a MATLAB/Simulink 6DOF simulation of the rocket;
- a PC replay simulator for the flight software;
- a log viewer;
- a radio ground station;
- the flight logs.

---

## Repository map

| Folder | What's in it | Docs |
|---|---|---|
| [`Code/MainSoftware/Main`](Code/MainSoftware/Main) | **Flight software** (C++, Pico SDK, FreeRTOS on both cores) | [README](Code/MainSoftware/Main/README.md), [Flight log reference](Code/MainSoftware/Main/FLIGHT_LOG_REFERENCE.md) |
| [`Code/MainSoftware/Main/lib`](Code/MainSoftware/Main/lib) | Sensor drivers, SD card, FreeRTOS wrappers, the navigation EKF, LoRa radio | [README](Code/MainSoftware/Main/lib/README.md) |
| [`Code/MainSoftware/Main/sim`](Code/MainSoftware/Main/sim) | **navsim**: replays a flight log through the flight software on the PC with different settings | [README](Code/MainSoftware/Main/sim/README.md) |
| [`Code/GroundStation`](Code/GroundStation) | Pico 2 + RFM95W radio that receives telemetry | [README](Code/GroundStation/README.md) |
| [`GroundStationDisplay`](GroundStationDisplay) | Live telemetry dashboard (Python) | [README](GroundStationDisplay/README.md) |
| [`Code/MainSoftware/BaseHelloWorld`](Code/MainSoftware/BaseHelloWorld) | Minimal Pico SDK project for the custom board (a starting template) | |
| [`Code/old`](Code/old) | Early Arduino sensor tests (archive, not used) | [Code README](Code/README.md) |
| [`AFS_Matlab`](AFS_Matlab) | MATLAB project: 6DOF Simulink model of the rocket and fin tabs, roll-test fit scripts | [README](AFS_Matlab/README.md), [FinTabSim](AFS_Matlab/FinTabSim/README.md) |
| [`CSV Viewer`](CSV%20Viewer) | Interactive viewer for the SD-card logs: graphs, 3D replay, roll/tab fit | [README](CSV%20Viewer/README.md) |
| [`Flight Data`](Flight%20Data) | Navigation logs from real flights | [README](Flight%20Data/README.md) |
| [`Version2`](Version2) | **Current flight computer PCB** (KiCad) and its JLCPCB production files | [README](Version2/README.md) |
| [`Version1`](Version1) | First PCB and the team's early sensor schematics (archive) | [README](Version1/README.md) |

---

## How it fits together

```mermaid
flowchart LR
    ORK[OpenRocket design<br/>AFS_rocket.ork] --> SIM[AFS_Matlab/FinTabSim<br/>6DOF Simulink model]
    SIM -->|prior roll model| RP[roll_params.h]
    RP --> FW[Flight software<br/>Code/MainSoftware/Main]
    FW -->|SD card: flights/nav_NNN.csv| LOG[Flight logs]
    FW -->|LoRa telemetry| GS[GroundStation +<br/>GroundStationDisplay]
    LOG --> VIEW[CSV Viewer]
    LOG --> NAVSIM[navsim replay]
    LOG -->|roll test rows| FIT[afs_fit_roll_test.m /<br/>CSV Viewer roll fit]
    FIT -->|measured roll response| RP
```

**The roll loop.** First fly with `ROLL_TEST_ENABLE`: during coast the tabs do small doublets, and the log records how fast the rocket rolls for each tab angle. Fit that data (`afs_fit_roll_test.m`, or the CSV Viewer's Roll / tab fit). The fit writes `roll_params.h`. Then fly with `ROLL_CTRL_ENABLE`, which uses those numbers to hold roll at 0. A roll program, for example 0 → 90° → 0, is optional. **Status:** Flight 2 (Dec 5, 2026) flew the roll test, and `roll_params.h` now holds its fit (2.61 °/s of roll per degree of tab per m/s, R² 0.98), so roll control can be flown next. Details: [FinTabSim README](AFS_Matlab/FinTabSim/README.md).

---

## Hardware (Version 2 board)

| Part | Job | Bus |
|---|---|---|
| RP2350B, 16 MB flash | Two Cortex-M33 cores at 150 MHz. Core 0 runs the sensors and navigation; core 1 runs SD logging. | |
| TDK ICM-45686 | Main IMU: accelerometer ±16 g + gyro, up to 6.4 kHz | SPI0 |
| Kionix KX134 | High-g accelerometer, ±64 g (takes over above ~13–15 g) | SPI0 |
| MEMSIC MMC5983MA | Magnetometer (heading) | SPI0 |
| TE MS5611 | Barometer (altitude) | SPI0 |
| TI TMP117 | Board temperature | I2C |
| TI INA219 | Battery voltage, current, power | I2C |
| microSD | Logs and calibration files | SPI1 |
| HopeRF RFM95W (optional) | LoRa telemetry downlink | PIO SPI |
| PWM1–PWM8 | Servo outputs (the fin tabs use the outputs listed in `ROLL_TEST_SERVOS`) | |
| 4 LEDs | Green = boot checks passed, blue = nav lock, yellow = magnetometer calibration running, red = magnetometer calibration failed | |

All pin assignments: [`include/board_pins.h`](Code/MainSoftware/Main/include/board_pins.h).

---

## Quick start

### Build and flash the flight software
1. Install VS Code with the **Raspberry Pi Pico** extension.
2. Open the folder `Code/MainSoftware/Main` by itself (File → Open Folder). The extension downloads the SDK and toolchain the first time.
3. Edit settings in [`config.h`](Code/MainSoftware/Main/config.h). Every setting is in that one file.
4. **Compile**. Then hold BOOTSEL while plugging in the board and copy `build/Main.uf2` to it, or press **Run**.
5. Serial output is on **UART0** (GPIO 12 TX / 13 RX, 115200 baud), not USB.

More in the [flight software README](Code/MainSoftware/Main/README.md).

### Look at a flight
1. Copy `flights/nav_NNN.csv` from the SD card.
2. Run `CSV Viewer/Run CSV Viewer.bat` and drop the file on the window.
3. To see how different settings would have done on the same flight, replay it with `Code/MainSoftware/Main/sim/Run Sim.bat`.

### Simulate the rocket
In MATLAB, open `AFS_Matlab/AFS.prj`, then run `run_AFS_FinTabSim`. See the [FinTabSim README](AFS_Matlab/FinTabSim/README.md).

---

## Before a flight

These settings are in `Code/MainSoftware/Main/config.h`:

| Setting | For flight | Why |
|---|---|---|
| `NAV_SERIAL_STATE_CMD`, `NAV_SERIAL_STATE_MANUAL` | `false` | Bench only. Manual mode **pauses launch detection**. |
| `RUN_MAG_CAL` | `false` | The magnetometer calibration is done once on the ground. The result is saved to `cal/mag_cal.txt` and loaded at every boot. |
| `RUN_SPEED_TEST`, `RUN_SPEED_TEST_NAV`, `RUN_SERVO_TUNE` | `false` | Bench tests. They delay navigation (the speed tests by 60 s). |
| `NAV_START_DELAY_MS` | as needed (5 s now) | Time after power-up to finish setting the rocket on the rail before alignment, which needs it still. |
| `ROLL_TEST_ENABLE` / `ROLL_CTRL_ENABLE` | one or neither | Both drive the fin tabs. Roll control needs a measured `roll_params.h`. |
| `RADIO_ENABLED` | as needed | The radio shares GPIO 0–3 with the LEDs, so the LEDs don't work while it's on. |

On the pad, the fin tabs give the ready signals:
1. **Left-right:** nav lock.
2. **Left-right again:** pad hold is on.
3. **Left-right-left-right:** re-calibrated on the rail.

See [Flight log reference §1](Code/MainSoftware/Main/FLIGHT_LOG_REFERENCE.md).

---

## SD card layout

| Path | Written by | Contents |
|---|---|---|
| `flights/nav_NNN.csv` | every power-up | The navigation log: flight state, attitude, position, velocity, rates, roll test/control, biases, temperatures and power. 10 rows/s on the ground (`NAV_LOG_IDLE_HZ`), 500 rows/s in flight (`NAV_LOG_FLIGHT_HZ`). Every column is described in the [Flight log reference](Code/MainSoftware/Main/FLIGHT_LOG_REFERENCE.md). |
| `speedTestLog/log_NNN.csv` | the speed tests (`LOG_PREFIX`) | Raw sensor readings (bench) |
| `cal/mag_cal.txt` | `RUN_MAG_CAL` | Magnetometer hard/soft-iron calibration and its quality. The previous one is kept as `mag_cal_prev.txt`, and the raw samples are saved as `mag_cal_samples.csv`. |
| `cal/nav_cal.txt` | every navigation calibration | Gyro/accel biases, attitude, pad pressure, magnetic field. One block is added per calibration. |

Files are numbered, so nothing is overwritten.

---

## Conventions

- **Units** are in the column names: `_m`, `_mps`, `_mps2`, `_dps`, `_deg`, `_G` (gauss), `_mbar`, `_c`, `_us`.
- **Time** `t_us` is microseconds since that log started.
- **Frames:** navigation is NED (north-east-down) relative to the pad; `alt_m` is up. Body rates and accelerations are in the IMU's axes. `ROCKET_AXIS` in `config.h` says which IMU axis points out the nose.
- **Roll 0** is the rocket's orientation on the pad.

---

## Repository notes

- KiCad writes `_autosave-*`, `~*.lck` and `*-backups/` files, and macOS writes `.DS_Store`. `.gitignore` keeps the lock, autosave and `.DS_Store` files out of new commits. Older ones under `Version1/` are still tracked.
- The flight logs are tens of MB each. GitHub warns above 50 MB and refuses files over 100 MB. For bigger logs, consider [Git LFS](https://git-lfs.com/).
- Build folders (`build/`) are generated and shouldn't be committed.
