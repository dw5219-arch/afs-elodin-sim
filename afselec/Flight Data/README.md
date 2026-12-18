# Flight Data

Navigation logs (`flights/nav_NNN.csv` from the SD card) from real flights, renamed, with one folder per flight. Every column is described in the [Flight log reference](../Code/MainSoftware/Main/FLIGHT_LOG_REFERENCE.md#5-column-reference). Open them with the [CSV Viewer](../CSV%20Viewer/README.md).

| File | Flight | Notes |
|---|---|---|
| `Flight 1/AFS Flight 1.csv` | Flight 1, Nov 14, 2026 | Nav log, 55 columns, ~19 min. The barometer shows apogee at about **299 m**. **The EKF estimate in this log is not usable:** it learned a wrong gyro bias while the rocket was handled on the pad, and that kept pad hold from ever correcting it. The firmware now judges stillness from the raw sensor readings, which fixed this. The flight states only reached LAUNCHPAD → POWERED_ASCENT → DESCENT. (A copy is also in `CSV Viewer/AFS Flight.csv`.) |
| `Flight 1/AFS Flight 1(Raw Sensors).csv` | Flight 1 | Raw sensors only, 10 columns: `time_s`, `t_us`, gyro `p/q/r_dps`, accelerometer `ax/ay/az_mps2`, `pressure_mbar`, `baro_alt_m`. About 10 rows/s. |
| `Flight 2/AFS Flight 2(Dec 5th).csv` | Flight 2, Dec 5, 2026 | Nav log, 64 columns, ~22 min, every flight state reached. Apogee about **271 m**, where the EKF and the barometer agree. **The roll test ran** during coast. Its 5 doublets were fitted into the firmware's [`roll_params.h`](../Code/MainSoftware/Main/roll_params.h): 2.61 °/s of roll per degree of tab per m/s, R² 0.98. In flight the log got about 140 rows/s rather than the 300 set, because the nav loop was too slow then (fixed since). **The horizontal velocity and attitude are corrupted:** the magnetometer had no hard-iron calibration (about 0.5 G from the rocket itself), and the old 3D magnetometer fusion pulled the gyro bias and the tilt off. The logged EKF speed peaks at 208 m/s; the real peak was about 83 m/s. Since then the magnetometer only corrects heading, never changes the gyro bias, and is calibrated (`RUN_MAG_CAL`). The SD card file had **no header row**: a firmware bug dropped CSV lines over 512 characters (fixed). The header was added to this copy by hand. |
| `Flight 2/AFS Flight 2(Dec 5th)(Raw Sensors).csv` | Flight 2 | Raw sensors only, the same 10 columns as Flight 1's. About 10 rows/s. |
| `Flight 2/AFS Flight 2(Dec 5th)_sim.csv` | Flight 2, replayed | The same flight run through [navsim](../Code/MainSoftware/Main/sim/README.md) with the corrected settings: peak speed about 82 m/s, apogee about 270 m. Compare it with the original in the CSV Viewer. |

## Adding a flight

1. Copy `flights/nav_NNN.csv` (and `cal/nav_cal.txt`, which holds that power-up's calibration) from the SD card.
2. Make a folder `Flight N`, put the log in it renamed `AFS Flight N(<date>).csv`, and add a row to the table above with what's notable.
3. If it has no header row, open it in the CSV Viewer and use `Data ▸ Apply AFS column names…` with "Also write the names into the CSV file" ticked.
