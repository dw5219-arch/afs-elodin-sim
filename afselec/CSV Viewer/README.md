# AFS Flight Data Viewer

Interactive viewer for the flight computer's SD-card logs (`flights/nav_NNN.csv` navigation logs, and
the speed test's raw sensor logs, `speedTestLog/log_NNN.csv` as set by `LOG_PREFIX`). It also opens any other CSV that has a time column.

```
pip install -r requirements.txt
python flight_viewer.py                       # then File > Open, or drop CSVs on the window
python flight_viewer.py nav_003.csv flight_003.csv
python flight_viewer.py --layout my_layout.json
```

On Windows you can also double-click `Run CSV Viewer.bat` or drag CSVs onto it.

## Web version

The same viewer also runs in a browser, with nothing to install: the page loads Python
([Pyodide](https://pyodide.org)) with numpy, pandas and scipy and runs this folder's `afs_core` package,
so the numbers are computed by the same code as the desktop app. CSV files are read inside the page
and are never uploaded. It has the main window (graphs, crop, A/B measure, derived signals, column
names, CSV / PNG export, layouts) and every tool window: Analysis, Compare flights, XY plot,
Sample rate, Roll / tab fit (downloads `roll_params.h`) and the 3D view (three.js).

```
python build_web.py --serve     # builds web/dist and serves it on http://localhost:8000
```

GitHub Actions (`.github/workflows/csv-viewer-pages.yml`) rebuilds it and publishes it to GitHub Pages
on every push to `master` that touches `afs_core/`, `web/`, `build_web.py` or the firmware source, so
the website always follows the code. One-time setup: repo **Settings ▸ Pages ▸ Source: GitHub Actions**.

Differences from the desktop app: files come from the file picker or drag and drop (a layout asks for
its CSVs by name); **Apply AFS column names** can't edit the file on disk, so it offers a download of
the CSV with the header row added; `roll_params.h` and reports are downloaded rather than saved into
the firmware folder; terrain tiles are cached by the browser rather than on disk. The first visit
downloads about 30 MB (Python and its packages); after that the browser cache makes it start in a few
seconds.

## Code layout

| Path | What |
|---|---|
| `afs_core/` | Everything that computes, shared by the desktop app and the web version, with no Qt or browser code: `dataset.py` (loading, time base, derived signals, events, summaries, export), `analysis.py` + `analysis_views.py` (Analysis and XY tools), `sample_rate.py` (Sample rate tool), `roll_model.py` (roll fit), `flight3d_model.py` (3D track, meshes, cameras, terrain), `tables.py` (constants, presets, export groups, firmware column layouts). |
| `flight_viewer.py`, `roll_fit.py`, `flight_3d.py`, `flight_3d.qml` | Desktop app (PySide6 / pyqtgraph / Qt Quick 3D). |
| `web/` | Web app: `index.html`, `js/` (worker + RPC to Python, canvas plotting, main window, dialogs, tools, 3D), `webapi.py` (the Python side of the page, a thin layer over `afs_core`). |
| `build_web.py` | Builds `web/dist` (copies `afs_core` and the firmware's log columns in) and optionally serves it. |

A change to `afs_core` shows up in both front ends. Put new calculations there, not in the UI files.

## What it does

| Feature | How |
|---|---|
| CSVs without column names | A log saved without its header row (the first line is numbers) opens with columns `col_1`, `col_2`, … and a note in the status bar. `Data ▸ Apply AFS column names…` (`Ctrl+Shift+N`, toolbar, or right-click the file in the Flights list) names them from what the flight software logs: the current nav log and sensor log, read straight from `Code/MainSoftware/Main/src` (`writeNavHeader` in `nav/nav_logger.cpp`, `writeCsvHeader` in `system/boot.cpp`) so they follow the firmware, plus earlier nav layouts. The format whose column count matches the file is picked and ticked. A preview puts each name beside the file's first three values. Other headerless files with the same width can be named in the same step. You can re-apply a different format if the first guess was wrong. Saved layouts remember the names. Tick **Also write the names into the CSV file** to add them to the file itself as a header row, so it opens already named next time. Only that one line is added; the data rows are untouched and the original is kept as `<file>.bak`. The tick is remembered. |
| Graphs over time | Opening a file builds standard graphs (altitude, velocity, acceleration, rates, attitude). Drag columns from the browser onto a graph, or onto empty space for a new graph. Double-click a column to add it to the active graph (blue outline). |
| Several Y axes in one graph | In a graph's **Series ▾** menu, pick a signal ▸ **Y axis** ▸ Left / Right / Right 2 … / **New axis on the right**, or use **One Y axis per unit** to split the whole graph at once (and **Put everything on one Y axis** to undo it). Each extra axis has its own scale. When an axis holds a single signal it takes that signal's color, and the legend tags signals `[L]`, `[R]`, `[R2]`. Dragging or scrolling on an axis scales only that axis. Shift+wheel and Fit Y act on every axis. Saved layouts keep each signal's axis. |
| Scrolling & graph sizes | Graphs sit in a scrollable column. Use the mouse wheel or PgUp/PgDn to scroll through them. Drag a graph's bottom-edge grip (or use its −/+ buttons) to make it taller or shorter. Double-click the grip to reset the height. `Ctrl+0` fits every graph into the window. Saved layouts keep the heights. |
| Zoom | Ctrl+wheel zooms time, Ctrl+Shift+wheel zooms Y. View ▸ "Mouse wheel zooms graphs" swaps wheel and Ctrl+wheel if you prefer zoom-on-wheel. **Zoom select** (`Z`): drag across a span. `+`/`-`, `F` fits all, double-click fits all, `Backspace` goes back to the previous view. |
| Pan | Drag (Pan mode), middle-drag in any mode, `Ctrl+←/→`, or drag the window in the overview strip. |
| Crop | **Crop select** (`C`): drag across the span to keep. You can also crop to the current view (`Ctrl+K`) or to the A–B cursors (`Ctrl+Shift+K`). `Ctrl+Z` undoes a crop and `Ctrl+R` resets it. The crop applies to the graphs, statistics and CSV export. |
| Crop to flight | `Data ▸ Crop to flight (launch → landing)` (`Ctrl+Shift+F`, also on the toolbar) crops to launch through landing of every visible file, keeping 1 s before and 2 s after. Launch comes from `flight_state` (or the accelerometers / altitude when that column is missing). Landing is the Landed state, else the end of the last in-flight state, else the altitude settling back at the pad. `Data ▸ Auto-crop new files to flight` does this every time files are opened. The 3D view has its own **Play launch → landing only** (crops the replay) and **Path launch → landing only** (draws the path, ground track and drop line only for the flight). |
| Measure | `M` turns on the A/B cursors (drag them, or press `A`/`B` to place one at the mouse). The readout shows values at the cursor, at A and B, the B−A difference, Δt, and min/max/mean/std over A–B (or over the visible range). |
| Unwrapped angles | Graphs that contain angle columns (`*_deg`, `*_rad`) have an **Unwrap** toggle in their header. When it's on, every jump across the ±180° boundary (e.g. +179° → −179°) is joined up so the angle accumulates continuously. Two full rolls then read 720° instead of a sawtooth. The setting applies to that graph only. The readout and statistics for that graph use the unwrapped values, and saved layouts remember the setting. |
| Flight states | Powered ascent, cruising and descent are shaded from `flight_state`, with labeled transitions (`S` toggles). Data ▸ Jump to event centers the view on launch, burnout, apogee, landing or peak acceleration. |
| Derived signals | `D` or right-click a column: `mag(imu_ax_g, imu_ay_g, imu_az_g)`, `ddt(baro_alt_m)`, `smooth(x, 25)`, `lowpass(x, 5)`, `integ(x)`, `-vd_mps`, `fft_bandpass(p_dps, 0.5, 5)`, `rolling_std(imu_az_g, 0.5)`, `unwrap_deg(roll_deg)`, plus any numpy math. |
| Comparing flights | Open several logs that share a format (`File ▸ Open folder…` with a pattern such as `nav_*.csv`). With **Compare mode** on, plotting a column overlays it for every flight of that format. Each flight keeps one color and each column gets its own line style. Derived signals are created for all of those flights too. |
| Flights list | Lists every open file with its format (`nav ×3` means three files share that layout), length and time offset. Tick a flight to show or hide it. Double-click a name to rename it (the name appears in legends) or an offset to shift that flight. Right-click to change a color, show only one flight, or close a file. |
| Alignment | **Align on** puts launch, burnout, apogee, landing or peak acceleration at t = 0 for every flight. These events come from `flight_state`; when that column is missing, launch and peak acceleration are detected from the accelerometers. |
| Compare table | `Tools ▸ Compare flights` (`Ctrl+Shift+C`) puts every flight side by side: burn time, time to apogee, apogee, max speed, Mach, q, peak acceleration, flight time and more. It includes the mean and spread, bolds the highest value in each row, and can be copied or saved as CSV. |
| Multiple formats | Sensor and nav logs can be open together. They aren't overlaid on each other's graphs because their columns differ. Use **Offset** to line them up. |
| Signal analysis | `Tools ▸ Analyze signals` (`Ctrl+Shift+A`), "Analyze…" in a graph's Series menu, or right-click a column. It analyzes the ticked signals over the visible range, the crop, A–B or the whole file, and recomputes as you zoom, pan or move the cursors. Tabs: **Statistics** (count, gaps, sample rate, mean, median, std, variance, RMS, min/max and when they happen, percentiles, IQR, MAD, skewness, kurtosis, crest factor, integral, time-weighted mean, linear trend and R², max rate of change, zero and mean crossings, dominant frequency, and optional time above a threshold; copy or save as CSV) · **Spectrum** (FFT amplitude or Welch PSD with window and detrend options, dB and log axes, and a table of peaks with frequency and period) · **Spectrogram** (frequency content over time) · **Histogram** (with a normal fit) · **Correlation** (matrix of r between signals and cross-correlation, which gives the time delay between two sensors or the period of one signal) · **Rolling stats** and **Filter** (zero-phase low-, high-, band-pass and band-stop filters, previewed in time and frequency; "Add … to graphs" turns the result into a derived signal). |
| Separate windows | The Analysis, XY plot and Compare flights windows are normal windows, each with its own taskbar and Alt+Tab entry. Clicking back into the graphs puts the main window in front, and the tool windows stay open just behind it. Pressing Analyze or XY plot again brings the existing window back instead of opening another one. "Analyze…" on a series switches the window to that series. Use `Tools ▸ New analysis window` / `New XY plot window` when you want a second one. The **Window** menu lists them, and `Ctrl+Shift+W` brings them all back to the front. They close when the main window closes. |
| XY plot | Tools ▸ XY plot, e.g. an `east_m` vs `north_m` ground track with equal aspect and color by time. Choose "All visible files" to overlay every flight's track. |
| Sample rate | `Tools ▸ Sample rate` (`Ctrl+Shift+H`, also on the toolbar) shows how often the log got a new row at each time: the rate of every interval (1/dt), a rolling samples-per-second line (window 0.05–10 s), and the stretches logged at a steady rate (for example 10 Hz on the pad and about 200 Hz in flight). Pick a column instead of "Every row" to see how often that sensor actually updated: each new value counts as a sample, or each filled cell for columns logged with blanks in between. The side panel lists the typical and average rate, interval jitter and the longest and shortest interval, and below it the gaps (intervals much longer than the ones around them) with roughly how many samples were missed. Click a gap to zoom the graphs to it. There's also a histogram of the intervals. Works on the visible range, crop, A–B range or the whole file. |
| Reset | **Reset** (far right on the toolbar, or `File ▸ Reset`) closes every open file and removes all graphs, along with the tool windows that showed them, so you can start over. Settings (theme, recent files, export groups, …) are kept, and files on disk are not touched. |
| Roll / tab fit | `Tools ▸ Roll / tab fit` (`Ctrl+Shift+R`, also on the toolbar) opens a separate window that fits the fin tabs' roll response for the roll controller, using the same method as `AFS_Matlab/FinTabSim/afs_fit_roll_test.m`. The model is `roll_accel = B_δ·qbar·tab − B_p·(qbar/V)·p + B_0·qbar`, and the servo delay and lag are fitted along with it. It uses the roll-test rows (`roll_test = 1`) or any crop, visible or A–B range, so control flights and bench tests work too. It gives what `roll_params.h` needs: **RATE_PER_DEG_PER_MPS** (steady rate `p_ss = K·V·(tab − trim)`), **TRIM_DEG**, B_δ, B_p, B_0, the delay and R². The graphs show measured vs model roll rate and one fit per parameter, with the test points: tab effectiveness vs qbar, damping vs qbar/V, built-in roll vs qbar, rate per degree of tab vs speed, steady rate vs tab angle, and time constant vs speed. Outputs: a text report with the equations, CSV (parameters plus a `_points.csv` of every doublet and steady step), `roll_params.h` (asks where to save; defaults to the firmware folder), and a calculator for the rate, time constant or tab angle at any speed. Needs scipy. |
| 3D flight view | `Tools ▸ 3D flight view` (`Ctrl+3`) opens a separate window that replays a nav log as a 3D rocket: position from `north_m`/`east_m`/`alt_m`, attitude from the `qw..qz` quaternion. Play/pause (`Space`), scrub, step (`←`/`→`, Shift for 1 s), 0.05×–100× speed, jump to launch/burnout/apogee/landing, and optionally replay or draw only launch → landing. Views: **Chase** (drag to orbit, wheel to zoom), **Overview**, **Ground observer** (auto-zooming tracking camera beside the pad) and **Onboard** (looking aft). The path is colored by flight state and the red fin marks the board's +x side. The default scene is a blank floor under a sky. Type the launch site as `lat, lon` and press **Load terrain** to replace the floor with real elevation (AWS Terrain Tiles) draped with satellite (Esri) or street-map (OpenStreetMap) imagery, or with shaded relief. Tiles are cached, so a site loads offline after its first download. With **Sync with graph cursor** on, hovering the graphs scrubs the 3D view, and the replay moves the graph cursor and readout. Rocket length, diameter and draw size are adjustable and remembered. |
| Summary | Tools ▸ Flight summary: duration, sample rate, gaps, peaks with times, state timeline, dropped rows. Tools ▸ Column statistics gives stats for every column. |
| Export | `Ctrl+P` saves a PNG of all graphs. `Ctrl+E` saves a CSV of the crop, the visible range or A–B, with all columns or only the plotted ones. Right-click a single graph for pyqtgraph's own export (SVG, etc.). |
| Layouts | `Ctrl+S` / `Ctrl+L` save and restore files, graphs, colors, derived signals and the crop as JSON. This lets you reuse one layout for every flight. |
| Theme | `T` switches between dark and light. |

Press `F1` in the app for the full list of mouse and keyboard controls.

## Notes

- The time column is detected automatically (`t_us`, `time_ms`, `time_s`, ...). The unit comes from the
  suffix and the time starts at 0 by default. You can change any of these in the **Time axis** panel.
- Rows that don't parse are skipped, so a log cut off mid-row by a power loss still opens.
- Large logs stay responsive because drawing is downsampled per pixel (peak mode), so spikes are not lost.
