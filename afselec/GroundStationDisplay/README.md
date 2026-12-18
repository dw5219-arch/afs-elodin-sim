# Ground Station Display

Live dashboard for the AFS flight computer's radio telemetry. It follows the same structure as the M.I.A. GroundStationDisplay:
- a DearPyGui window;
- a background serial thread;
- `config.py`, `serial_worker.py`, `ui_callbacks.py`, `ui_layout.py` and `main.py`.

## Run

```
pip install -r requirements.txt
python main.py
```

Or double-click `Run Ground Station.bat`. It installs the packages the first time.

Plug in the ground station Pico (`Code/GroundStation`), then pick its COM port in the window.

## Web version

[`web/index.html`](web/index.html) is the same dashboard as a single web page, with nothing to install. It reads the Pico through the browser's Web Serial API, so it needs **Chrome or Edge**, served from `https://` or `http://localhost`:

```
cd web
python -m http.server 8000
```

Then open http://localhost:8000, click **Select Serial Port…** and pick the Pico. **Demo Mode** plays a simulated flight without any hardware.

It shows the same status, plots, inspector and messages as the Python version. The differences:
- A browser can't write files on its own. Every received line is kept in memory, and **Save Log** downloads it in the same format as `logs/telemetry_*.txt`. The page warns before you close it with data in it.
- **Save Flight** downloads the CSV instead of opening a save dialog.
- The settings are constants at the top of the page's `<script>`, not `config.py`.

## What it shows

**Status bar**
- Flight state and T+ time.
- Lamps:

  | Lamp | Meaning |
  |---|---|
  | NAV | green = aligned |
  | HIGH-G | green = KX134 in use |
  | BARO OFF | red = barometer locked out |
  | ROLL TEST | green = running |
  | SD LOG | green = logging OK, red = SD problem |

- Link state: OK, or LOST after 1 s without a packet.
- RSSI, SNR, packets/s, lost packets and packets received.

**Plots**
- Position (N, E, D)
- Velocity (N, E, D)
- Altitude
- Acceleration (IMU axes, g)
- Roll, pitch and yaw
- Radio link (RSSI, SNR)

**Bottom row**
- The latest packet's values.
- Messages: the ground station's `#` lines (link up/lost, state changes) and app events.

## Time axis

The time axis uses the flight computer's own clock, sent as the `t` field, so lost packets don't distort it.

When the first packet past LAUNCHPAD arrives, the axis switches to time relative to launch. Pad data before that moves to negative times.

## Controls

| Control | What it does |
|---|---|
| Time window dropdown | Shows the last N seconds, or all data. |
| Reset | Clears the plots and the launch time. |
| Pause Stream | Stops adding data. The serial line is still read and logged. |
| Save Flight | Exports everything in memory to a CSV. That is the last `MAX_HISTORY_SEC`, 30 min by default. |
| Change Port | Disconnects and picks a port again. |

## Logging

With `AUTO_LOG = True`, the default, every line received is written to `logs/telemetry_<date>_<time>.txt` as soon as a port is connected, whether or not you press Save Flight.

## Settings

The settings are in `config.py`:
- `MAX_HISTORY_SEC`
- `LINK_LOST_SEC`
- `AUTO_LOG`
- the time-window choices
- the flight state names

## Input format

The ground station prints one line per packet:

```
t:12.345,x:1.23,y:4.56,z:-100.00,alt:100.00,vx:...,state:2,nav:1,...,rssi:-80.0,snr:9.5,lost:0,rate:23.0
```

The Teleplot format (`>name:value` per line) also works.

Fields that are missing are left as gaps. That happens if a `PLOT_*` group is turned off in the ground station's config.h. Keep `PLOT_TIME = true` there, so the time axis uses the flight computer clock.
