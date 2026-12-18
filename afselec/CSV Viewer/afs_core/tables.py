"""
Constants and small helpers shared by both front ends: themes, flight states, units, graph presets,
export column groups and the column layouts the AFS flight software logs.
"""
from __future__ import annotations

import fnmatch
import json
import math
import os
import re

import numpy as np

APP_NAME = "AFS Flight Data Viewer"

# ----------------------------------------------------------------------------------------------
# Theme: validated categorical palette (fixed order) + chart surfaces, light and dark steps
# ----------------------------------------------------------------------------------------------
THEMES = {
    "light": dict(
        bg="#fcfcfb", fg="#0b0b0b", fg2="#52514e", border="#d9d8d3", active="#2a78d6",
        series=["#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#e87ba4", "#008300", "#6250d6", "#e34948"],
    ),
    "dark": dict(
        bg="#1a1a19", fg="#f0efec", fg2="#c3c2b7", border="#3a3936", active="#3987e5",
        series=["#3987e5", "#d95926", "#199e70", "#c98500", "#d55181", "#008300", "#9085e9", "#e66767"],
    ),
}
SEQ_BLUE = ["#cde2fb", "#9ec5f4", "#6da7ec", "#3987e5", "#256abf", "#184f95", "#0d366b"]
DIVERGING = {"light": ("#2a78d6", "#f0efec", "#e34948"), "dark": ("#3987e5", "#383835", "#e66767")}

# Firmware FlightState enum (flight_state.h)
STATE_NAMES = {0: "Launchpad", 1: "Powered ascent", 2: "Cruising", 3: "Descent", 4: "Landed"}
STATE_SHADE_SLOT = {1: 1, 2: 0, 3: 6}   # series slot used to tint each in-flight state
STATE_COLUMNS = ("flight_state", "state")

TIME_CANDIDATES = ["t_us", "time_us", "timestamp_us", "t_ms", "time_ms", "timestamp_ms", "t_s",
                   "time_s", "time", "timestamp", "t", "micros", "millis", "seconds", "sec"]
TIME_UNITS = {"s": 1.0, "ms": 1e-3, "us": 1e-6, "ns": 1e-9}

UNIT_SUFFIXES = [("_mps2", "m/s²"), ("_mps", "m/s"), ("_dps", "deg/s"), ("_deg", "deg"), ("_rad", "rad"),
                 ("_mbar", "mbar"), ("_pa", "Pa"), ("_pct", "%"), ("_ma", "mA"), ("_mw", "mW"),
                 ("_us", "µs"), ("_ms", "ms"), ("_g", "g"), ("_G", "gauss"), ("_c", "°C"),
                 ("_m", "m"), ("_v", "V"), ("_s", "s")]

# Graph presets: (title, candidate columns). Each preset holds a single unit (one y-axis).
PRESETS = [
    ("Altitude", ["alt_m", "baro_alt_m"]),
    ("Velocity", ["vn_mps", "ve_mps", "vd_mps", "speed_mps"]),
    ("Acceleration (IMU)", ["imu_ax_g", "imu_ay_g", "imu_az_g"]),
    ("Acceleration (high-g)", ["kx_ax_g", "kx_ay_g", "kx_az_g"]),
    ("Acceleration (body)", ["ax_mps2", "ay_mps2", "az_mps2"]),
    ("Angular rate", ["imu_gx_dps", "imu_gy_dps", "imu_gz_dps", "p_dps", "q_dps", "r_dps", "roll_rate_dps"]),
    ("Attitude", ["roll_deg", "pitch_deg", "yaw_deg", "tilt_deg"]),
    ("Control tab", ["tab_deg"]),
    ("Mach", ["mach"]),
    ("Pressure", ["baro_mbar", "pressure_mbar"]),
    ("Dynamic pressure", ["qbar_pa"]),
    ("Magnetometer", ["mag_x_G", "mag_y_G", "mag_z_G"]),
    ("Temperature", ["imu_temp_c", "baro_temp_c", "tmp117_c"]),
    ("Bus voltage", ["bus_v"]),
    ("Current", ["current_ma"]),
    ("Attitude uncertainty", ["tilt_std_deg", "heading_std_deg"]),
    ("Position uncertainty", ["alt_std_m", "horiz_std_m"]),
    ("Flight state", ["flight_state"]),
    ("High-g accel (nav)", ["high_g_accel_g"]),
    ("EKF load", ["ekf_load_pct"]),
]
AUTO_LAYOUT_MAX = 5                 # graphs built when a file is opened

# Column groups for CSV export: (name, tooltip, column names or fnmatch patterns).
# A group is offered only when the file has at least one of its columns.
EXPORT_GROUPS = [
    ("Raw sensors", "Sensor readings as logged: IMU, high-g accel, magnetometer, barometer",
     ["imu_ax_g", "imu_ay_g", "imu_az_g", "imu_gx_dps", "imu_gy_dps", "imu_gz_dps",
      "kx_ax_g", "kx_ay_g", "kx_az_g", "mag_x_G", "mag_y_G", "mag_z_G", "baro_mbar", "baro_alt_m",
      "pressure_mbar", "high_g_accel_g"]),
    ("Body rates & accel", "Body-frame angular rates and acceleration used by the EKF / control",
     ["p_dps", "q_dps", "r_dps", "roll_rate_dps", "ax_mps2", "ay_mps2", "az_mps2"]),
    ("Sensor biases", "EKF accelerometer and gyro bias estimates",
     ["ba_x_mps2", "ba_y_mps2", "ba_z_mps2", "bg_x_dps", "bg_y_dps", "bg_z_dps"]),
    ("Attitude", "Quaternion and Euler angles",
     ["qw", "qx", "qy", "qz", "roll_deg", "pitch_deg", "yaw_deg", "tilt_deg", "tilt_az_deg"]),
    ("Position & velocity", "EKF navigation solution",
     ["north_m", "east_m", "alt_m", "vn_mps", "ve_mps", "vd_mps", "speed_mps", "baro_alt_m"]),
    ("Uncertainty", "EKF standard deviations", ["*_std_*"]),
    ("Aero / airdata", "Mach, dynamic pressure, static pressure", ["mach", "qbar_pa", "pressure_mbar"]),
    ("Roll control", "Fin-tab command and roll controller signals",
     ["tab_deg", "tab_us", "roll_test", "doublet", "roll_ctrl", "roll_angle_deg", "roll_cmd_deg",
      "roll_rate_dps", "p_dps", "roll_deg", "mach", "qbar_pa"]),
    ("Flight state", "Phase, state machine and event flags",
     ["phase", "in_flight", "flight_state", "baro_locked", "high_g"]),
    ("Power & temperature", "Bus voltage, current, power and temperatures",
     ["bus_v", "current_ma", "power_mw", "*temp_c", "tmp117_c"]),
    ("Diagnostics", "Sequence numbers, sample counts, EKF timing, dropped samples",
     ["seq", "fresh", "ekf_load_pct", "ekf_max_us", "imu_n", "baro_n", "mag_n", "dropped"]),
]

FLIGHT_MARGIN = (1.0, 2.0)   # seconds kept before launch / after landing by "Crop to flight"

# How flights are lined up in time when comparing
ALIGN_MODES = [("start", "File start"), ("launch", "Launch"), ("burnout", "Burnout"), ("apogee", "Apogee"),
               ("landing", "Landing"), ("peak_accel", "Peak acceleration"), ("manual", "Manual offsets")]

# Accelerometer column sets, with the factor that converts them to g
ACCEL_SETS = [(("imu_ax_g", "imu_ay_g", "imu_az_g"), 1.0), (("kx_ax_g", "kx_ay_g", "kx_az_g"), 1.0),
              (("ax_mps2", "ay_mps2", "az_mps2"), 1 / 9.80665)]

FILTER_KINDS = [("Low-pass", "lowpass"), ("High-pass", "highpass"), ("Band-pass", "bandpass"),
                ("Band-stop (notch)", "bandstop")]

# Derived-signal expression language (Dataset.namespace), as HTML for the "Derived signal" dialogs
DERIVED_HELP = """<b>Expression</b> uses column names directly (or <code>col("name")</code>) and numpy.
<br><code>t</code> = time (s) &nbsp; <code>g0</code> = 9.80665
<br><code>mag(a, b, c)</code> vector magnitude &nbsp; <code>ddt(x)</code> derivative &nbsp; <code>integ(x)</code> integral
<br><code>smooth(x, n)</code> moving average &nbsp; <code>median(x, n)</code> median filter
&nbsp; <code>lowpass(x, fc_hz)</code>
<br><code>fft_lowpass(x, fc)</code> <code>fft_highpass(x, fc)</code> <code>fft_bandpass(x, f1, f2)</code>
<code>fft_bandstop(x, f1, f2)</code> (zero-phase)
<br><code>rolling_mean/std/rms/min/max/median(x, seconds)</code> &nbsp; <code>unwrap_deg(x)</code> <code>unwrap_rad(x)</code>
<br>sqrt abs sin cos tan arctan2 degrees radians exp log where clip unwrap …
<br><i>e.g.</i> <code>mag(imu_ax_g, imu_ay_g, imu_az_g)</code>, <code>-vd_mps</code>,
<code>ddt(baro_alt_m)</code>, <code>smooth(tab_deg, 25)</code>"""


# ----------------------------------------------------------------------------------------------
# Column layouts the AFS flight software logs, for CSVs saved without a header row.
# The current lists are read from the firmware source when it sits next to this viewer
# (../Code/MainSoftware/Main/src), so they follow the firmware. The web build copies them into
# firmware_headers.json (next to this file) because the browser can't read the firmware source.
# The copies below are the last fallback.
# ----------------------------------------------------------------------------------------------
HERE = os.path.dirname(os.path.abspath(__file__))
FIRMWARE_SRC = os.path.normpath(os.path.join(HERE, "..", "..", "Code", "MainSoftware", "Main", "src"))
FIRMWARE_JSON = os.path.join(HERE, "firmware_headers.json")
_NAV_COLUMNS_V2 = (
    "t_us,seq,phase,in_flight,flight_state,mach,baro_locked,high_g,high_g_accel_g,"
    "p_dps,q_dps,r_dps,roll_rate_dps,ax_mps2,ay_mps2,az_mps2,"
    "speed_mps,pressure_mbar,qbar_pa,tab_deg,tab_us,roll_test,doublet,"
    "roll_ctrl,roll_angle_deg,roll_cmd_deg,"
    "qw,qx,qy,qz,roll_deg,pitch_deg,yaw_deg,tilt_deg,tilt_az_deg,"
    "north_m,east_m,alt_m,vn_mps,ve_mps,vd_mps,baro_alt_m,"
    "tilt_std_deg,heading_std_deg,alt_std_m,horiz_std_m,"
    "ba_x_mps2,ba_y_mps2,ba_z_mps2,bg_x_dps,bg_y_dps,bg_z_dps,"
    "ekf_load_pct,ekf_max_us,imu_n,baro_n,mag_n,dropped,"
    "imu_temp_c,baro_temp_c,board_temp_c,bus_v,current_ma,power_mw").split(",")
_NAV_COLUMNS_V1 = (
    "t_us,seq,phase,in_flight,flight_state,mach,baro_locked,high_g,high_g_accel_g,"
    "p_dps,q_dps,r_dps,roll_rate_dps,ax_mps2,ay_mps2,az_mps2,"
    "speed_mps,pressure_mbar,qbar_pa,tab_deg,tab_us,roll_test,doublet,"
    "qw,qx,qy,qz,roll_deg,pitch_deg,yaw_deg,tilt_deg,tilt_az_deg,"
    "north_m,east_m,alt_m,vn_mps,ve_mps,vd_mps,baro_alt_m,"
    "tilt_std_deg,heading_std_deg,alt_std_m,horiz_std_m,"
    "ba_x_mps2,ba_y_mps2,ba_z_mps2,bg_x_dps,bg_y_dps,bg_z_dps,"
    "ekf_load_pct,ekf_max_us,imu_n,baro_n,mag_n,dropped").split(",")
_SENSOR_COLUMNS = (
    "t_us,seq,fresh,imu_ax_g,imu_ay_g,imu_az_g,imu_gx_dps,imu_gy_dps,imu_gz_dps,imu_temp_c,"
    "kx_ax_g,kx_ay_g,kx_az_g,mag_x_G,mag_y_G,mag_z_G,baro_mbar,baro_temp_c,baro_alt_m,"
    "tmp117_c,bus_v,current_ma,power_mw").split(",")


def _firmware_files(filename, src_dir):
    """The firmware file `filename` (at the top of src or in a subfolder), then every other .cpp in src."""
    found, others = [], []
    for root, _dirs, files in os.walk(src_dir):
        for f in files:
            if f == filename:
                found.append(os.path.join(root, f))
            elif f.endswith(".cpp"):
                others.append(os.path.join(root, f))
    return found + sorted(others)


def firmware_header(filename, function, src_dir=FIRMWARE_SRC):
    """Column names from logFile.writeHeader({...}) inside `function` of the firmware source.

    Looks in `filename` first, then in every other .cpp under src (files move between folders)."""
    for path in _firmware_files(filename, src_dir):
        try:
            with open(path, encoding="utf-8", errors="replace") as fh:
                src = fh.read()
        except OSError:
            continue
        m = re.search(function + r"\s*\(\s*\)\s*\{.*?writeHeader\s*\(\s*\{(.*?)\}\s*\)", src, re.S)
        if not m:
            continue
        body = re.sub(r"//[^\n]*", "", m.group(1))
        cols = re.findall(r'"([^"]+)"', body)
        if cols:
            return cols
    return None


def firmware_headers():
    """{'nav': [...], 'sensor': [...], 'source': ...} from the firmware source, else the web build's copy."""
    nav = firmware_header("nav_logger.cpp", "writeNavHeader")
    sensor = firmware_header("boot.cpp", "writeCsvHeader")
    if nav or sensor:
        return {"nav": nav, "sensor": sensor, "source": "firmware source"}
    try:
        with open(FIRMWARE_JSON, encoding="utf-8") as fh:
            saved = json.load(fh)
        return {"nav": saved.get("nav"), "sensor": saved.get("sensor"),
                "source": saved.get("source", "firmware source (copied by the web build)")}
    except (OSError, ValueError):
        return {"nav": None, "sensor": None, "source": None}


def afs_column_layouts():
    """[(name, columns, source)] the AFS flight software writes, current firmware first."""
    fw = firmware_headers()
    nav, sensor = fw["nav"], fw["sensor"]
    layouts = [
        ("Nav log (nav_NNN.csv), current firmware", nav or _NAV_COLUMNS_V2,
         f"{fw['source']} nav_logger.cpp" if nav else "built-in copy"),
        ("Sensor log (flight_NNN.csv), current firmware", sensor or _SENSOR_COLUMNS,
         f"{fw['source']} boot.cpp" if sensor else "built-in copy"),
    ]
    for name, cols in (("Nav log, earlier firmware", _NAV_COLUMNS_V2),
                       ("Nav log, early firmware (no roll control / power)", _NAV_COLUMNS_V1),
                       ("Sensor log, earlier firmware", _SENSOR_COLUMNS)):
        if all(cols != c for _n, c, _s in layouts):
            layouts.append((name, cols, "built-in copy"))
    return layouts


# ----------------------------------------------------------------------------------------------
# Small helpers
# ----------------------------------------------------------------------------------------------
def format_name(signature) -> str:
    cols = set(signature)
    if "flight_state" in cols and "alt_m" in cols:
        return "nav"
    if "imu_ax_g" in cols and "baro_mbar" in cols:
        return "sensor"
    return f"{len(cols)} cols"


def unit_of(col: str) -> str:
    for suffix, unit in UNIT_SUFFIXES:
        if col.endswith(suffix):
            return unit
    return ""


# Angle units that wrap around, and their period (for "Unwrap" on a graph)
ANGLE_PERIODS = {"deg": 360.0, "rad": 2 * math.pi}


def is_angle(col: str) -> bool:
    return unit_of(col) in ANGLE_PERIODS


def unwrap_angle(a: np.ndarray, period: float) -> np.ndarray:
    """Remove ±period/2 wrap-around jumps (e.g. +179° -> -179° becomes +181°), so the angle
    accumulates continuously: two full rolls read 720° instead of a sawtooth. NaNs stay NaN."""
    out = a.copy()
    ok = np.isfinite(a)
    if ok.sum() > 1:
        out[ok] = np.unwrap(a[ok], period=period)
    return out


def fmt(v, digits=6) -> str:
    if v is None or (isinstance(v, float) and not math.isfinite(v)):
        return "—"
    return f"{v:.{digits}g}"


def fmt_t(t) -> str:
    return "—" if t is None or not math.isfinite(t) else f"{t:.4f} s"


def safe_name(s):
    """A string usable as a derived-signal name (identifier characters only)."""
    return "".join(ch if ch.isalnum() or ch == "_" else "p" if ch == "." else "_" for ch in s)


def series_label(datasets, key):
    """Legend name of (dataset id, column): just the column, or 'label · column' with several files open."""
    ds = datasets.get(key[0])
    if ds is None:
        return key[1]
    return key[1] if len(datasets) <= 1 else f"{ds.label} · {key[1]}"


def export_groups(ds, user_groups=None):
    """Export column groups offered for ds: [(name, tooltip, [columns present], user_defined)].

    Built-in groups (EXPORT_GROUPS) with at least one column in the file, "Derived" when the file has
    derived signals, then the user's saved groups {name: [columns]}.
    """
    cols = list(ds.df.columns)
    out = []
    for name, tip, pats in EXPORT_GROUPS:
        hit = [c for c in cols if any(fnmatch.fnmatchcase(c, p) for p in pats)]
        if hit:
            out.append((name, tip, hit, False))
    derived = [c for c in cols if c not in ds.base_columns]
    if derived:
        out.append(("Derived", "Columns you added with Data ▸ derived columns", derived, False))
    for name, gcols in (user_groups or {}).items():
        wanted = set(gcols)
        hit = [c for c in cols if c in wanted]
        if hit:
            out.append((name, "Your saved group (right-click to delete):\n" + ", ".join(hit), hit, True))
    return out


def preset_columns(ds, max_graphs=None):
    """[(title, [columns present])] of the graph presets the file has, in order."""
    out = []
    for title, cols in PRESETS:
        present = [c for c in cols if c in ds.df]
        if present:
            out.append((title, present))
            if max_graphs and len(out) >= max_graphs:
                break
    return out
