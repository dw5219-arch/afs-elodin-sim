# config.py - Settings and the shared state between the serial thread and the GUI.
import threading
import time

# --- CONSTANTS ---
BAUD_RATE = 115200            # the Pico's USB serial ignores this, but pyserial needs a value
MAX_HISTORY_SEC = 1800        # keep this much telemetry in memory (also what "Save Flight" exports)
LINK_LOST_SEC = 1.0           # status turns red after this long without a packet
AUTO_LOG = True               # write every received line to logs/ as soon as a port is connected
TIME_WINDOWS = ["Show All Data", "5 seconds", "10 seconds", "30 seconds", "60 seconds", "120 seconds", "300 seconds"]

# Flight state numbers from the flight computer (lib/Telemetry/TelemetryPacket.h)
FLIGHT_STATES = {0: "LAUNCHPAD", 1: "POWERED ASCENT", 2: "CRUISING", 3: "DESCENT", 4: "LANDED"}

# --- SERIAL CONNECTION POINTERS ---
SERIAL_PORT = None
ser = None
is_stream_paused = False
log_file = None
log_path = ""

# --- TIMELINE ANCHORS ---
start_time = time.time()      # PC time when connected (used if the packets carry no "t")
launch_time = None            # flight time (s) of launch; the time axis becomes T+ seconds
selected_window = 0.0         # seconds shown, 0 = everything
last_packet_unix = 0.0

# Serial thread writes, GUI thread reads: every access to the data goes through this lock
lock = threading.Lock()

# --- TELEMETRY STORAGE MATRICES ---
# Keys are the field names printed by the ground station ("x:1.23,y:4.56,..."), plus "time"
PLOT_KEYS = ["x", "y", "z", "alt", "vx", "vy", "vz", "ax", "ay", "az", "roll", "pitch", "yaw",
             "state", "nav", "highg", "baro_off", "roll_test", "sd_ok", "rssi", "snr", "lost", "rate"]
data_history = {k: [] for k in ["time", "t"] + PLOT_KEYS}

latest = {k: None for k in ["t"] + PLOT_KEYS}   # newest packet, for the status panel and inspector
packets_received = 0
messages = []                 # "#" info lines from the ground station and app events, newest last
MAX_MESSAGES = 200
