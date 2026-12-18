# serial_worker.py - Reads the ground station's serial lines in a background thread.
#
# The ground station (Code/GroundStation) prints one line per packet:
#   Arduino style:  t:12.345,x:1.23,y:4.56,...,rssi:-80.0,snr:9.5,lost:0,rate:23.0
#   Teleplot style: one ">name:value" per line (collected until a name repeats)
# and information lines starting with '#'.
import time
import config

_teleplot_pending = {}


def add_message(text):
    stamp = time.strftime("%H:%M:%S")
    with config.lock:
        config.messages.append(f"[{stamp}] {text}")
        del config.messages[:-config.MAX_MESSAGES]


def _parse_fields(line):
    fields = {}
    for part in line.split(','):
        name, sep, value = part.partition(':')
        if not sep:
            continue
        try:
            fields[name.strip()] = float(value)
        except ValueError:
            pass
    return fields


def _store_packet(fields):
    if config.is_stream_paused or not fields:
        return
    now = time.time()
    with config.lock:
        # Launch = first packet that is past LAUNCHPAD: the time axis switches to T+ seconds
        state = fields.get("state")
        if config.launch_time is None and state is not None and state >= 1 and "t" in fields:
            config.launch_time = fields["t"]
            config.messages.append(f"[{time.strftime('%H:%M:%S')}] LAUNCH detected at flight time {fields['t']:.2f} s")
            # Move the pad data onto the same T+ axis (negative times = before launch)
            hist = config.data_history
            hist["time"] = [tf - config.launch_time if tf == tf else tr
                            for tf, tr in zip(hist["t"], hist["time"])]

        # Time axis: flight computer clock if available, else PC time since connecting
        if "t" in fields:
            ts = fields["t"] - (config.launch_time or 0.0)
        else:
            ts = now - config.start_time

        config.data_history["time"].append(ts)
        for k in ["t"] + config.PLOT_KEYS:
            v = fields.get(k)
            config.data_history[k].append(v if v is not None else float("nan"))
            if v is not None:
                config.latest[k] = v
        config.packets_received += 1
        config.last_packet_unix = now

        # Drop data older than MAX_HISTORY_SEC
        times = config.data_history["time"]
        drop = 0
        while drop < len(times) and ts - times[drop] > config.MAX_HISTORY_SEC:
            drop += 1
        if drop:
            for k in config.data_history:
                del config.data_history[k][:drop]


def _handle_line(line):
    log = config.log_file
    if log:
        try:
            log.write(f"{time.time():.3f},{line}\n")
        except ValueError:   # closed by "Change Port" in the meantime
            pass

    if line.startswith('#'):
        add_message(line.lstrip('# ').strip())
        return

    if line.startswith('>'):   # Teleplot: one field per line
        fields = _parse_fields(line[1:])
        for name in fields:
            if name in _teleplot_pending:
                _store_packet(dict(_teleplot_pending))
                _teleplot_pending.clear()
        _teleplot_pending.update(fields)
        return

    _store_packet(_parse_fields(line))


def serial_read_thread():
    while True:
        if config.ser is None or not config.ser.is_open:
            time.sleep(0.2)
            continue
        try:
            raw = config.ser.readline()
            if not raw:
                continue
            line = raw.decode('utf-8', errors='ignore').strip()
            if line:
                _handle_line(line)
        except Exception as e:   # unplugged, port closed by "Change Port", ...
            add_message(f"Serial error: {e}")
            try:
                config.ser.close()
            except Exception:
                pass
            config.ser = None
            time.sleep(0.5)
