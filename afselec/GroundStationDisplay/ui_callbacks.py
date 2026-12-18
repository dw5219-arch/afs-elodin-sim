# ui_callbacks.py - Button / dropdown actions.
import csv
import math
import os
import time
import tkinter as tk
from tkinter import filedialog

import dearpygui.dearpygui as dpg
import serial
import serial.tools.list_ports

import config
from serial_worker import add_message

HERE = os.path.dirname(os.path.abspath(__file__))


def _port_items():
    ports = [f"{p.device}  {p.description}" for p in serial.tools.list_ports.comports()]
    return ports or ["No COM Ports Detected"]


def _close_log():
    if config.log_file:
        config.log_file.close()
        config.log_file = None


def connect_port_cb():
    selected = dpg.get_value("com_dropdown")
    if not selected or selected == "No COM Ports Detected":
        dpg.set_value("popup_error_msg", "Please select a valid port.")
        return
    config.SERIAL_PORT = selected.split()[0]
    try:
        config.ser = serial.Serial(config.SERIAL_PORT, config.BAUD_RATE, timeout=0.1)
    except Exception as e:
        dpg.set_value("popup_error_msg", f"Connection failed: {e}")
        return

    config.start_time = time.time()
    if config.AUTO_LOG:
        os.makedirs(os.path.join(HERE, "logs"), exist_ok=True)
        config.log_path = os.path.join(HERE, "logs", time.strftime("telemetry_%Y-%m-%d_%H-%M-%S.txt"))
        config.log_file = open(config.log_path, "w", buffering=1)
        config.log_file.write("pc_time_s,line\n")
        add_message(f"Logging every line to {os.path.relpath(config.log_path, HERE)}")
    add_message(f"Connected to {config.SERIAL_PORT}")
    dpg.set_value("txt_active_port", f"Port: {config.SERIAL_PORT}")
    dpg.configure_item("port_select_modal", show=False)


def open_change_port_modal_cb():
    if config.ser and config.ser.is_open:
        config.ser.close()
    config.ser = None
    _close_log()
    dpg.set_value("txt_active_port", "Port: DISCONNECTED")
    rescan_ports_cb()
    dpg.configure_item("port_select_modal", show=True)


def rescan_ports_cb():
    ports = _port_items()
    dpg.configure_item("com_dropdown", items=ports, default_value=ports[0])
    dpg.set_value("popup_error_msg", "")


def reset_data_cb():
    with config.lock:
        config.start_time = time.time()
        config.launch_time = None
        for k in config.data_history:
            config.data_history[k].clear()
        for k in config.latest:
            config.latest[k] = None
        config.packets_received = 0
    add_message("Plots cleared, launch time reset")


def toggle_stream_pause_cb():
    config.is_stream_paused = not config.is_stream_paused
    dpg.configure_item("btn_pause_stream", label="Resume Stream" if config.is_stream_paused else "Pause Stream")
    dpg.configure_item("txt_pause_indicator", show=config.is_stream_paused)


def export_flight_csv_cb():
    with config.lock:
        snapshot = {k: list(v) for k, v in config.data_history.items()}
    if not snapshot["time"]:
        add_message("Save aborted: no telemetry yet")
        return

    root = tk.Tk()
    root.withdraw()
    root.attributes("-topmost", True)
    path = filedialog.asksaveasfilename(
        title="Save flight telemetry",
        initialfile=time.strftime("flight_telemetry_%Y-%m-%d_%H-%M-%S.csv"),
        defaultextension=".csv",
        filetypes=[("CSV", "*.csv"), ("All files", "*.*")])
    root.destroy()
    if not path:
        return

    keys = ["time", "t"] + config.PLOT_KEYS
    try:
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["time_rel_s", "flight_time_s"] + config.PLOT_KEYS)
            for i in range(len(snapshot["time"])):
                w.writerow(["" if (isinstance(snapshot[k][i], float) and math.isnan(snapshot[k][i]))
                            else snapshot[k][i] for k in keys])
        add_message(f"Saved {len(snapshot['time'])} packets to {path}")
    except Exception as e:
        add_message(f"Save failed: {e}")


def dropdown_filter_cb(sender, app_data):
    config.selected_window = 0.0 if app_data == "Show All Data" else float(app_data.split()[0])


def apply_padded_autoscale(axis_id, series):
    values = [v for s in series for v in s if not math.isnan(v)]
    if not values:
        dpg.set_axis_limits(axis_id, 0.0, 1.0)
        return
    lo, hi = min(values), max(values)
    span = hi - lo
    pad = (1.0 if lo == 0 else abs(lo) * 0.1) if span == 0 else span * 0.1
    dpg.set_axis_limits(axis_id, lo - pad, hi + pad)


def resize_viewport_cb():
    dpg.configure_item("main_window", width=dpg.get_viewport_width() - 16,
                       height=dpg.get_viewport_height() - 38)
