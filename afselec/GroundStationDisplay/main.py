# main.py - AFS ground station display: live plots of the flight computer's radio telemetry.
#
# Plug in the ground station Pico (Code/GroundStation), run this, pick its COM port.
import math
import threading
import time

import dearpygui.dearpygui as dpg

import config
import serial_worker
import ui_callbacks
import ui_layout

MAX_PLOT_POINTS = 4000   # longer windows are decimated so the GUI stays smooth


def _fmt(v, decimals=2):
    return "-" if v is None or (isinstance(v, float) and math.isnan(v)) else f"{v:.{decimals}f}"


def update_gui_frame(red_theme, green_theme, grey_theme):
    if not dpg.is_dearpygui_running():
        return

    with config.lock:
        latest = dict(config.latest)
        received = config.packets_received
        last_unix = config.last_packet_unix
        launch = config.launch_time
        messages = list(config.messages[-12:])
        times = config.data_history["time"]
        if times:
            cutoff = times[-1] - config.selected_window if config.selected_window else -math.inf
            start = next((i for i, t in enumerate(times) if t >= cutoff), 0) if config.selected_window else 0
            step = max(1, (len(times) - start) // MAX_PLOT_POINTS)
            t_slice = times[start::step]
            series = {k: config.data_history[k][start::step] for k in config.PLOT_KEYS}
        else:
            t_slice, series = [], {}

    # --- Status panel ---
    state = latest.get("state")
    dpg.set_value("txt_state", config.FLIGHT_STATES.get(int(state), f"UNKNOWN ({state})") if state is not None else "NO DATA")
    tflight = latest.get("t")
    dpg.set_value("txt_tplus", _fmt(tflight - launch, 1) + " s" if (tflight is not None and launch is not None) else "-")
    for key, _ in ui_layout.FLAGS:
        v = latest.get(key)
        if v is None:
            theme = grey_theme
        elif key == "baro_off":                      # a warning when on
            theme = red_theme if v >= 0.5 else grey_theme
        elif key == "sd_ok":                         # a warning when off
            theme = green_theme if v >= 0.5 else red_theme
        else:
            theme = green_theme if v >= 0.5 else grey_theme
        dpg.bind_item_theme(f"flag_{key}", theme)
    if latest.get("nav") is not None and latest.get("nav") < 0.5:
        dpg.set_value("txt_flags_hint", "Aligning: keep the rocket still")
    else:
        dpg.set_value("txt_flags_hint", "")

    age = time.time() - last_unix if received else None
    if age is None:
        dpg.set_value("txt_link", "LINK: NO DATA")
        dpg.configure_item("txt_link", color=[255, 50, 50])
    elif age > config.LINK_LOST_SEC:
        dpg.set_value("txt_link", f"LINK LOST ({age:.0f} s)")
        dpg.configure_item("txt_link", color=[255, 50, 50])
    else:
        dpg.set_value("txt_link", "LINK OK")
        dpg.configure_item("txt_link", color=[0, 255, 0])
    dpg.set_value("txt_rssi", _fmt(latest.get("rssi"), 1) + " dBm")
    dpg.set_value("txt_snr", _fmt(latest.get("snr"), 1) + " dB")
    dpg.set_value("txt_rate", _fmt(latest.get("rate"), 1))
    dpg.set_value("txt_lost", _fmt(latest.get("lost"), 0))
    dpg.set_value("txt_received", str(received))

    # --- Inspector ---
    for key in ["x", "y", "z", "vx", "vy", "vz", "ax", "ay", "az", "roll", "pitch", "yaw", "alt"]:
        dpg.set_value(f"btm_{key}", _fmt(latest.get(key)))
    vs = [latest.get(k) for k in ("vx", "vy", "vz")]
    dpg.set_value("btm_speed", _fmt(math.sqrt(sum(v * v for v in vs))) if None not in vs else "-")
    dpg.set_value("btm_t", _fmt(tflight, 2))
    dpg.set_value("txt_messages", "\n".join(reversed(messages)))

    # --- Plots ---
    if not t_slice:
        return
    x_label = "Time relative to launch (s)" if launch is not None else "Flight computer time (s)"
    for i, (_, _, plot_series) in enumerate(ui_layout.PLOTS):
        for key, _ in plot_series:
            dpg.set_value(f"series_{key}", [t_slice, series[key]])
        dpg.set_axis_limits(f"x_axis_{i}", t_slice[0], t_slice[-1] if t_slice[-1] > t_slice[0] else t_slice[0] + 1)
        dpg.configure_item(f"x_axis_{i}", label=x_label)
        ui_callbacks.apply_padded_autoscale(f"y_axis_{i}", [series[k] for k, _ in plot_series])


def main():
    dpg.create_context()
    red_theme, green_theme, grey_theme = ui_layout.setup_themes()
    ui_layout.build_gui_layout(red_theme, grey_theme)
    ui_layout.build_modals()

    threading.Thread(target=serial_worker.serial_read_thread, daemon=True).start()

    dpg.create_viewport(title="AFS Ground Station", width=1400, height=880)
    dpg.set_viewport_resize_callback(ui_callbacks.resize_viewport_cb)
    dpg.setup_dearpygui()
    dpg.show_viewport()
    dpg.maximize_viewport()
    ui_callbacks.resize_viewport_cb()

    while dpg.is_dearpygui_running():
        update_gui_frame(red_theme, green_theme, grey_theme)
        dpg.render_dearpygui_frame()

    dpg.destroy_context()
    if config.ser and config.ser.is_open:
        config.ser.close()
    if config.log_file:
        config.log_file.close()


if __name__ == "__main__":
    main()
