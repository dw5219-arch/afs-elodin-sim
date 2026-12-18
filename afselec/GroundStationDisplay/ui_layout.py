# ui_layout.py - Window layout: control deck, status, plots, latest-packet inspector, messages.
import dearpygui.dearpygui as dpg

import config
import ui_callbacks

GREY = [160, 160, 160]
CYAN = [0, 255, 255]
GOLD = [255, 200, 0]

# Plot grid: (title, y label, [(series key, legend label), ...])
PLOTS = [
    ("Position (N, E, D)", "m",        [("x", "X (north)"), ("y", "Y (east)"), ("z", "Z (down)")]),
    ("Velocity (N, E, D)", "m/s",      [("vx", "Vx"), ("vy", "Vy"), ("vz", "Vz")]),
    ("Altitude",           "m",        [("alt", "Altitude")]),
    ("Acceleration (IMU)", "g",        [("ax", "Ax"), ("ay", "Ay"), ("az", "Az")]),
    ("Attitude Angles",    "deg",      [("roll", "Roll"), ("pitch", "Pitch"), ("yaw", "Yaw")]),
    ("Radio Link",         "dBm / dB", [("rssi", "RSSI"), ("snr", "SNR")]),
]

# Status flags shown as indicator lamps: (key, label)
FLAGS = [("nav", "NAV"), ("highg", "HIGH-G"), ("baro_off", "BARO OFF"), ("roll_test", "ROLL TEST"), ("sd_ok", "SD LOG")]


def setup_themes():
    def button_theme(base, hover, active):
        with dpg.theme() as t:
            with dpg.theme_component(dpg.mvAll):
                dpg.add_theme_color(dpg.mvThemeCol_Button, base)
                dpg.add_theme_color(dpg.mvThemeCol_ButtonHovered, hover)
                dpg.add_theme_color(dpg.mvThemeCol_ButtonActive, active)
        return t

    red_theme = button_theme([180, 50, 50], [220, 60, 60], [140, 40, 40])
    green_theme = button_theme([40, 140, 60], [40, 140, 60], [40, 140, 60])
    grey_theme = button_theme([70, 70, 70], [70, 70, 70], [70, 70, 70])
    return red_theme, green_theme, grey_theme


def _value(label, tag, color=CYAN):
    with dpg.group(horizontal=True):
        dpg.add_text(label, color=GREY)
        dpg.add_text("-", tag=tag, color=color)


def build_gui_layout(red_theme, grey_theme):
    with dpg.window(tag="main_window", label="AFS Ground Station", no_close=True, no_move=True, no_resize=True):

        # --- CONTROL DECK TOP BLOCK ---
        with dpg.group(horizontal=True):
            with dpg.child_window(width=470, height=105):
                with dpg.group(horizontal=True):
                    dpg.add_text("Dashboard View:")
                    dpg.add_text(" [STREAM PAUSED]", tag="txt_pause_indicator", color=[255, 50, 50], show=False)
                    dpg.add_spacer(width=20)
                    dpg.add_text("Port: UNINITIALIZED", tag="txt_active_port", color=GOLD)
                with dpg.group(horizontal=True):
                    with dpg.group():
                        with dpg.group(horizontal=True):
                            dpg.add_combo(items=config.TIME_WINDOWS, default_value=config.TIME_WINDOWS[0],
                                          width=120, callback=ui_callbacks.dropdown_filter_cb)
                            reset_btn = dpg.add_button(label="Reset", width=55, callback=ui_callbacks.reset_data_cb)
                            dpg.bind_item_theme(reset_btn, red_theme)
                        with dpg.group(horizontal=True):
                            dpg.add_button(label="Pause Stream", tag="btn_pause_stream", width=95,
                                           callback=ui_callbacks.toggle_stream_pause_cb)
                            dpg.add_button(label="Save Flight", width=85, callback=ui_callbacks.export_flight_csv_cb)
                    dpg.add_spacer(width=20)
                    dpg.add_button(label="Change Port", width=100, height=35,
                                   callback=ui_callbacks.open_change_port_modal_cb)

            with dpg.child_window(width=520, height=105):
                with dpg.group(horizontal=True):
                    dpg.add_text("Flight State:", color=GREY)
                    dpg.add_text("NO DATA", tag="txt_state", color=[0, 255, 0])
                    dpg.add_spacer(width=15)
                    dpg.add_text("T+", color=GREY)
                    dpg.add_text("-", tag="txt_tplus", color=GOLD)
                dpg.add_spacer(height=4)
                with dpg.group(horizontal=True):
                    for key, label in FLAGS:
                        b = dpg.add_button(label=label, tag=f"flag_{key}", width=88, height=26)
                        dpg.bind_item_theme(b, grey_theme)
                dpg.add_text("", tag="txt_flags_hint", color=GREY)

            with dpg.child_window(width=-1, height=105):
                with dpg.group(horizontal=True):
                    with dpg.group():
                        dpg.add_text("LINK: NO DATA", tag="txt_link", color=[255, 50, 50])
                        _value("RSSI: ", "txt_rssi", [0, 200, 255])
                        _value("SNR:  ", "txt_snr", GOLD)
                    dpg.add_spacer(width=30)
                    with dpg.group():
                        _value("Packets/s:", "txt_rate")
                        _value("Lost:     ", "txt_lost")
                        _value("Received: ", "txt_received")

        dpg.add_separator()

        # --- PLOT GRID (2 x 3) ---
        with dpg.subplots(2, 3, width=-1, height=-150, tag="plot_grid"):
            for i, (title, ylabel, series) in enumerate(PLOTS):
                with dpg.plot(label=title):
                    dpg.add_plot_legend()
                    dpg.add_plot_axis(dpg.mvXAxis, label="Flight time (s)", tag=f"x_axis_{i}")
                    with dpg.plot_axis(dpg.mvYAxis, label=ylabel, tag=f"y_axis_{i}"):
                        for key, label in series:
                            dpg.add_line_series([], [], label=label, tag=f"series_{key}")

        dpg.add_separator()

        # --- LOWER ROW: latest packet inspector + messages ---
        with dpg.group(horizontal=True):
            with dpg.child_window(width=900, height=-1):
                dpg.add_text("LATEST TELEMETRY PACKET", color=GOLD)
                with dpg.group(horizontal=True):
                    columns = [
                        [("X:", "x", "m"), ("Y:", "y", "m"), ("Z:", "z", "m")],
                        [("Vx:", "vx", "m/s"), ("Vy:", "vy", "m/s"), ("Vz:", "vz", "m/s")],
                        [("Ax:", "ax", "g"), ("Ay:", "ay", "g"), ("Az:", "az", "g")],
                        [("Roll: ", "roll", "deg"), ("Pitch:", "pitch", "deg"), ("Yaw:  ", "yaw", "deg")],
                        [("Altitude:", "alt", "m"), ("Speed:   ", "speed", "m/s"), ("Time:    ", "t", "s")],
                    ]
                    for col in columns:
                        with dpg.group():
                            for label, key, unit in col:
                                with dpg.group(horizontal=True):
                                    dpg.add_text(label, color=GREY)
                                    dpg.add_text("-", tag=f"btm_{key}", color=GOLD if key == "alt" else CYAN)
                                    dpg.add_text(unit, color=GREY)
                        dpg.add_spacer(width=25)
            with dpg.child_window(width=-1, height=-1, tag="msg_window"):
                dpg.add_text("MESSAGES", color=GOLD)
                dpg.add_text("", tag="txt_messages", wrap=0)


def build_modals():
    ports = ui_callbacks._port_items()
    with dpg.window(label="Connect to the Ground Station", modal=True, tag="port_select_modal", width=460,
                    height=170, pos=(460, 300), no_close=True, no_resize=True):
        dpg.add_text("Select the ground station Pico's serial port:", color=GOLD)
        dpg.add_spacer(height=5)
        dpg.add_combo(items=ports, default_value=ports[0], tag="com_dropdown", width=420)
        dpg.add_spacer(height=8)
        with dpg.group(horizontal=True):
            dpg.add_button(label="Connect", width=140, callback=ui_callbacks.connect_port_cb)
            dpg.add_button(label="Rescan Ports", width=120, callback=ui_callbacks.rescan_ports_cb)
        dpg.add_spacer(height=5)
        dpg.add_text("", tag="popup_error_msg", color=[255, 50, 50])
