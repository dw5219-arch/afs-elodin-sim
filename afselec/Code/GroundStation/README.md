# Ground station

A Raspberry Pi Pico 2 with an RFM95W radio. It receives the flight computer's telemetry and prints one serial-plotter line per packet over USB.

## Wiring

| RFM95W | Pico 2 GPIO |
|---|---|
| CS | 13 |
| RST | 21 |
| G0 (DIO0) | 20 |
| MISO | 12 |
| MOSI | 15 |
| SCK | 14 |
| VIN / 3.3V | 3V3 |
| GND | GND |

The pins are set in `config.h`. The SPI bus runs on PIO, so any pins work.

## Build and upload

This works the same way as the flight software:

1. Open the `GroundStation` folder by itself in VS Code (File → Open Folder), with the Raspberry Pi Pico extension installed. The extension configures the project the first time.
2. Edit `config.h` or `main.cpp`.
3. Plug the Pico 2 into USB and press **Run** in the status bar, or run the task *Run Project*. This builds the code and uploads it.

The firmware includes the USB reset interface. Once this code is on the Pico, Run reboots it into upload mode by itself, so you don't need to hold BOOTSEL.

The very first upload is different, or any time the Pico doesn't respond: hold BOOTSEL while plugging it in, then press Run.

If you use a debug probe, the *Flash* task programs over SWD instead, like the flight computer.

`build/` is created by the build and ignored by git.

## Radio settings must match

The radio settings in `config.h` must equal the `RADIO_*` settings in `MainSoftware/Main/config.h`: frequency, spreading factor, bandwidth, coding rate, preamble, sync word and CRC. If they don't match, nothing is received.

The radio driver (`lib/RFM95W`) and the packet format (`lib/Telemetry/TelemetryPacket.h`) are both taken from the flight software folder, so the two ends always agree on the packet layout.

## Output

The output is one line per packet on the Pico's USB serial port. Any baud rate works.

| Plotter | Setting |
|---|---|
| Arduino IDE 2 or VS Code Serial Plotter | `PLOT_TELEPLOT = false`, giving `x:1.23,y:4.56,...` |
| Teleplot | `PLOT_TELEPLOT = true` |

Lines starting with `#` are information, not data. They cover start-up, link up/lost and flight state changes. Turn them off with `PRINT_INFO = false`.

Each `PLOT_*` switch in `config.h` turns a group of traces on or off:

| Group | Traces | Units |
|---|---|---|
| Time | `t` | s, flight computer clock (since navigation started) |
| Position | `x`, `y`, `z`, `alt` | m (north, east, down from the pad; altitude up) |
| Velocity | `vx`, `vy`, `vz` | m/s (north, east, down) |
| Acceleration | `ax`, `ay`, `az` | g, flight computer's IMU axes |
| Angles | `roll`, `pitch`, `yaw` | deg, EKF rocket angles |
| Status | `state` | 0 launchpad, 1 powered ascent, 2 cruising, 3 descent, 4 landed |
| | `nav` | 1 = aligned and navigating |
| | `highg` | 1 = KX134 high-g accelerometer in use |
| | `baro_off` | 1 = barometer locked out (transonic) |
| | `roll_test` | 1 = roll test running |
| | `sd_ok` | 1 = SD log open, no write errors |
| Link | `rssi`, `snr` | dBm, dB |
| | `lost` | packets missed so far (sequence gaps) |
| | `rate` | packets per second |

Position, velocity, angles and altitude come from the EKF. Acceleration is the bias-corrected accelerometer reading, with the KX134 blended in at high g.

The on-board LED toggles on every good packet. While the radio isn't found, it blinks once per second.

## Packet

43 bytes, defined in `lib/Telemetry/TelemetryPacket.h`:

| Field | Scale |
|---|---|
| Magic, version | |
| Sequence number | |
| Time | ms |
| Status byte | |
| Position N, E, D and altitude | int32, cm |
| Velocity | int16, 0.1 m/s |
| Acceleration | int16, 0.01 g |
| Angles | int16, 0.01 deg |

With the default SF7 at 250 kHz, a packet takes about 44 ms on air, so roughly 23 packets per second. The rate table is next to `RADIO_SF` in the flight `config.h`.
