# Version 2 flight computer PCB

The current AFS flight computer board, designed in KiCad. The flight software in [`Code/MainSoftware/Main`](../Code/MainSoftware/Main/README.md) runs on this board. Its pin assignments are in [`include/board_pins.h`](../Code/MainSoftware/Main/include/board_pins.h).

## On the board

- **RP2350B** microcontroller with 16 MB QSPI flash (board definition `rp2350b_16mb`)
- **Sensor SPI bus (spi0, GPIO 16–19):**
  - ICM-45686 IMU
  - KX134 high-g accelerometer
  - MMC5983MA magnetometer
  - MS5611 barometer
  - an extra chip select
- **I2C:** TMP117 temperature sensor, INA219 current/power monitor
- **microSD card** on its own SPI bus (spi1, GPIO 28–31) with card detect
- **8 PWM servo outputs** (PWM1–PWM8)
- **4 indicator LEDs** on GPIO 0–3: blue, red, yellow, green
- **RFM95W LoRa radio connection** on GPIO 0–3, 10 and 11, shared with the LEDs
- **UART0** console on GPIO 12/13

## Files

| File / folder | Contents |
|---|---|
| `Version2.kicad_pro` | The KiCad project. Open this one. |
| `Version2.kicad_sch` | Schematic |
| `Version2.kicad_pcb` | PCB layout |
| `production/` | Files for ordering from JLCPCB, made by the Fabrication Toolkit plugin (settings in `fabrication-toolkit-options.json`): `Version2.zip` (Gerbers + drill), `bom.csv`, `positions.csv` (pick and place), `designators.csv`, `netlist.ipc` |
| `JLCImport.pretty/`, `JLCImport.3dshapes/` | Footprints and 3D models imported from the JLCPCB/LCSC parts library |
| `bom/` | Bill of materials output |
| `Version2-backups/` | KiCad's automatic backups |
| `fp-info-cache`, `*.kicad_prl`, `_autosave-*`, `~*.lck` | KiCad's own cache, local settings, autosave and lock files. They are not part of the design. Don't commit the lock files. |

## Ordering

Regenerate `production/` with the Fabrication Toolkit (PCB editor → toolbar button) after any change. Then upload `Version2.zip`, `bom.csv` and `positions.csv` to JLCPCB for fabrication and assembly.
