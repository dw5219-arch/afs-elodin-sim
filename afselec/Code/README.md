# Code

| Folder | What it is | Docs |
|---|---|---|
| [`MainSoftware/Main`](MainSoftware/Main) | **The flight software** for the Version 2 board: sensors, navigation EKF, flight states, SD logging, roll test and roll control | [README](MainSoftware/Main/README.md) |
| [`MainSoftware/Main/lib`](MainSoftware/Main/lib) | Drivers (ICM45686, KX134, MMC5983MA, MS5611, TMP117, INA219, SD card, RFM95W), FreeRTOS wrappers and the EKF | [README](MainSoftware/Main/lib/README.md) |
| [`MainSoftware/Main/sim`](MainSoftware/Main/sim) | navsim: replays a flight log through the flight software on the PC | [README](MainSoftware/Main/sim/README.md) |
| [`MainSoftware/BaseHelloWorld`](MainSoftware/BaseHelloWorld) | A minimal Pico SDK project with the custom board definition. Start here for a new standalone test program. | |
| [`GroundStation`](GroundStation) | Firmware for a Pico 2 + RFM95W that receives the flight computer's telemetry | [README](GroundStation/README.md) |
| [`../GroundStationDisplay`](../GroundStationDisplay) | Python dashboard for that telemetry (in the repository root) | [README](../GroundStationDisplay/README.md) |
| [`old`](old) | Early Arduino `.ino` tests of the IMU, barometer and SPI from before the Pico SDK firmware. Archive only; nothing uses it. | |

Every Pico project here is opened on its own in VS Code (File → Open Folder on that project's folder) with the Raspberry Pi Pico extension.
