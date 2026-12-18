# RFM95W

Driver for the HopeRF RFM95W LoRa radio module (Semtech SX1276), for the Pico SDK on RP2040 and RP2350. It implements LoRa mode only, with explicit headers and payloads of up to 255 bytes.

## Wiring on this board

| RFM95W | GPIO | Shared with |
|---|---|---|
| MOSI | 0 | blue LED |
| NSS (CS) | 1 | red LED |
| SCK | 2 | yellow LED |
| MISO | 3 | green LED |
| DIO0 (G0) | 10 | external I2C SDA |
| RESET | 11 | external I2C SCL |

### Why the SPI bus runs on PIO

The RP2350's hardware SPI pins are fixed. GP0 can only be SPI0 RX (MISO) and GP3 only TX (MOSI), so this wiring can't use hardware SPI. spi0 also carries the onboard sensors.

The driver runs mode-0 SPI on a PIO state machine, which works with any pins. It claims a free state machine and program space by itself, using 2 instructions, and needs no pioasm build step.

### Conflicts with other features

- **LEDs.** While `RADIO_ENABLED` is set in `config.h`, the LED functions do nothing, because GPIO 0–3 belong to the radio.
- **External I2C.** The external I2C connector can't be used at the same time.

## Use

```cpp
RFM95W radio(RADIO_CS, RADIO_SCK, RADIO_MOSI, RADIO_MISO, RADIO_RST, RADIO_DIO0);

// Settings may be set before begin(). They are stored, then applied by begin().
radio.setFrequency(915'000'000);
radio.setSpreadingFactor(9);
radio.setBandwidth(RFM95W::Bandwidth::BW125k);
radio.setTxPower(17);
radio.begin();                           // false if RegVersion != 0x12

// Blocking send
radio.send(buf, len);

// Non-blocking send
radio.startSend(buf, len);
// ... later:
if (radio.txDone()) { /* the chip is back in standby */ }

// Receive
radio.startReceive();                    // continuous receive
if (radio.available()) {
    int n = radio.readPacket(buf, sizeof buf);   // -1 = CRC error, dropped
    float rssi = radio.packetRssi(), snr = radio.packetSnr();
}
```

`available()` and `txDone()` check the DIO0 pin first and only read a register when DIO0 is high. Polling them is therefore cheap. DIO0 can also be used as a GPIO interrupt.

The driver isn't thread-safe. Use it from one task at a time.

## Settings

| Method | Range | Default | Notes |
|---|---|---|---|
| `setFrequency(hz)` | 137–1020 MHz | 915 MHz | RFM95W band: 868 or 915 MHz. Bands below 525 MHz switch the register set automatically. |
| `setTxPower(dbm)` | 2–17, 20 | 17 | PA_BOOST. 20 dBm turns on high-power mode, which is limited to a 1% duty cycle. The over-current limit is set to match. |
| `setSpreadingFactor(sf)` | 6–12 | 9 | Each step up roughly doubles the time on air and adds about 2.5 dB of range. SF6 needs implicit headers, which aren't supported. |
| `setBandwidth(bw)` | 7.8–500 kHz | 125 kHz | Datasheet errata 2.1 is applied at 500 kHz. |
| `setCodingRate(5..8)` | 4/5–4/8 | 4/5 | |
| `setPreambleLength(n)` | 6–65535 | 8 | |
| `setSyncWord(sw)` | byte | 0x12 | 0x34 is LoRaWAN. Both ends must match. |
| `setCrc(on)` | | on | |
| `setOcp(mA)` | 45–240 | set by `setTxPower` | |

Low data rate optimisation is switched on automatically when a symbol lasts longer than 16 ms, for example at SF11 or SF12 with 125 kHz.

`timeOnAirUs(len)` returns the packet duration for the current settings, using the formula in the SX1276 datasheet. For example, a 32-byte packet takes:

| Settings | Time on air |
|---|---|
| SF7, 125 kHz | ~72 ms |
| SF9, 125 kHz | ~247 ms |

## Bench test

```cpp
bool RFM95W_test(RFM95W& radio, bool verbose = false, bool transmit = true);
```

The test checks:
- the chip ID;
- every setting reads back as written;
- 64 bytes of a pattern written into the FIFO read back intact, which tests SPI in both directions;
- the sleep, standby and receive modes;
- the channel RSSI is plausible.

With `transmit`, it also sends one 12-byte packet at 2 dBm and checks:
- TxDone on both the register and the DIO0 pin;
- the measured duration against `timeOnAirUs`.

Keep an antenna or a 50 Ω load connected before transmitting. The test leaves its own settings in the radio, so apply yours and call `begin()` afterwards. `startSensorsMaxRate()` already does this.
