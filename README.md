# PSU CAN controller (Huawei R4850G2 / Emerson R48-2000e)

A standalone controller for 48 V telecom rectifiers, built on an ESP32-C3 SuperMini and an MCP2515 CAN module. Rotate the encoder to set the output voltage and current limit; the supply follows over CAN. No PC needed.

Used to charge a 16S LiFePO4 battery behind a BMS, with an ideal diode (MOSFET) on the PSU output.

## Features

- Set voltage and current limit with a rotary encoder
- Huawei R4850G2: idle screen shows the **measured** output voltage and current
- Short click: switch between voltage and current editing
- Long press: save to ESP32 flash and, only if a PSU answers on CAN, to the PSU (offline values)
- Double click: output ON/OFF (the OFF state is not saved; the output is ON at boot)
- Blinking `NC` when no CAN frame has been seen for 3 seconds
- Model selection at boot (Emerson or Huawei); after 5 s the last used model starts

## Hardware

- ESP32-C3 SuperMini
- MCP2515 CAN module, 8 MHz crystal
- 0.91" 128x32 SSD1306 OLED (I2C)
- Rotary encoder with push button

| Function | GPIO |
|---|---|
| MCP2515 SCK / MISO / MOSI / CS | 4 / 5 / 6 / 7 |
| OLED SDA / SCL | 8 / 9 |
| Encoder CLK / DT / SW | 2 / 3 / 0 |

The MCP2515 INT pin is not used.

## Build

Arduino IDE with the ESP32 board package, board `ESP32C3 Dev Module`. Libraries:

- `autowp/arduino-mcp2515`
- `U8g2`
- `Preferences` (included in the ESP32 core)

Open `psu_can_controller/psu_can_controller.ino` and upload.

## Huawei R4850G2 CAN protocol

29-bit extended IDs, 125 kbit/s. Values are 32-bit big-endian in bytes 4 to 7.

| Purpose | CAN ID | Data |
|---|---|---|
| Set value, PSU address 1 | `0x108180FE` | `01 CMD 00 00 V3 V2 V1 V0` |
| Set value, all PSUs | `0x108080FE` | same |
| Output ON / OFF | `0x108180FE` | `01 32 00 00 ...` / `01 32 00 01 ...` |
| Request measurements | `0x108040FE` | 8 zero bytes |
| Reply, one signal per frame | `0x1081407F` | byte 1 = signal, bytes 4 to 7 = value |

| CMD | Meaning | Raw value |
|---|---|---|
| `0x00` | Voltage, online (volatile) | volts x 1024 |
| `0x01` | Voltage, offline (stored in the PSU) | volts x 1024 |
| `0x03` | Current limit, online | amps x 20 |
| `0x04` | Current limit, offline | amps x 20 |

Reply signals: `0x75` output voltage (value / 1024), `0x81` output current (value / 1000). These IDs come from community documentation and work on my unit; compare with a multimeter on yours.

## Emerson R48-2000e

Extended ID `0x0607FF83`, 8 data bytes `03 F0 00 CMD` plus a big-endian 32-bit value (IEEE 754 float for voltage, and current as a fraction of the 47 A rating). Commands: `0x21` / `0x24` voltage online / offline, `0x22` / `0x19` current online / offline, `0x30` output on/off. On the Emerson the CAN OFF command cuts the output but the fan keeps running.

## Notes

- Limits: 42 to 58.4 V (Emerson 40 to 58.4 V), 0.5 to 45 A. 58.4 V is 3.65 V per cell on a 16S LiFePO4 pack. Adjust them in `applyModel()` for your battery.
- The Emerson flash keys (`configuri`, `tensiune`, `curent`) are kept so values saved by earlier versions still load.
- Serial output at 115200 prints received CAN frames in short bursts, useful for finding status frames.

## Safety

This supply delivers real power at 48 V. Put an ideal diode or MOSFET on the PSU output so the PSU never sees the battery voltage, use a BMS, set voltage and current to the battery specification, and test on a resistive load first. At boot the controller applies the last saved voltage and switches the output on.

## License

Choose a license (for example MIT) before publishing.
