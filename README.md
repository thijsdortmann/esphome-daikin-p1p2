# esphome-daikin-p1p2

ESPHome component for the P1/P2 bus of a Daikin Altherma 3 heat pump. It reads
the bus and, if you want, takes part in it, all locally and without the Daikin
cloud.

- **Read:** water, outdoor and refrigerant temperatures, flow, setpoints, power,
  energy counters, compressor, defrost and backup heater. No transmitting needed.
- **Room thermostat:** replace the Madoka (BRC1HHDA). The heat pump gets its room
  temperature from Home Assistant sensors, and you get a climate entity.
- **Smart Grid:** act as a Daikin HomeHub (EKRHH): forced off, forced on, a power
  limit, and the unit's own electrical power, heat output and COP.
- **Hot water:** set the tank setpoint and switch hot water on and off on a Multi+
  tank.

## Tested on

| Unit | Used for |
|---|---|
| Altherma 3 EHBX08E6V + ERGA08EVH7 | Reading, room thermostat, Smart Grid |
| Multi+ tank CKHWS230BJV3 | Reading, hot water setpoint and on/off |

I run both at home. Other Altherma models may use different packets, so start with
listen only and compare the values with the display on your unit. This is not for
air conditioners, which use the same bus with other packets.

## Before you transmit

Everything beyond reading sends commands to your heat pump. It is not a Daikin
product, it can cause errors on the unit, and you use it at your own risk.

- Listening is the default. The transmitting packages also start switched off:
  nothing is sent until you turn on **P1P2 transmit allowed** in Home Assistant.
- The firmware stops by itself when its replies don't come back intact, or when
  another device uses the same address.
- Writes are limited to a few known parameters, and to 20 a day. Smart Grid commands
  and switching hot water back on don't count towards that limit.
- Turn off the power to the unit before you wire anything. The P1/P2 terminals are
  next to mains.

## Hardware

- A classic ESP32 (not S3, C3 or C6). I use the Olimex ESP32-PoE-ISO.
- A MAX22088 transceiver, connected to three pins:

| ESP32 | MAX22088 board | |
|---|---|---|
| GPIO33 | DOUT | receive |
| GPIO32 | DIN | transmit |
| GPIO4 | RST | transmit enable, low = on |

RST needs a pull-up, so the transmitter stays off while the ESP32 starts. Leave
GPIO4 disconnected and nothing can be sent at all.

My board has the MAX22088 and the pull-up, and plugs into the Olimex. GPIO4 is connected
with jumper JP1. The design files, a parts list and a printable enclosure are in
[`hardware/`](hardware/README.md). It is based on
[hb-bob](https://github.com/gregdavill/daikin-esp/tree/main/pcb/hb-bob) by Greg Davill,
a MAX22088 breakout. I haven't tested the original hb-bob with this firmware.

## Setup

1. Copy [`firmware/altherma-listen-only.yaml`](firmware/altherma-listen-only.yaml)
   to your ESPHome folder. It downloads the rest from this repo.
2. Put `api_encryption_key` and `ota_password` in your `secrets.yaml`.
3. For another board, change `esp32`, `ethernet` (or `wifi`) and the pins.
4. Flash it, connect it to P1/P2 and check that **P1P2 packets** goes up and
   **P1P2 bus errors** stays at 0.

Then, if you want more:

- [`firmware/altherma.yaml`](firmware/altherma.yaml): room thermostat and Smart Grid.
  Read [Replacing the Madoka](firmware/README.md#replacing-the-madoka) first.
- [`firmware/multiplus.yaml`](firmware/multiplus.yaml): Multi+ hot water tank.

Needs ESPHome 2026.10 or newer. My tank board runs on 2026.12, which has a new major
ESP-IDF version. The heat pump board still uses the older ESP-IDF 5.5.

## More

- [`firmware/README.md`](firmware/README.md): packages, options, safety limits, captures, tests
- [`hardware/README.md`](hardware/README.md): the board, ordering, assembly, enclosure
- [`docs/protocol.md`](docs/protocol.md): what I found out about the bus

## Thanks

- [P1P2MQTT](https://github.com/Arnold-n/P1P2MQTT) by Arnold Niessen: most of what is
  publicly known about this protocol comes from there. If you want a ready-made
  board, look there first.
- [daikin-esp](https://github.com/gregdavill/daikin-esp) by Greg Davill: the hb-bob
  board and the idea to use the ESP32's RMT peripheral.
- [arduino-altherma-controller](https://github.com/budulinek/arduino-altherma-controller)
  by Budulinek: the list of writable parameters.
- [P1P2_HBS_USBCdc_Modem](https://github.com/siro20/P1P2_HBS_USBCdc_Modem) by siro20.

These were used for facts about the protocol. The code here is written from scratch.

## License

Copyright (C) 2026 Thijs Dortmann.

- Firmware and everything else outside `hardware/`: GPLv3, see [`LICENSE`](LICENSE).
- `hardware/`: CERN-OHL-P-2.0, see [`hardware/LICENSE`](hardware/LICENSE). The board is
  based on hb-bob, Copyright 2024-2026 Greg Davill and contributors, same license.
