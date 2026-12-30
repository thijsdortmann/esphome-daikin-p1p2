# Firmware

`components/daikin_p1p2` is an ESPHome external component. The files in `p1p2/` are
packages that configure it, so your own YAML only holds the board, network and API.

| Package | What it adds | Transmits |
|---|---|---|
| `base.yaml` | Receiver, bus counters, space heating and cooling values | no |
| `dhw.yaml` | Values for a unit with a hot water tank | no |
| `dhw-cop.yaml` | Estimated COP for a tank. Needs `dhw.yaml` | no |
| `transmit.yaml` | Replies, kill switch and setpoint writes. Use with `madoka.yaml` | yes |
| `madoka.yaml` | Room thermostat at F1. Needs `transmit.yaml` | yes |
| `homehub.yaml` | HomeHub at F2, Smart Grid. Needs `transmit.yaml` and `madoka.yaml` | yes |
| `tank-control.yaml` | Tank setpoint and on/off as a LAN adapter at F0. Not together with `transmit.yaml` | yes |

Every value is optional. Drop or rename one in your own YAML:

```yaml
daikin_p1p2:
  outdoor_temperature_averaged: !remove
  flow:
    name: "Flow"
```

To stay on one version, set the same tag or commit twice:

```yaml
substitutions:
  p1p2_ref: <commit>      # the component
packages:
  p1p2:
    ref: <commit>         # the packages
```

"MMI" below is the display on the indoor unit. It is the only master on the bus:
everyone else only answers.

## Safety limits

It transmits only when all of these hold:

1. `tx_enable: true`, set by the transmitting packages, and RST is connected.
2. **P1P2 transmit allowed** is on. It starts off, and its state survives a reboot.
3. The error budget is at least 2. It starts at 10 and gains 1 an hour, up to 20. A
   missing, late or damaged echo, or bus activity just before a reply, costs 1. Below 2 it
   switches itself off until you switch it on again.
4. The address is free. Another device answering on it switches transmission off.

RST goes low only while a reply is being sent. Replies pause during an OTA update.

Parameter writes:

- Only these are accepted: room heating and cooling setpoint, heating on/off,
  heating/cooling mode, and the leaving water offset. With `tank-control.yaml` also
  the tank setpoint (30-52 °C) and hot water on/off.
- The budget starts at 5 and gains 1 per 30 minutes, up to 10. At most 20 a day, of
  which 12 tank setpoints. The unit probably stores these in flash, which wears out.
- Hot water "on" is never held back by the budget, and is retried. If Home Assistant
  is gone for 3 minutes after the board switched hot water off, the board switches it
  on again. It forgets this if the board itself restarts.
- Smart Grid commands are not counted, because the unit doesn't keep them after a
  restart.

## Replacing the Madoka

The board answers at F1 in its place. **Never use `madoka.yaml` with the Madoka still
connected and transmission on.**

On the unit, `[C-07]` must be 2 (room thermostat control). If `[2-0A]` (room sensor
offset) is not 0, set it to 0 or correct for it with `room_temperature_offset`.

1. Flash with **P1P2 transmit allowed** off. The Madoka can stay connected.
2. Turn off the breaker and disconnect the Madoka. On my board, fit jumper JP1.
3. Switch **P1P2 transmit allowed** on.
4. Turn the breaker on. The board answers the first poll, after about 16 seconds.
5. Check that there is no U8 error, and that **Room temperature (as seen by indoor
   unit)** follows your sensor.

To go back: breaker off, transmission off, reconnect the Madoka, breaker on.

Room temperature:

- `room_temperature_sources` is a list, best first. The first usable one is sent.
- A source is skipped when it is unavailable, older than its `max_age`, or when Home
  Assistant has been disconnected for 5 minutes. Home Assistant only sends changes, so
  leave out `max_age` for a sensor that rarely changes.
- A reading outside 5-35 °C, or a jump of more than 1.5 °C, skips that source for an
  hour. A restarting sensor once stopped my heating this way.
- With no source left, `room_temperature_fallback` keeps the unit heating without room
  feedback, so the room can get too warm. Set an alert on **Room temperature source**.
- The unit's room frost protection relies on this temperature.

I verified heating and the heating setpoint. The cooling bits, on/off and mode writes
follow public documentation, but I haven't verified them.

## Smart Grid

The MMI only talks to a HomeHub after you add one: installer menu 9 > Daikin HomeHub >
Add Daikin HomeHub. Set the use case to Modbus and Smart Grid support to Modbus control.
This needs MMI firmware 7.8.0 or newer. Leave `[D-01]` at 0: 3 is for the wired contacts
and blocks the HomeHub.

| Mode | Effect |
|---|---|
| Free running | Normal, within the power limit |
| Forced off | Power limit 0 kW. The compressor stopped within 4 seconds |
| Recommended on | Shown on the MMI, no effect found yet |
| Forced on | Keeps heating the room up to the comfort setpoint `[9-0A]`. Needs room buffering switched on in the HomeHub menu |

After a reboot, the board starts in free running with a 20 kW limit.

## Hot water tank

`tank-control.yaml` answers as a LAN adapter at F0. At F1 the tank expects a room
temperature and shows an error without one.

When the board stops answering, the tank can report a lost connection. After an update
the error cleared about 10 seconds after the board was back. I haven't tested a longer
silence.

A higher setpoint alone starts a cycle only once the tank has cooled below the
hysteresis `[6-00]`. Mine is set to 8 °C.

## Recording the bus

Packets are logged under the tag `p1p2.raw`. For long recordings, add:

```yaml
daikin_p1p2:
  udp:
    host: 192.168.1.10   # the machine that records
    port: 5140
```

and run `python3 tools/p1p2_capture.py` there. It writes one file a day.

```
000123 12345.678 25.104 49-53 OK 40 00 10 01 81 01 ...
seq    ms        gap ms us    status  bytes, CRC last
```

`us` is the narrowest and widest pulse, about 52 on a healthy bus. The status is `OK`,
or `CRC`, `PAR` (parity), `FRM` (framing), `OVF` (too long) or `SHT` (noise).

## Self-test

`tx_self_test: true` builds the replies and checks their timing on DIN, while RST stays
high, so nothing reaches the bus. Use it with `base.yaml` only, with a Madoka
connected, before you transmit for the first time.

## Tests

```bash
make -C test
```

Runs on your computer, with a C++ compiler. It checks the decoder, the replies and the
values against packets recorded on both units, and compares the replies with a real
Madoka's byte for byte.

## Nothing received?

The noise, framing and parity counters are disabled by default. Enable them in Home
Assistant first.

- **P1P2 packets** and **P1P2 noise events** both 0: check the P1/P2 wires, DOUT and the
  RX pin. On an Olimex with a WROVER module, don't connect anything to I2C on UEXT.
- Only noise: check the RX pin. If you made your own board, also check the wiring and
  polarity of DOUT.
- Many framing or parity errors, with pulses far from 52 us: poor signal.
