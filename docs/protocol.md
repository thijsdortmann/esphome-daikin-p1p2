# P1/P2 notes

What I found on an Altherma 3 (EHBX08E6V, MMI firmware 7.11) with a Madoka, and on a
Multi+ tank (CKHWS230). For the full protocol, see the
[P1P2MQTT documentation](https://github.com/Arnold-n/P1P2MQTT/tree/main/doc). Where these
notes differ from it, that may be down to the model. The byte positions of all sensors
are in [`hbs_values.h`](../firmware/components/daikin_p1p2/hbs_values.h).

## Bus

- 9600 baud, 8E1, least significant bit first. A 0 is a pulse of half a bit, a 1 is no
  pulse. The last byte is a CRC-8 (polynomial 0xD9 reflected, start 0).
- Packets are `<direction> <address> <type> <payload> <crc>`, at most 24 bytes. Direction
  `00` is a request from the MMI, `40` a reply.
- Every cycle the MMI asks the indoor unit for `10` to `16`, then polls the other
  addresses with `30`: `F0` (LAN adapter), `F1` (room thermostat), `F2` (HomeHub, once
  added) and `FF`.
- Replies start about 25 ms after the request. The Madoka takes 25.0 to 30.4 ms.

## Being an auxiliary

- Answering `00Fx30` is the whole registration. After that, every `3x` request to your
  address needs a reply, filled with `FF` if you have nothing to say.
- To write, set payload byte `type - 0x31` in your `40Fx30`. The MMI then sends
  `00Fx<type>`, and your reply carries `<parameter> <value>` pairs, little-endian.
- Values are 1 byte in types `35` and `3A`, 2 in `36` and `3B`, 3 in `37` and `3C`, 4 in
  `38`, `39` and `3D`.
- `40Fx31` repeats the request with bytes 4-5 as the device type: `00 00` for the Madoka
  and the HomeHub, `B4 10` for a LAN adapter.
- On the Altherma, the MMI never gave F0 a chance to write. F1 worked. On the Multi+
  tank, F0 works.

## Parameters

| Parameter | Meaning |
|---|---|
| `36/0002` | Room temperature x10, sent to the MMI. `0x8000` = no reading |
| `36/0000`, `36/0001` | Room setpoint heating, cooling, x10 |
| `36/0003` | Hot water setpoint x10 |
| `36/0008` | Offset on the weather curve, x10, whole degrees. Works even when the MMI shows the leaving water temperature as read-only |
| `35/0031` | Heating on/off |
| `35/0040` | Hot water on/off |
| `3A/004E` | Mode: 0 heat, 1 cool, 2 auto |
| `35/002E`, `0030`, `003C` | Sent by the MMI when heating changes. The Madoka sends them back |
| `35/0162` to `016B` | Model name in ASCII |

## HomeHub

Worked out from the logs in
[P1P2MQTT issue 69](https://github.com/Arnold-n/P1P2MQTT/issues/69) and tests on my unit.

The HomeHub writes these together in type `35`, in three packets:

| Parameter | Meaning |
|---|---|
| `0202` | Smart Grid mode. Only changes what the MMI shows |
| `0093` | 1 = power limit active |
| `0094` | Power limit in steps of 0.5 kW, 40 = 20 kW |
| `009C` to `00A0`, `0194`, `0195` | All 1 in forced on, otherwise 0 |
| `0095` to `009B` | Always 0 |

The MMI passes them to the indoor unit in `000016`: byte 0 = `80` when the limit is
active, byte 1 = `FE` in forced on, byte 3 = the power limit. So forced off is really a
power limit of 0 kW.

The MMI also tells the HomeHub, about every 4 minutes:

| Parameter | Meaning |
|---|---|
| `36/00A8` | Electrical power (W), average |
| `36/00A9` | Heat output (W), average |

Over 8 hours these added up to 2.4 kWh and 10.7 kWh. The unit's own counters, in whole
kWh, went up by 2 and 11.

## Unknown

- What `40F131` byte 1 means. The Madoka sets it in about 2% of its replies.
- Which of the seven forced on flags does what.
- What recommended on needs to have an effect.
- What a Madoka sends when you switch heating on or off, or change the mode, on the
  Madoka itself.
