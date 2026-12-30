# Hardware

A carrier board that connects an Olimex ESP32-PoE-ISO to the Daikin P1/P2 bus, and a
printable enclosure. The Olimex plugs on top and is powered over Ethernet. The bus side
is powered by the bus and isolated from the ESP32.

![The Olimex on the carrier board](images/stack.jpg)

I run two of these, v0.1, one on an Altherma 3 and one on a Multi+ tank. The older one
sent 9.7 million replies in a month, with 1 bad echo.

| Folder | What |
|---|---|
| `board/` | KiCad 10 project |
| `board/fab/` | Gerbers, parts list and placement file for JLCPCB |
| `enclosure/` | STL files to print, STEP, and the build123d script that makes them |

## Based on hb-bob

The bus side is [hb-bob r1.0](https://github.com/gregdavill/daikin-esp/tree/main/pcb/hb-bob)
by Greg Davill, with the same circuit and almost the same layout. I changed this in
October 2026:

- Made the board longer, with sockets for the Olimex and holes for standoffs.
- Added jumper JP1 between GPIO4 and RST. Without it the board can't transmit.
- Moved the protection diodes D7 and D8 to the capacitor side of R15 and R16, as in the
  MAX22088 datasheet.
- C10 and C11 are 4.7 uF 25 V instead of 10 uF 6.3 V, because they see the bus voltage.
- C3 is rated 50 V. R17 is 4.7k, so RST stays high while the ESP32 starts.

## Order

You need an Olimex ESP32-PoE-ISO. I use the ESP32-PoE-ISO-IND, which has a WROOM module.

The WROVER version should work too, but I haven't tested it. Two things are different:

- GPIO33, which this board uses to receive, is also the I2C clock (SCL) on the UEXT
  connector, with a 2.2k pull-up. The isolator can drive that, but don't connect anything
  to I2C on UEXT.
- The Ethernet clock is on another pin. Change `clk: pin: GPIO17` to `GPIO0` in the YAML.

At JLCPCB, upload `p1p2-carrier-gerbers.zip`, 2 layers, 1.6 mm. For assembly choose
Economic, top side, and upload the `bom` and `cpl` files. Check the placement preview
against [this picture](images/assembly-reference.jpg), mainly pin 1 of U1 to U4. U2 is
turned around on purpose. The MAX22088 is often low in stock.

You solder these yourself:

| Part | Qty | LCSC |
|---|---|---|
| C4, 220 uF 25 V, 6.3 x 7.7 mm | 1 | C2918361 |
| J3, header WJ15EDGRC-3.81-02P | 1 | C8387 |
| Plug for J3, WJ15EDGK-3.81-02P | 1 | C8466 |
| EXT1 and EXT2, 1x10 socket, 8.5 mm high | 2 | C2905418 |
| 1x10 pin header, under the Olimex | 2 | C492409 |
| JP1, 1x2 pin header | 1 | C492401 |
| Jumper for JP1 | 1 | C100114 |
| Standoff M2 x 11 mm, female-female | 3 | C50378455 |
| Screw M2 x 4 | 6 | |
| Screw M3 x 8, for the enclosure | 8 | |

J1 and J2 are test points, leave them empty or fit a pin header.

## Assemble

1. Solder C4, with + towards J3. Then solder JP1 and J3. Leave the jumper off.
2. Put the sockets, pin headers, standoffs and Olimex together without soldering. Then
   solder the sockets to the carrier and the headers to the Olimex, so that they line up.
3. Check with a multimeter, with the Olimex off and nothing on J3: no short between H+
   and H-, or between VDD and GND on J1. GND on J1 and GND on J2 must not be connected.
4. Power the Olimex without the bus. VDD, DI, RS and DO on J1 should all be about 3.3 V.
5. **Switch off the heat pump at the breaker**, then connect P1/P2. The polarity doesn't
   matter. The terminals are next to mains.
6. Start with listen only, with the jumper off. Fit the jumper on JP1 when you want to
   transmit.

The isolation keeps the bus floating. It is not a safety barrier for mains voltage.

## Enclosure

![The base with the boards in it](images/enclosure.jpg)

I use this one myself and it fits well. 36 x 156.5 x 41 mm, 182.5 mm long with the wall
tabs. Print both STL files as they are, no supports needed. The screws go straight into
the plastic: four through the carrier at the J3 end and four through the sides into the
lid. There is no opening for USB, so flash the board once before you close it.

## License

Copyright 2026 Thijs Dortmann. [CERN-OHL-P-2.0](LICENSE), the same license as hb-bob: you
can use, change and sell it, as long as you keep the notices.

The board is based on hb-bob, Copyright 2024-2026 Greg Davill and contributors, also
CERN-OHL-P-2.0. The changes are listed above.
