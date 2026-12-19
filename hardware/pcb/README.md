# Circuit board for the desert version (v5)

A two-layer carrier for an ESP32-DevKitC (38 pins). **It has never been manufactured or tested.** The first robot uses a
perfboard instead ([wiring guide](../../firmware/PROTO_WIRING.md)).

![Board, top side](fabrication/arc_carrier_render_top.png)

On the board: three DRV8871 motor drivers, an MP1584 5 V supply, an INA219 current sensor, reverse-polarity and fuse
protection, a blower switch, end-stop and encoder inputs, and a RAK3172 LoRaWAN radio (India, 865 to 867 MHz).
It is 95 × 78.5 mm including the radio tab.

| Path | Contents |
|---|---|
| `kicad/arc_carrier.kicad_pcb` | The board (KiCad 10) |
| `kicad/arc_carrier_v5.net` | Netlist |
| `fabrication/` | Gerbers, parts list, placement file, 3D model, design-rule report (0 errors) |

There is no schematic. The board was made from a netlist, so use that to trace a connection.

## Pins

| Function | GPIO | Plug |
|---|---|---|
| Left motor IN1 / IN2 | 16 / 17 | J2 |
| Right motor IN1 / IN2 | 18 / 19 | J3 |
| Roller | 25 | J4 |
| Blower | 21 | J5 |
| Front / rear end-stop | 32 / 33 | J6 / J7 |
| I²C SDA / SCL | 22 / 23 | J8 |
| Left encoder A / B | 34 / 35 | J2 |
| Right encoder A / B | 36 / 39 | J3 |
| Radio TX / RX / reset | 26 / 27 / 4 | |

Motor plugs J2 and J3: 1 M+, 2 M−, 3 GND, 4 3.3 V, 5 encoder A, 6 encoder B. The right motor's encoder is crossed on the
board, so both cables are the same.

## Before you order it

- Choose black solder mask and white text. The Gerber files do not carry the colour.
- Check every part's rotation in the board maker's preview, the radio most of all.
- Check parts are in stock. The MP1584EN is marked "not for new designs".
- Use N20 motors with encoders that run on 3.3 V.
- The radio module's Indian approval covers about 14 dBm, and the firmware limits it to that. The finished robot may need
  its own approval.
