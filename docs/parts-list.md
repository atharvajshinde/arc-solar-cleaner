# Parts list: first robot

Printed parts are listed at the end. Sizes matter more than brands.

## Battery

| Part | Qty | Notes |
|---|---:|---|
| 18650 Li-ion cell, flat top, genuine | 2 | Same model, bought together. We chose the LG INR18650MJ1 |
| **Li-ion charger for loose 18650 cells, 2 slots** | 1 | 4.2 V per cell. **New cells arrive only part charged, so you need this before the first run** |
| 2 × 18650 holder, wired in series | 1 | Ours is 93 × 43 × 22 mm. Must read about 7.4 V across its leads, not 3.7 V |
| Inline blade fuse holder and 3 A fuses | 1 | Fuse goes right next to the battery |
| XT30 plug pair | 1 | |
| Rocker switch, 2-pole | 1 | Cut-out 19.2 × 13 mm |

## Electronics

| Part | Qty | Notes |
|---|---:|---|
| ESP32-WROOM-32D dev board, 38 pins | 1 | Not a WROVER: it uses two of our pins |
| DRV8833 motor driver module | 2 | One for the wheels, one for the roller |
| INA219 current sensor module | 1 | 0.1 Ω shunt |
| Mini360 buck converter | 1 | Set to 5.0 V before connecting the ESP32 |
| Perfboard 9 × 15 cm | 1 | Cut to 90 × 70 mm |
| Female header strips, 2-pin screw terminals | | Sockets for the modules, and motor wires |
| 470 µF 16 V capacitor | 2 | |
| 100 nF capacitor | 4 | |
| 10 kΩ resistor | 4 | Encoder pull-ups |
| Wire, heat-shrink, cable ties, 6 and 8 mm braided sleeve | | Thick wire for the battery path |

## Motors and moving parts

| Part | Qty | Notes |
|---|---:|---|
| N20 gearmotor, 6 V 100 rpm, with Hall encoder | 2 | Ø3 mm D shaft |
| 25GA-370 gearmotor, 12 V 220 rpm | 1 | Roller. Runs at about 136 rpm on this battery (calculated) |
| Roller-lever micro-switch, KW10 type | 2 | End-stops |
| Mini V-wheel kit | 4 | With MR105 bearings, spacer, M5 × 25 screw and nyloc nut |
| 684-2RS or 684ZZ bearing, 4 × 9 × 4 | 2 | Roller rod |
| 688-2RS bearing, 8 × 16 × 5 | 2 | Drive wheels |
| Steel rod, Ø4 × 400 mm | 1 | Used uncut |
| uPVC pipe, Ø40 mm outside, 320 mm long | 1 | Measure it before you print the collars |
| Microfibre cloth and thin double-sided tape | 1 | 12 strips, 8 × 185 mm |

## Frame and test rig

| Part | Qty | Notes |
|---|---:|---|
| 2020 V-slot beam, 350 mm, tapped M5 at both ends | 1 | It must be tapped |
| 2020 V-slot rail, 600 mm | 2 | Set 317.2 mm apart, centre to centre |
| M5 drop-in T-nut | 4 | 2 for the beam, 2 for the rail stops |
| **Glass sheet, 296 × 600 × 3.2 mm** | 1 | Edges ground. A dead solar panel of the same width would do |
| **Glass holders** | | **Not designed yet.** See [the test plan](test-plan.md#glass-holders) |

## Screws

| Screw | Qty |
|---|---:|
| M2 × 12 socket and M2 nut | 4 each |
| M3 × 4 grub | 4 |
| M3 × 4 brass heat-set insert (Ø4.8) | 2 |
| M3 × 8 grub | 2 |
| M3 × 6 button | 7 |
| M3 × 8 | 15 |
| M3 × 10 | 2 |
| M3 × 45 socket | 4 |
| M5 × 8 button | 2 |
| M5 × 12 button | 2 |
| M5 × 12 socket, with M5 washer | 2 |

## Printed parts

All files are in [`hardware/cad/stl/first-robot/`](../hardware/cad/stl/). Print `_x2` files twice.

| Folder | Files | Why |
|---|---:|---|
| `PETG` | 18 | Everything structural |
| `ASA` | 2 | Roller motor housing and cap, because the motor gets warm |
| `TPU` | 11 | Roller collars, gaskets and grommets |

The roller collars come in two sizes that look the same. The first robot needs `L_proto_flail_collar.stl` and
`R_proto_flail_collar.stl` (40.0 mm bore). The ones without `proto` in the name have a 41.2 mm bore and are loose on a
40 mm pipe.
