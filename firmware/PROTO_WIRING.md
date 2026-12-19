# A.R.C. proto robot: wiring

How to wire the prototype (the first robot). It runs the `proto` firmware build: inside `firmware/`, `pio run -e proto -t upload`
over USB, or `pio run -e ota_proto -t upload` over Wi-Fi later. The pins are the same ESP32 pins as the product's
carrier PCB, so the same firmware logic runs on both.

Parts (full list: `docs/parts-list.md`):

| Part | Count | Job |
|---|---|---|
| ESP32 dev board (NodeMCU-32, ESP32-WROOM-32D) | 1 | The brain |
| DRV8833 motor driver module | 2 | #1 drives both wheel motors. #2 drives the roller, with its two channels joined |
| INA219 module (0.1 Ω shunt, marked R100) | 1 | Measures battery voltage and current. The firmware stops with a fault without it |
| Mini360 buck converter | 1 (+1 spare) | Turns the 6.0–8.4 V pack into 5 V for the ESP32 |
| N20 gearmotor 6 V 125 rpm with encoder | 2 | Left and right wheel drive |
| 25GA-370 gearmotor 12 V 220 rpm | 1 | Roller (runs slower on 2S, about 136 rpm: that is expected) |
| Roller-lever micro-switch | 2 | Front and rear (home) end-stops |
| 2S 18650 holder + 2 cells | 1 | Battery: 6.0 V empty, 7.4 V nominal, 8.4 V full |
| Li-ion charger for loose 18650 cells, 2 slots, 4.2 V per cell | 1 | **You need this.** New cells arrive only part charged |
| Inline blade fuse holder + 3 A blade fuse | 1 | Stops a short circuit from burning wires |
| Rocker switch | 1 | Main power on/off |
| XT30 plug pair | 1 | Battery connector. It only fits one way, so the battery can't go in backwards |
| Capacitors: 2 × 470 µF 16 V, 4 × 100 nF | 1 set | Smooth the motor supply and motor noise |
| 10 kΩ resistors | 4 | Pull-ups for the encoder signals (see "Encoders"). |

Wire: any hook-up wire will do. For the thick-current path (battery → fuse → switch → INA219 → motor drivers),
use the thickest wire you have, or two thin wires side by side. Signal wires can be any thin wire.

## 1. Power

```
 Battery +  ──[ 3 A fuse ]──────────────────[ switch ]──── INA219 VIN+
                                                            INA219 VIN- ──●── "VM rail" (6.0–8.4 V)
                                                                          │
                                                                          ├── DRV8833 #1  VM (or VCC)
                                                                          ├── DRV8833 #2  VM (or VCC)
                                                                          └── Mini360  IN+
 Battery -  ──●── "GND rail"
              ├── DRV8833 #1 GND,  DRV8833 #2 GND
              ├── Mini360 IN-,  Mini360 OUT-
              ├── ESP32 GND
              └── INA219 GND

 Mini360 OUT+ (set to 5.0 V first!) ── ESP32 VIN (some boards call it 5V)
```

In words:

1. **Fuse first.** Put the 3 A blade fuse holder on the battery's + wire, as close to the battery as you can. Every
   other + wire comes after the fuse.
2. **No charge socket.** The proto has none, so the cells come out to charge. The printed box still has the socket's
   Ø11 hole left of the rocker: tape it shut.
3. **Switch.** Fuse → switch → INA219 **VIN+**. The rocker has two poles: use one for the + wire and leave the
   other empty, or join both poles side by side.
4. **INA219.** **VIN−** is the start of the "VM rail" that feeds both motor drivers and the buck converter. All
   current now flows through the INA219's shunt, which is how the firmware sees the current.
5. **Buck converter.** Before you connect the ESP32: power the Mini360 from the pack, measure OUT+ to OUT− with the
   multimeter, and turn its small screw until it reads **5.0 V**. Only then connect OUT+ to the ESP32's **VIN** pin
   and OUT− to GND.
6. **One ground.** Every GND (battery −, both DRV8833s, Mini360, ESP32, INA219, encoders, end-stops) is one
   connected rail.
7. **Capacitors.** Put one 470 µF capacitor across VM and GND right next to each DRV8833. The long leg (or the side
   without the stripe) goes to VM. Solder one 100 nF capacitor across the two terminals of each motor (3 motors,
   1 spare).

USB and the pack at the same time are fine: the ESP32 board has a diode between USB and VIN. Plug USB in only to
flash or to use the serial console.

## 2. ESP32 pin map

| ESP32 pin | Board label | Goes to | Notes |
|---|---|---|---|
| GPIO 16 | 16 / D16 / RX2 | DRV8833 #1 **AIN1** | Left wheel motor |
| GPIO 17 | 17 / D17 / TX2 | DRV8833 #1 **AIN2** | Left wheel motor |
| GPIO 18 | 18 / D18 | DRV8833 #1 **BIN1** | Right wheel motor |
| GPIO 19 | 19 / D19 | DRV8833 #1 **BIN2** | Right wheel motor |
| GPIO 25 | 25 / D25 | DRV8833 #2 **AIN1 and BIN1** (joined) | Roller. Runs one way only |
| GPIO 22 | 22 / D22 | INA219 **SDA** | |
| GPIO 23 | 23 / D23 | INA219 **SCL** | |
| GPIO 32 | 32 / D32 | Front end-stop | Switch to GND |
| GPIO 33 | 33 / D33 | Rear (home) end-stop | Switch to GND |
| GPIO 34 | 34 / D34 | Left encoder **A** (C1) | + 10 kΩ to 3.3 V |
| GPIO 35 | 35 / D35 | Left encoder **B** (C2) | + 10 kΩ to 3.3 V |
| GPIO 36 | VP / SVP / 36 | Right encoder **A** (C1) | + 10 kΩ to 3.3 V |
| GPIO 39 | VN / SVN / 39 | Right encoder **B** (C2) | + 10 kΩ to 3.3 V |
| 3V3 | 3V3 / 3.3V | INA219 VCC, both encoder VCC, both DRV8833 SLP, the four 10 kΩ pull-ups | Never 5 V on these |
| VIN | VIN / 5V | Mini360 OUT+ (5.0 V) | |
| GND | GND | GND rail | |

Not used in the proto build, leave unconnected: GPIO 21 (blower on the product), GPIO 26, 27 and 4 (radio on the
product).

Check your board: if the metal can on the ESP32 says **WROVER** instead of WROOM, GPIO 16 and 17 are taken by its
memory chip. Stop and ask before wiring.

## 3. Motor drivers (DRV8833)

DRV8833 boards from different shops print different names on the same pins:

| Pin | Also printed as | What to do |
|---|---|---|
| VM | VCC, VMOT | VM rail (6.0–8.4 V). The DRV8833 takes at most 10.8 V, so it only suits the 2S pack |
| GND | | GND rail |
| AIN1, AIN2, BIN1, BIN2 | IN1, IN2, IN3, IN4 | ESP32 pins (table above) |
| AOUT1, AOUT2, BOUT1, BOUT2 | OUT1, OUT2, OUT3, OUT4 | Motor wires |
| nSLEEP | SLP, EEP, STBY | **3.3 V.** If it is low, the driver stays off and the firmware reports `DRIVE_STALL` |
| nFAULT | FLT, ULT | Leave unconnected |

**Driver #1, the wheels.** AOUT1/AOUT2 to the left N20's motor wires (M1, M2). BOUT1/BOUT2 to the right N20's motor
wires.

**Driver #2, the roller.** The 25GA can pull more than one channel's 1.5 A, so both channels share the work:

- join AIN1 to BIN1, and wire that pair to GPIO 25;
- join AIN2 to BIN2, and wire that pair to **GND** (the roller can then only turn one way);
- join AOUT1 to BOUT1, and AOUT2 to BOUT2, and wire the two pairs to the roller motor.

The roller must turn the way the build manual's arrow shows (it throws grit inward). If it turns the other way,
swap its two motor wires. Never try to fix it in software: the firmware has no reverse for the roller on purpose.

## 4. Encoders (on the back of each N20)

The encoder board has 6 wires. They are usually printed M1, GND, C1 (A), C2 (B), VCC (3.3V), M2:

| Encoder wire | Left motor | Right motor |
|---|---|---|
| M1, M2 | DRV8833 #1 AOUT1, AOUT2 | DRV8833 #1 BOUT1, BOUT2 |
| VCC | ESP32 3V3 | ESP32 3V3 |
| GND | GND rail | GND rail |
| C1 / A | GPIO 34 | GPIO 36 (VP) |
| C2 / B | GPIO 35 | GPIO 39 (VN) |

- **Power the encoders from 3.3 V, never 5 V.** GPIO 34–39 can only take 3.3 V.
- GPIO 34–39 have no built-in pull-up. Solder one **10 kΩ resistor from each of the four signal wires to 3.3 V**.
  If the encoder board already has pull-ups, the extra ones do no harm.

## 5. End-stops

Each roller-lever switch has three tabs: COM, NO (normally open) and NC. Use **COM and NO**:

- Front switch (far end, away from home): COM → GND, NO → GPIO 32.
- Rear switch (home): COM → GND, NO → GPIO 33.

The firmware turns on the ESP32's own pull-ups for these pins. A spare 100 nF capacitor from the pin to GND helps
if the wires are long.

## 6. First power-up

Do these in order, with the carriage lifted off the rails (wheels free):

0. **Charge both cells first**, even brand new ones, in a proper Li-ion charger, out of the robot, with someone in the
   room. Check each with a multimeter: 4.1 to 4.2 V, and within 0.05 V of each other. New 18650 cells usually arrive
   part charged. Below 7.2 V for the pair the robot refuses to start. This is what stopped our first demo.
1. Buck set to 5.0 V (step 1.5) before the ESP32 is plugged into it.
2. ESP32 on USB only. Flash: `pio run -e proto -t upload` inside `firmware/`. Open the serial monitor (115200 baud).
   The first line must say `(proto build)`.
3. Switch the pack on. Type `STATUS`. `v_bat` should read 7.2–8.4 V for a charged pack. `START_CLEAN` is refused
   below 7.2 V (3.6 V a cell).
4. Press each end-stop by hand: `lim` changes to 1 (front) or 2 (rear).
5. Type `COUNTS_RESET`, `SPEED_SET:20`, then `START_CLEAN`. Both wheels must turn forward (toward the front
   end-stop) and the roller starts. After a few seconds type `STOP`, then `COUNTS`: both numbers must be positive and
   close to each other. Don't turn the wheels by hand: the small gearboxes don't like being back-driven.
   - A wheel turns backwards: swap that motor's two wires (M1, M2).
   - A wheel turns forward but its count is negative: swap that encoder's C1 and C2 wires.
   - `DRIVE_STALL` at once: a driver's SLP pin is not at 3.3 V, or an encoder has no power.
   - A count rises but the wheel does not turn: the printed drive wheel is slipping on the N20 shaft. Fit one of the
     two spare wheels (docs/test-plan.md, "Drive grip"). The wheel is pushed on the shaft's flat
     with no grub and no dowel, so check it first by holding the motor and twisting the wheel by hand: no play.
6. On the rails: set the bottom wheels in their slots (loosen the nyloc nut, push the wheel up against the rail,
   tighten the nut), run the drive grip test, then calibrate the distance (firmware/README.md,
   "Calibrating the drive").

What the proto firmware does differently from the product (all automatic, nothing to set):

- Battery limits for 2 cells: start ≥ 7.2 V, park at 7.0 V, stop at 6.4 V (3.6 / 3.5 / 3.2 V a cell).
- The 6 V wheel motors never get more than 6 V on average: the drive PWM is capped at 6.0 V ÷ the measured pack
  voltage (71 % on a full 8.4 V pack).
- The roller runs at full power (the 12 V motor is under-volted on 2S).
- No blower and no radio. `BLOWER_PWM` is refused with "this robot has no blower".
