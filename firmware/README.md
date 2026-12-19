# A.R.C. Firmware (ESP32), v2.2

Arduino core on FreeRTOS, built with PlatformIO.

| Path | What it is |
|---|---|
| `lib/arc_core/` | The robot's logic: state machine, safety, thermal duty, battery, drive control, command parser, LoRaWAN radio driver. No hardware code, so it also builds on a PC |
| `src/main.cpp` | Hardware layer: pins, PWM, encoder interrupts, INA219, Wi-Fi, WebSocket, firmware update page, serial console, flash settings, radio UART |
| `test/` | PC unit tests. `gantry_sim.h` is a simple model of the carriage that the real controller drives |
| `PROTO_WIRING.md` | How to wire the proto robot (DRV8833 modules, 2S pack) |

All tunable numbers (speeds, thresholds, timings) are in `lib/arc_core/src/arc_config.h`.

## Two builds: product and proto

| | `esp32dev` (product, default) | `proto` (`-DARC_PROTO`) |
|---|---|---|
| Board | Carrier PCB v5 | ESP32 dev board on perfboard, wired as in `PROTO_WIRING.md` |
| Battery | 3S Li-ion: start ≥ 10.8 V, park < 10.5 V, fault < 9.6 V | 2S 18650: start ≥ 7.2 V, park < 7.0 V, fault < 6.4 V |
| Drive | 2 × DRV8871, GA12-N20 12 V 100 rpm | 1 × DRV8833, N20 6 V 100 rpm, PWM capped so the motor averages ≤ 6 V |
| Roller | 25GA, 300 rpm target | Own 25GA 12 V 220 rpm at full duty (about 136 rpm on 2S) |
| Blower | Yes | No: `BLOWER_PWM` is refused |
| LoRaWAN radio | RAK3172 status uplink | Compiled out |

Both use the same pins, the same state machine and the same safety rules. Every battery threshold is
cells × volts per cell (3.6 / 3.5 / 3.2 V), so nothing else differs.

## Build, flash, test

Run these inside `firmware/`:

```bash
pio run                          # build the product firmware
pio run -e proto                 # build the proto firmware
pio run -t upload                # flash over USB (first time, on the bench). Proto: pio run -e proto -t upload
pio run -e ota -t upload         # update over Wi-Fi once the board is in the robot (join ARC_GANTRY_SCADA first)
pio run -e ota_proto -t upload   # the same for the proto robot
pio device monitor -b 115200
pio test -e native               # 70 tests on the PC (product config), a few seconds
pio test -e native -e native_proto   # the same 70 tests for both builds: 140
```

## Drive constants (v2.2)

v2.1 assumed a 50 mm wheel, 720 counts per turn and 0.15 m/s. None of that matched the hardware. The numbers now
come from the CAD model and the motor listings. They are **model values: calibrate on the rails** (next section).

| Constant | Product | Proto | Where it comes from |
|---|---|---|---|
| `WHEEL_DIAMETER_M` | 13.43 mm | 13.43 mm | Mini V-wheel on 2020 V-slot (`hardware/cad/src/datums.py`). Its 45° flanks touch the 45° groove chamfers along a band from radius 5.985 mm (VWHEEL_OD 15.23 / 2 − VWHEEL_SEAT_DEPTH 1.63) to 7.44 mm (+ BEAM_V_DEPTH 1.455). Model: it rolls at the middle, 6.71 mm |
| Encoder | 7 pulses / motor turn | 7 pulses / motor turn | Usual N20 magnet disc. The firmware counts both edges of channel A: 14 counts / motor turn |
| Gearbox | 1:150 | 1:150 | 12 V 100 rpm and 6 V 100 rpm. The proto datasheet gives the ratio but no encoder pulse count |
| `ENCODER_COUNTS_PER_REV` | 2,100 | 2,100 | per wheel turn |
| `COUNTS_PER_METER` | ~49,800 | ~49,800 | 0.020 mm per count |
| Motor top speed (no load, rated volts) | 0.070 m/s | 0.070 m/s | rpm × π × 13.43 mm |
| `NOMINAL_SPEED_MPS` (100 %) | 0.040 m/s | 0.040 m/s | 72 % / 54 % of what full PWM gives under load on a nominal pack (load factor 0.85, model value). Still reachable at the park voltage |
| `DRIVE_FEEDFORWARD` | 0.72 | 0.54 | nominal ÷ speed at full PWM, computed, not typed in |
| Drive PWM cap | 12 V ÷ pack (95 % on a full pack) | 6 V ÷ pack (71 % on a full pack) | Motors never average more than their rated voltage. Uses the measured pack voltage; a full pack is assumed until it is measured |

Speed-related behaviour that changed with it:

- The velocity PID works in fractions of full-PWM speed, so the tuned v2.1 gains carry over to any motor.
- "Stopped" (edge reversal, before reversing) is now "slower than 3 mm/s for 50 ms", not "no encoder count for
  50 ms". At ~50 counts/mm a shaft resting on an encoder edge can flick one count back and forth.
- Slowest speed (`SPEED_SET:10`) is 4 mm/s, about 2 counts per 10 ms tick. The stall guard still trips below 25 % of
  the commanded speed for 1 s.
- Unchanged: skew trip (15 mm), travel limit (distance, not time), edge reversal timings, current limits for the
  product, thermal duty (at 0.040 m/s the 15-min budget is up to 36 m of roller travel).

## Calibrating the drive

The 13.43 mm wheel and the encoder counts are estimates. Measure the real counts per metre once, on the rails:

1. Put a strip of tape on the rail at one end plate's edge (the start mark). Note which edge.
2. Serial console: `COUNTS_RESET`, `SPEED_SET:20`, `START_CLEAN`.
3. Let it run about 500 mm, then type `PAUSE`. (Exact stopping doesn't matter: you measure where it stopped.)
4. Measure from the start mark to the same end-plate edge with a steel rule or tape: for example 503 mm.
5. Type `COUNTS`. It prints the left, right and mean counts, for example `mean=25050`.
6. Counts per metre = mean ÷ metres = 25050 ÷ 0.503 = **49,800**. Do it three times (both directions is better:
   on the way back the counts go down) and take the average.
7. Type `STOP`, then `CAL_CPM:49800`. The robot saves it in flash and uses it from now on. `CAL_CPM:0` goes back
   to the built-in value. Values more than 2× away from the model are refused (typo guard).

To build it into the firmware instead: `build_flags = -DARC_COUNTS_PER_METER=49800` in `platformio.ini`. A value
stored with `CAL_CPM` wins over the built-in one. If the gearbox or encoder of your motors is known to differ, set
`-DARC_N20_GEAR_RATIO=...` and `-DARC_N20_ENC_PPR=...` instead.

The Control Center's Commissioning page measures the same thing from end-stop to end-stop and shows the
`CAL_CPM:` value to type.

## LoRaWAN radio (product)

The carrier PCB v5 has a RAK3172 module on UART2 (GPIO 26/27, reset on GPIO 4). The driver is
`lib/arc_core/src/lora_rak3172.*` (pure logic, tested in `test/test_lora`):

- Configures the module with AT commands: LoRaWAN mode, **IN865** band, OTAA, class A, ADR off, data rate DR2
  (SF10), unconfirmed uplinks.
- **TX power capped at 14 dBm** (ETA approval): TX power index 8, which is 30 − 2 × 8 = 14 dBm EIRP in the IN865
  table. Before every uplink it reads the power back and lowers it again if anything raised it. ADR is off so the
  network cannot raise it.
- Joins, with back-off 15 s, 30 s, 60 s … up to 30 min between failed joins. A silent module is reset (NRST) up
  to 3 times, then left alone for 5 min.
- Once joined it sends an 11-byte status frame on port 2 every 5 min, and at once when a new fault latches:
  version, state, fault bits, warning bits, battery (10 mV), current (mA), roller seconds used, speed (%).
- Serial: `LORA` shows the radio state and counters. `/health` reports `"lora"`.

**Keys are never in the repository.** Without keys the radio stays off (`[LORA] no LoRaWAN keys`). Either:

- type `LORA_KEYS:<DevEUI>:<JoinEUI>:<AppKey>` on the serial console once (hex, saved in flash), or
- copy `src/lora_keys.example.h` to `src/lora_keys.h` (gitignored by `firmware/.gitignore`), fill it in, rebuild.

## Updating the firmware over Wi-Fi

Once the carrier board is in the tray, its USB socket faces the wall, so updates go over Wi-Fi:

1. Stop the robot (`STOP`). Updates are refused while it moves or is paused mid-pass.
2. Join the robot's Wi-Fi `ARC_GANTRY_SCADA` and open `http://192.168.4.1/update`. Log in as `arc` with the
   Wi-Fi password (or the one built in with `-DARC_OTA_PASS=\"...\"`).
3. Choose `.pio/build/esp32dev/firmware.bin` and press **Update**. Keep the page open.
4. The robot restarts into the new firmware **on trial**. It keeps it once the control loop has run for 20 s and
   someone has reached the robot (this page, the Control Center, or a serial command). If the new firmware crashes,
   hangs, or nobody can reach it for 10 minutes, the ESP32 goes back to the previous firmware by itself. The page
   then says so, and `/health` reports `"ota":"rolled_back"`.

`pio run -e ota -t upload` does steps 2–3 from the command line (`curl`). While an upload is being written,
`START_CLEAN` is refused with `firmware update in progress`. The rules are in `lib/arc_core/src/ota_policy.h` and
tested in `test/test_ota`.

USB is only needed for the very first flash, or to recover a board on the bench (lid off, plugs out, board lifted
out). That should never be needed, because a failed update rolls back.

## Tasks

| Core | Task | Period | Job |
|---|---|---|---|
| 1 | `ARC_RT_Ctrl` | 10 ms | Reads encoders, end-stops and the INA219. Runs `GantryController::step()` and applies its outputs. Feeds the 3 s task watchdog. |
| 0 | `ARC_SCADA_Net` | 100 ms | SoftAP, WebSocket and HTTP. Serial console. Logs state changes. Saves settings to flash while the robot is stopped. Runs the LoRaWAN driver (product). |

## States

```
IDLE --START--> ADVANCE_CLEANING --front stop / edge spike--> EDGE_REVERSAL
  ^                                                                |
  +----------rear stop / edge spike---------- RETURN_SWEEP <-------+
```

| State | Meaning |
|---|---|
| `IDLE` | At rest, motors coasting |
| `ADVANCE_CLEANING` | Outbound pass: roller (soft start to 300 RPM; proto: full duty), blower (product), synchronized drive |
| `EDGE_REVERSAL` | Braking at the far end, settling, then reversing |
| `RETURN_SWEEP` | Return pass, still cleaning |
| `PAUSED` | Braked and held. `START_CLEAN` resumes the same leg |
| `PARKING` | Driving home with roller and blower **off**, because the thermal budget is used up or the battery is low |
| `COOLDOWN` | Parked. `START_CLEAN` is refused until the roller has rested 15 min. `STOP` cannot skip it |
| `EMERGENCY_STOP` | A fault is latched. Motors braked. `STOP` clears it; a condition that is still present trips again at once |

## Protection

| Fault bit | Name | Trips when |
|---|---|---|
| `0x01` | Overcurrent | Current > 2.8 A for > 50 ms (both builds; the proto pack also has a 3 A fuse) |
| `0x02` | INA219 | The current sensor fails 3 reads in a row. `STOP` also retries the sensor |
| `0x04` | Limit conflict | Both end-stops pressed, or the end-stop *behind* the carriage is hit (motor or switch wired backwards) |
| `0x08` | Rack skew | Left and right bogies more than 15 mm apart |
| `0x10` | Battery critical | Filtered pack voltage < 3.2 V/cell (9.6 V product, 6.4 V proto) for 2 s |
| `0x20` | Drive stall | Driven but moving at < 25 % of the commanded speed for 1 s (jam, dead encoders, reversed motors), or still faster than 3 mm/s 1.5 s after braking |
| `0x40` | Travel limit | One leg longer than `TRAVEL_MAX` (only if it is set) |
| `0x80` | Unexpected reset | The ESP32 rebooted after a crash, watchdog or brown-out. The robot may be mid-rail, so it waits for `STOP` |

Not faults, but they change behaviour (`warn` bits):

| Bit | Name | Effect |
|---|---|---|
| `0x01` | Battery low | Below 3.5 V/cell (10.5 V / 7.0 V) for 5 s: the robot parks. `START_CLEAN` is refused below 3.6 V/cell (10.8 V / 7.2 V). If no battery is fitted (USB power only), START is refused but no fault is raised |
| `0x02` | Thermal rest | The 15-min roller budget is used up: the robot parks, then sits in `COOLDOWN` |
| `0x04` | Park pending | A park was requested while paused: resuming drives home instead |

**Thermal duty rule** (`docs/design-notes.md`). The enclosed 25GA roller reaches 83 °C after 15 minutes,
so the roller may run for at most 15 minutes in total. The budget refills only after 15 minutes of *continuous*
rest, and short breaks don't count. The rule always applies, because there is no sun sensor. The budget is kept in
RTC memory, so a crash or brown-out reboot does not reset it. A full power-off does.

The roller only ever turns one way. Reversing it makes the chevron sleeve throw grit outward. No code path can
command it backwards.

## Link

- **Wi-Fi:** SoftAP `ARC_GANTRY_SCADA` / `ARC_Control_2026`. Optional station uplink: build with
  `-DARC_STA_SSID=\"name\" -DARC_STA_PASS=\"pass\"`.
- **WebSocket:** `ws://192.168.4.1/ws`.
- **Health:** `GET http://192.168.4.1/health` returns firmware version, build (`product` / `proto`), uptime, reset
  reason, state, faults, warnings, the update state (`"ota"`: `ok`, `trial` or `rolled_back`) and the radio state
  (`"lora"`, `none` on the proto).
- **Firmware update:** `http://192.168.4.1/update` (see above).
- **Telemetry (10 Hz):**
  ```json
  {"v_bat":11.62,"i_mA":840,"p_w":9.76,"state":"ADVANCE_CLEANING","speed":98,"rssi":-61,"fault":0,
   "pass_mm":212.4,"skew_mm":0.4,"lim":0,"warn":0,"duty_s":312,"rest_s":0,
   "set_speed":100,"set_blower":100,"travel_max":0}
  ```
  - `pass_mm`: signed distance since this leg started or resumed.
  - `skew_mm`: left minus right bogie, measured since `START_CLEAN`.
  - `lim`: bit0 = front end-stop, bit1 = rear end-stop.
  - `duty_s` / `rest_s`: roller seconds used of 900, and rest seconds still needed.
  - `set_*` / `travel_max`: the stored setpoints.
- **Refused commands** are answered with `{"event":"rejected","cmd":"START_CLEAN","reason":"battery low: charge the pack"}`.

## Commands

The same commands work over the WebSocket (plain text or `{"cmd":..,"value":..}`) and over the USB serial console
(115200 baud, end each line with Enter). Names are case-insensitive.

| Command | Effect |
|---|---|
| `START_CLEAN` | Start a pass, or resume after `PAUSE` |
| `PAUSE` | Brake and hold |
| `STOP` | Brake, end the pass, clear faults |
| `SPEED_SET:<10-100>` | Traverse speed, % of 0.040 m/s |
| `BLOWER_PWM:<0-100>` | Blower, %. Refused on the proto |
| `TRAVEL_MAX:<mm>` | Longest allowed leg before a fault. Set it to the rail length plus a margin. 0 = off (default) |
| `STATUS` | Serial only: print one telemetry line |
| `COUNTS` / `COUNTS_RESET` | Serial only: encoder counts since boot (or since the reset), for calibration |
| `CAL_CPM:<n>` | Serial only: store the measured counts per metre (at rest). `CAL_CPM:0` = built-in value |
| `LORA` | Serial only, product: radio state and counters |
| `LORA_KEYS:<DevEUI>:<JoinEUI>:<AppKey>` | Serial only, product: store the LoRaWAN keys in flash (at rest) |
| `HELP` | Serial only: list the commands |

Speed, blower and travel limit are saved to flash and survive power-off. Flash is only written while the robot is
stopped, because a write briefly stalls the CPU.

## First bench test (no motors moving)

1. Flash, then open the serial monitor. You should see the firmware version, the reset reason, and the command
   list.
2. On USB power alone, `STATUS` shows `"warn":1`. `START_CLEAN` is refused with `no battery`. That is expected.
3. With the pack connected, `v_bat` should read the pack voltage (11–12.6 V when charged; proto 7.2–8.4 V).
4. Press each end-stop by hand. `lim` should change from 0 to 1 (front) or 2 (rear).
5. In `IDLE` (motors coasting), push the carriage forward by hand. `pass_mm` should rise and `skew_mm` should stay
   near 0. If `skew_mm` runs away, one encoder counts backwards: swap that encoder's A and B wires.
6. Test an update over Wi-Fi before the board goes into the tray: change nothing, rebuild, and upload it with
   `pio run -e ota -t upload`. The serial log should show `[OTA] new firmware on trial`, then, once you open
   `/health` or type a command, `[OTA] firmware 2.2.0 kept`.
7. Lift the wheels off the rail and send `SPEED_SET:20`, then `START_CLEAN`. Both wheels should turn forward. If the
   robot reports `DRIVE_STALL` or `LIMIT_CONFLICT`, a motor or encoder is wired backwards. Send `STOP`.

## Known gaps

- **Not run on the rails yet.** PID gains, current thresholds and battery limits come from the design numbers and a
  simple plant model. They still need checking on the 1 m rail testbed.
- **Drive constants are model values** (wheel rolling diameter, encoder pulses, gearbox ratio, load factor).
  Calibrate counts per metre on the rails before trusting distances, the skew trip or the travel limit.
- **Proto edge-spike current (1.3 A) is a model value.** The end-stops are the main reversal signal; check the
  current with `STATUS` while the carriage pushes a stop and adjust `EDGE_SPIKE_CURRENT_MA`.
- **The LoRaWAN driver has not talked to a real RAK3172 yet.** It follows the RUI3 AT command set and is tested
  against scripted replies. Check on the bench: the reply format of `AT+TXP=?`, that index 8 gives 14 dBm with the
  real antenna gain, and a join through a gateway.
- **The Wi-Fi update has not run on a real ESP32 yet.** It builds, its rules are unit-tested, and it uses the
  ESP32's standard roll-back mechanism, but test it on the bench (step 6 above) before relying on it.
- **Charging:** the product charges through its DC jack. The proto has no jack: take the cells out and use a
  Li-ion charger. The firmware cannot see the charging temperature.
