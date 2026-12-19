<div align="center">

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/media/logo_dark.svg">
  <img src="docs/media/logo_light.svg" width="380" alt="A.R.C." />
</picture>

**Autonomous Robotic Cleaner: a robot that cleans solar panels without water**

[![Licence: view and test only](https://img.shields.io/badge/Licence-view%20and%20test%20only-555.svg?style=flat-square)](LICENSE)
[![Firmware: ESP32](https://img.shields.io/badge/Firmware-ESP32%20%2F%20FreeRTOS-00599C?style=flat-square)](firmware/)
[![PCB: KiCad 10](https://img.shields.io/badge/PCB-KiCad%2010-314CB0?style=flat-square)](hardware/pcb/)
[![Control Center: Qt6](https://img.shields.io/badge/Control%20Center-C%2B%2B20%20%2F%20Qt6-41CD52?style=flat-square)](control_center/)

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/media/desert_robot_dark.webp">
  <img src="docs/media/desert_robot_light.webp" width="100%" alt="CAD render of the desert version on a row of panels" />
</picture>

<sub>CAD render of the desert version.</sub>

</div>

A.R.C. rides two aluminium rails along a solar panel and sweeps the dust off with a spinning microfibre roller. We
designed it for solar parks in Rajasthan, where washing panels uses water the desert doesn't have.

<!-- Your story goes here, in your own words: where the idea came from, the team, the first build, demo day, the award.
     Add real photos of the robot to docs/media/. Delete this comment when you are done. -->

---

## Two robots

<div align="center">

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/media/first_robot_dark.webp">
  <img src="docs/media/first_robot_light.webp" width="100%" alt="CAD render of the first robot on its rails" />
</picture>

<sub>The first robot. This is a CAD render, not a photo.</sub>

</div>

| | First robot (`proto`) | Desert version (`product`) |
|---|---|---|
| State | **Built, but it has not run yet** | **Designed only, never built** |
| Frame | PETG prints on a 2020 beam | PA-CF and ASA prints, sealed box |
| Electronics | ESP32 board and modules on a perfboard | Own circuit board with a LoRaWAN radio |
| Battery | 2 × 18650 cells (7.4 V) | 3S Li-ion pack (11.1 V) |
| Cleaning | Roller | Roller and air knife |
| Mass, from CAD | 1.22 kg | 1.64 kg |

Nothing here has been tested in the field. Speeds, temperatures and masses come from the CAD and from calculations unless
we say we measured them.

## Repository

```
firmware/            ESP32 firmware (PlatformIO) and the wiring guide
control_center/      Qt6 desktop app with a built-in simulator
hardware/
  cad/               STEP, STL, drawings and the CAD source
  pcb/               circuit board for the desert version (KiCad 10)
docs/                build manual, parts list, test plan, design notes
```

| Path | What it is |
|---|---|
| [`docs/build-manual/`](docs/build-manual/index.html) | Picture-by-picture manual for the first robot. Download it and open it in a browser |
| [`docs/parts-list.md`](docs/parts-list.md) | Everything the first robot needs |
| [`docs/test-plan.md`](docs/test-plan.md) | Checks before and after it runs |
| [`docs/design-notes.md`](docs/design-notes.md) | Why the desert version looks the way it does |
| [`firmware/`](firmware/README.md) | How the firmware works, and the [wiring guide](firmware/PROTO_WIRING.md) |
| [`control_center/`](control_center/README.md) | What the desktop app does and how to build it |
| [`hardware/cad/`](hardware/cad/README.md) | Which file to open or print |
| [`hardware/pcb/`](hardware/pcb/README.md) | Pin map and what to check before ordering |

## Desert version at a glance

| | |
|---|---|
| Rails | 2 × 2020 V-slot, 317.2 mm apart |
| Drive | 2 × N20 motors with encoders, one per side. A switch at each end of the rail |
| Roller | 320 mm wide. Two spiral collars sweep the dust towards the middle, with replaceable microfibre strips |
| Air knife | Small blower through a 0.65 mm slit, aimed just behind the roller |
| Box | Cord seal, breather and sun shield. IP65 is the target, not tested |
| Cooling | Heat leaves through an aluminium bar to a heatsink outside, so no air enters the box |
| Electronics | ESP32, 3 × DRV8871 motor drivers, INA219 current sensor, RAK3172 LoRaWAN radio |

Heat model at 50 °C air, 75 °C glass and full sun:

| Location | Modelled | Limit |
|---|---:|---:|
| Battery | 53 °C | 60 °C |
| Motor drivers | 81 °C | 85 °C |
| Roller motor after 15 minutes | 83 °C | 110 °C |

## Firmware

- **Control loop:** 100 times a second on one core. Wi-Fi and the USB console run on the other.
- **Cleaning pass:** out along the rail, reverse at the end switch, back home.
- **It stops by itself** on overcurrent, a jam, a crooked carriage, a dead sensor or a critical battery. If the battery is
  only getting low, it drives home first.
- **It won't start below 7.2 V** (first robot). Charge the cells first, even new ones.
- **Roller rest:** 15 minutes of running, then 15 minutes off.
- **Updates over Wi-Fi:** a new version that fails its trial rolls back. Not tried on a real robot yet.

```bash
cd firmware
pio run -e proto              # build for the first robot
pio run -e proto -t upload    # flash over USB
pio test -e native -e native_proto    # 140 tests on a PC, no robot needed
```

## Control Center

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/media/control_center_dark.png">
  <img src="docs/media/control_center_light.png" width="100%" alt="Control Center connected to the simulator" />
</picture>

The desktop app drives the robot, plots its telemetry, saves each run and updates the firmware. Its simulator runs the
robot's own control code, so you can **try it without a robot**:

```bash
cd control_center
cmake -S . -B build -G Ninja && cmake --build build
build/bin/arc-control-center --sim
```

## Circuit board

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/media/circuit_board_dark.webp">
  <img src="docs/media/circuit_board_light.webp" width="100%" alt="KiCad render of the circuit board in black" />
</picture>

Two layers, 95 × 78.5 mm with the radio tab. The design-rule check shows no errors. It has never been manufactured. The
first robot uses a perfboard.

## What went wrong on demo day

1. **It did not start.** We fitted new battery cells without charging them. They were below the 7.2 V the firmware needs,
   so it refused to run.
2. **The roller did not fit.**
3. **There was no glass to clean.** The glass and its holders were missing from our parts list.

## What is left

- [ ] Charge the cells and get through the first power-up
- [ ] Fix the roller
- [ ] Design and print holders for the glass
- [ ] Calibrate the drive on the rails
- [ ] First cleaning pass, on video
- [ ] Measure how much dust it removes

## Building it

These are the steps we follow ourselves. Building your own needs our permission first (see [Licence](#licence)).

1. Read the [parts list](docs/parts-list.md). Don't skip the battery charger.
2. Print the parts in [`hardware/cad/stl/first-robot/`](hardware/cad/stl/).
3. Follow the [build manual](docs/build-manual/index.html) and the [wiring guide](firmware/PROTO_WIRING.md).
4. Flash the firmware and go through the [test plan](docs/test-plan.md).

The Wi-Fi password in the firmware can be read by anyone who can see this code. Change `AP_PASS` and `ARC_OTA_PASS` in
`firmware/src/main.cpp` before you use the robot around other people.

## How it was made

Designed, built and tested by our team. AI tools were used heavily for the code, CAD and docs.

## Licence

**This is not open source.** You can read everything, download it, and run the software privately to test it.
You may not fork, share, change, build, sell or reuse any of it without written permission. See [LICENSE](LICENSE).
