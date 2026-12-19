# A.R.C. (Autonomous Robotic Cleaner)

A small robot that cleans solar panels without water. It rides on two aluminium rails along the panel and sweeps the
dust off with a spinning microfibre roller. We designed it for solar parks in Rajasthan, where washing panels uses water
the desert doesn't have.

![CAD render of the desert version on a panel row](docs/media/a1_main.png)

*This is a CAD render of the desert version, not a photo.*

## Where it stands

There are two versions in this repository.

| | First robot ("proto") | Desert version ("product") |
|---|---|---|
| State | Built, but it has not run yet | Designed only, never built |
| Frame | PETG prints on a 2020 beam | PA-CF and ASA prints, sealed box |
| Electronics | ESP32 board and modules on a perfboard | Own PCB |
| Battery | 2 × 18650 cells (7.4 V) | 3S Li-ion pack (11.1 V) |
| Cleaning | Roller | Roller and air knife |
| Mass (from CAD) | about 1.2 kg | about 1.65 kg |

### What went wrong on demo day

- **It did not start.** We fitted new battery cells without charging them. They were below the 7.2 V the firmware needs, so
  it refused to run. New cells have to be charged first.
- **The roller did not fit.**
- **There was no glass to clean.** The glass and its holders were missing from our parts list.

### What is left

- [ ] Charge the cells and get through the first power-up
- [ ] Fix the roller
- [ ] Design and print holders for the glass
- [ ] Calibrate the drive on the rails
- [ ] First cleaning pass, on video
- [ ] Measure how much dust it removes

Nothing here has been tested in the field. Speeds, temperatures and masses come from the CAD and from calculations unless
we say we measured them.

## What's in here

| Folder | Contents |
|---|---|
| [`docs/build-manual/`](docs/build-manual/index.html) | Picture-by-picture manual for the first robot. Download it and open it in a browser |
| [`docs/parts-list.md`](docs/parts-list.md) | What to buy for the first robot |
| [`docs/test-plan.md`](docs/test-plan.md) | Checks to do before and after it runs |
| [`docs/design-notes.md`](docs/design-notes.md) | Why the desert version looks the way it does |
| [`firmware/`](firmware/README.md) | ESP32 firmware (PlatformIO), plus the [wiring guide](firmware/PROTO_WIRING.md) |
| [`control_center/`](control_center/README.md) | Qt desktop app to drive the robot. It has a simulator, so you can try it without one |
| [`hardware/cad/`](hardware/cad/README.md) | STEP, STL, drawings and the CAD source |
| [`hardware/pcb/`](hardware/pcb/README.md) | Circuit board for the desert version (KiCad) |

## Build one

1. Read the [parts list](docs/parts-list.md). Don't skip the battery charger.
2. Print the parts in [`hardware/cad/stl/first-robot/`](hardware/cad/stl/).
3. Follow the [build manual](docs/build-manual/index.html) and the [wiring guide](firmware/PROTO_WIRING.md).
4. Flash the firmware: `cd firmware && pio run -e proto -t upload`.
5. Go through the [test plan](docs/test-plan.md).

The Wi-Fi password in the firmware is public now that the code is. Change `AP_PASS` and `ARC_OTA_PASS` in
`firmware/src/main.cpp` before you use the robot anywhere other people are.

## How it was made

Designed, built and tested by our team. AI tools were used heavily for the code, CAD and docs.

## Licence

Software (`firmware/`, `control_center/` and the Python CAD source): [MIT](LICENSE). Hardware designs (the rest of
`hardware/`): [CERN-OHL-P-2.0](hardware/LICENSE). You can use, change and sell both. Keep the notices.
