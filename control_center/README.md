# A.R.C. Control Center

The operator station for the robot: a Qt 6 / C++20 desktop app for Linux (KDE Plasma first, any desktop works).
It talks to the robot over its Wi-Fi (`ARC_GANTRY_SCADA`, `ws://192.168.4.1/ws`) or a USB cable, and has a
built-in simulator, so everything can be tried without a robot.

```bash
# build it first (below), then from control_center/:
build/bin/arc-control-center                          # connects to the robot's Wi-Fi
build/bin/arc-control-center --sim                    # with the built-in simulator
build/bin/arc-control-center --host 10.0.0.42         # a robot (or arc-robot-sim) at another address
build/bin/arc-control-center --serial /dev/ttyUSB0    # Windows: --serial COM3
build/bin/arc-control-center recording.jsonl          # replay a recording
```

### What it does

| Page | |
|---|---|
| **Overview** | What the robot is doing in plain words, the carriage drawn on the rail (with the cleaned stretch of panel), battery with charge estimate and time to the low-battery park, current against the trip limits, speed, rack skew, the roller's 15-minute thermal budget, faults and warnings with what to do about each, the setpoints the robot has stored, and the last minute of current and voltage. Start (F5), Pause (F6), **STOP (Esc, from anywhere)**. Start is greyed out with the reason when the firmware would refuse it (fault latched, thermal rest, low battery, USB power only). |
| **Telemetry** | Six synchronised charts (battery, current, power, speed, skew, position) with the robot's state shaded behind them and the firmware's limits drawn in. Scroll to zoom, drag to look back, hover for values. CSV and PNG export. |
| **Program** | Cleaning jobs: N passes, now or at a set time, waiting out the roller's thermal rest between passes and repeating a pass the thermal rule cut short. Shows how long it will take, rests included. |
| **Runs** | Every cleaning run is saved by itself: result (completed, parked, fault, stopped, link lost), distance, energy, battery, peak current, skew, events, and the full telemetry. Replay it, or export a dated **PDF report**. |
| **Journal** | Every state change, fault, warning, command, refusal and link event, searchable, also written to a daily log file. |
| **Console** | Type commands by hand. Each one is checked against the firmware's own parser rules before it is sent, with the robot's refusals and log lines shown. Inspector for the latest telemetry frame. |
| **Commissioning** | The first bench test as a checklist that ticks itself off from live telemetry (sensor, battery, both end-stops, encoders, drive test with the wheels lifted, Wi-Fi update), with wiring hints when a check fails and a PDF record. **Distance calibration** against a tape measure (the firmware's wheel constants are still placeholders), and the travel-limit helper. |
| **Firmware** | Version, uptime and the reason for the last restart (crash, brown-out, watchdog) from `/health`. **Firmware update over Wi-Fi** with the firmware's trial-and-roll-back: checks the `.bin` is an A.R.C. ESP32 image that fits, uploads it, then watches the trial until the robot keeps it or goes back. Link diagnostics. |
| **Simulator** | A virtual robot on this computer: the firmware's own `GantryController` (state machine, safety supervisors, thermal rule, battery protection) driving the carriage model from the firmware's unit tests, on the same endpoints as the ESP32. Break things on purpose (jammed bogie, unplugged encoder, reversed motor, broken or stuck end-stop, weak brake, dead current sensor, drag, extra load, brown-out, a firmware update that crashes) and speed time up to 60×. |

Also: several robots (each with its own address, rail and calibration), desktop notifications (faults, finished
runs, lost link, ready after rest), the computer is kept awake while the robot cleans, a tray icon that shows the
state, light and dark themes, and Ctrl+1…9 for the pages.

Data lives in `~/.local/share/ProjectARC/arc-control-center/` (runs, recordings, journal) and settings in
`~/.config/ProjectARC/arc-control-center.conf`.

### Simulator on its own

`arc-robot-sim` serves the same endpoints for other tools, scripts or a second computer:

```bash
control_center/build/bin/arc-robot-sim --port 8765 --warp 10       # then: --host 127.0.0.1:8765
control_center/build/bin/arc-robot-sim --bind 0.0.0.0 --rail 1.5    # reachable from other machines
```

### Build and test

```bash
cd control_center
cmake -S . -B build -G Ninja && cmake --build build
ctest --test-dir build --output-on-failure     # 7 suites, about 30 s; most run against the simulator
sudo cmake --install build                     # optional: menu entry, icon and AppStream metadata
```

The firmware's thresholds (`firmware/lib/arc_core/src/arc_config.h`) and its control logic are compiled in, so the
limits shown and the simulator always match the firmware in the same checkout. If PlatformIO has downloaded
ArduinoJson (run `pio test -e native` in `firmware/` once), the simulator also uses the firmware's own command parser.

| Path | |
|---|---|
| `src/core/` | Link (Wi-Fi WebSocket, USB serial, replay), protocol, robot model, battery and position estimates, runs, journal, programs, commissioning, firmware update. No widgets. |
| `src/sim/` | The simulator: firmware logic + plant model + HTTP/WebSocket server, and `arc-robot-sim`. |
| `src/ui/` | Main window, pages, widgets (rail view, charts, tiles), PDF reports, desktop integration. |
| `tests/` | Unit tests and end-to-end tests against the simulator, including a GUI smoke test. |

It builds on Linux (qt6-base, qt6-websockets, qt6-svg, CMake) and on Windows (MSVC 2022 + Qt 6.5+). On Windows the
USB link uses `COM` ports (the ESP32 DevKitC needs the Silicon Labs CP210x driver), notifications appear from the
tray icon, and the computer is kept awake through Windows' own power settings. Data lives in
`%APPDATA%\ProjectARC\arc-control-center\` and settings in the registry.
