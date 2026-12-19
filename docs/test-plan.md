# Test plan: first robot

Write down every result, with the date and a photo.

## Before power

| Check | Pass |
|---|---|
| Charge both cells in a Li-ion charger, out of the robot | Each 4.1 to 4.2 V, within 0.05 V of each other |
| Battery holder, both cells in | About 8.2 to 8.4 V across its leads |
| Short between the motor supply and ground (cells out) | No steady beep on the multimeter |
| Buck converter, ESP32 unplugged | 5.0 V |

## First power-up

Follow section 6 of the [wiring guide](../firmware/PROTO_WIRING.md), wheels off the rails. Type `STATUS` first. If `v_bat`
is below 7.2 V, stop and charge the cells.

## Roller

| Check | Pass |
|---|---|
| Collar bore (caliper) | 40.0 mm for the first robot |
| Collars on the pipe | Don't turn by hand, and meet in the middle with no gap |
| Roller between the side plates | Spins freely, touches nothing |

If the collars are 41.2 mm ones, there is about 0.6 mm of space all round. Tape wrapped evenly on the pipe should fill it.
We have not tried this yet.

## Glass holders

These still have to be designed. The numbers from the CAD model:

- The glass is 296 mm wide and 3.2 mm thick. It lies between the two rails, with 0.6 mm to spare on each side.
- Its top face has to be 13.6 mm above the top of the rails, so its underside is 10.4 mm above them.
- Nothing may stick up above the glass, and nothing may touch the wheels or the side plates, which run along the rails.
- Holders can come up from below or fix to the ends of the rails, outside the robot's travel.
- All holders must be the same height. The gap between the roller's plastic ribs and the glass is only 1.1 mm.

## Drive grip

| Check | Pass |
|---|---|
| Hold the motor and twist the printed wheel | No play on the shaft |
| Drive 1 m and compare `COUNTS` with a tape measure, three times each way | 2 % slip or less (target) |

If the wheel slips on the shaft, fit a spare. If it slips on the rail, push the bottom wheels up harder and clean the rail
with alcohol. A 600 mm rail is too short for the 1 m test, so use 400 mm or join two rails.

## Calibration

The distance per encoder count is calculated, not measured. Follow "Calibrating the drive" in the
[firmware README](../firmware/README.md).

## Cleaning

1. Weigh a spoonful of fine dry dust and spread it evenly on the glass.
2. Photograph it from a fixed spot.
3. Run one pass and photograph it again from the same spot.
4. Collect and weigh what is left. Do it three times.
