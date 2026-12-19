# Design notes: desert version

This version has been designed but not built. The temperatures come from a simple heat model
([`desert_thermal.py`](../hardware/cad/src/desert_thermal.py)), good to about ±5 to 10 °C. None of them are measured.

Design case: 50 °C air, 75 °C glass, 1,100 W/m² sun, fine dust, no water.

## Heat

| Box design | Battery | Motor drivers |
|---|---:|---:|
| Smoked plastic lid | 102 °C | 142 °C |
| White lid | 75 °C | 115 °C |
| White lid and sun shield | 63 °C | 103 °C |
| White lid, foil-lined shield, heatsink | 53 °C | 81 °C |
| Limit | 60 °C | 85 °C |

Only the last one stays under both limits. Heat from the drivers goes through the circuit board into an aluminium bar, out
through the back wall and into a finned heatsink. No air enters the box, so no dust does either.

The roller motor is sealed in its own housing and reaches about 83 °C after 15 minutes. So the firmware allows 15 minutes
of roller time, then makes it rest for 15.

## Dust

- The lid seals on a 2 mm silicone cord in a groove. Target: IP65, not tested.
- A breather lets pressure out but keeps dust out. Without one, the box pumps dusty air as it heats and cools.
- Cables go through rubber grommets, bearings are the rubber-sealed type, and brushes wipe the rails ahead of the wheels.

## Roller

- Two TPU collars with spiral ribs slide onto a pipe. They are mirror images, so they sweep dust towards the middle and
  their sideways forces cancel.
- Microfibre strips go on the ribs. Only the strips touch the glass. The ribs stop 1.1 mm above it.
- It must only turn one way. In reverse it throws dust outward, so the firmware has no reverse for it.
- A TPU comb behind the roller knocks dust out of the microfibre.

## Air knife

A small blower pushes air through a 0.65 mm slit aimed just behind the roller, to carry off what the roller lifts.

## A mistake we caught

In an earlier version the drive shaft ran through the wheel's own bearings, so the wheel would have spun freely without
pulling the robot. The shaft now runs in a bearing in the side plate and is pinned to the wheel.

## Not settled yet

- Real temperatures, and whether the lid seal works
- Whether the microfibre tape holds on hot glass
- Whether a dry roller scratches the glass
- Patents: nobody has checked this design against existing ones. Check before you sell anything based on it
