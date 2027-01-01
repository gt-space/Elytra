# Elytra and the Vehicle Sizer

What differs between this simulation and [Vehicle-Sizer](https://github.com/gt-space/Vehicle-Sizer), how much each
difference matters, and what to change to compare the two.

The sizer configuration is its default, `Configs/Pressurefed/flight_pressure_fed_search12_best.yaml`, which is the
vehicle that Elytra came from. `Sizer_CODR_Config.yaml` in this folder is an older copy. Its wind, drag factor,
canard drag and tank heating are different.

## Result

Apogee above sea level:

| | Elytra | Sizer |
| --- | --- | --- |
| Everything on | 133.2 km | 131.5 km |
| No wind, canards or extra drag factor | 134.8 km | 148.0 km |
| The same, with Elytra on the sizer's values | 142.9 km | 148.0 km |

The first row looks close only because large differences cancel out. In the last row, the speeds match within 1 %
until just before engine cutoff. The last 5 km is not explained yet.

Elytra shut down with 0.5 L left in a tank in the first two rows. It has since changed to 0.01 L, which raises the
first row to 135.4 km.

## What Differs

| | Item | Elytra | Sizer | Effect on apogee |
| --- | --- | --- | --- | --- |
| 1 | Canards | None | Lift and drag of 2 canards | -8.0 km |
| 2 | Wind | `wind_0336` | `RAP_HWM.csv`, in one direction | -5.3 km |
| 3 | Pressurant heat loss | Collapse factors of 1.4 and 1.1 | None during the flight | +4.3 km |
| 4 | Extra drag factor | None | 1.1 | -3.0 km |
| 5 | Shutdown | Was 0.5 L, now 0.01 L | When a tank is empty | +2.2 km, now done |
| 6 | Pressurization | Bang-bang, 0.030 and 0.015 in² orifices | Regulators, 0.224 and 0.136 in² | +1.9 km |
| 7 | Dry mass | 202.8 kg | 203.6 kg | -0.8 km |
| 8 | Engine and fuel | Below | Below | +0.7 km together |

The effect is what happens to the apogee with the sizer's value. Items 1, 2 and 4 come from turning each one off in the
sizer. The others come from changing Elytra one step at a time, so the order matters a little.

The atmosphere and the rotation of the Earth also differ, by about 1 km together.

**Engine and fuel.** Change these together, since the sizer made its engine for its fuel:

| | Elytra | Sizer |
| --- | --- | --- |
| Throat area | 17.848 in² | 16.725 in² |
| Expansion ratio | 5.012 | 4.542 |
| Ox injector CdA | 0.4435 in² | 0.4113 in² |
| Fuel injector CdA | 0.2376 in² | 0.2291 in² |
| Ox tank pressure | 343.8 psi | 340.0 psi |
| Fuel tank pressure | 361.7 psi | 358.6 psi |
| Fuel density | 808 kg/m³, RP-1 | 747 kg/m³, n-dodecane |
| Fuel tank volume | 126.8 L | 137.0 L |

**Dry mass.** Four parts differ:

| | Elytra | Sizer |
| --- | --- | --- |
| Nosecone | 35.86 kg | 34.72 kg |
| Oxidizer tank | 28.07 kg | 27.82 kg |
| Fuel tank | 19.95 kg | 21.13 kg |
| Fin can | 9.44 kg | 10.44 kg |

**The same in both:** propellant masses, COPV pressure, temperature and volume, feed system CdA, engine efficiencies,
launch site, and the shape of the nose, body and fins.

## What Not to Copy

Some of these make the sizer look better than the real vehicle:

- **Collapse factors.** The sizer uses them to size its regulators, and then leaves them out of the flight. Elytra's
  COPV runs low early, and the chamber pressure falls from 265 to 164 psi during the burn, against 197 psi in the sizer.
  This is a question about the design, not only about the model.
- **Fuel.** n-Dodecane is a stand-in for RP-1, and 7 % less dense.
- **Canard drag.** Most of the 8 km comes from `cd0: 0.2`. The default in the sizer's own code is 0.01.

## Shutdown in the Sizer

There are no main valves. The engine burns until the first tank is empty, at about 0.00001 kg of liquid. Thrust then
drops to zero at once, and every fluid is frozen for the rest of the flight (`fluid_solve_post_shutdown: false`). What is
left stays on board.

It cannot shut down early or on a command, leave a set amount of propellant, close one valve before the other, or close
a valve gradually.

Elytra's valves now close at 0.01 L, which is nearly the same. That is 11 g of ox or 8 g of fuel, and going down to
0.001 L adds only 0.04 km. What is left in the other tank still differs, because of the mixture ratio:

| | First empty | Left in the other tank |
| --- | --- | --- |
| Elytra | Fuel | 3.9 kg of ox |
| Sizer | Ox | 0.2 kg of fuel |

## How the Numbers Were Made

- The sizer's fluid and combustion tables are not in its repository. They were replaced with CoolProp, and with the
  sizer's own RocketCEA functions, frozen from the throat (`nfz: 2`).
- The drag deck in the sizer's repository is an older one that does not cover this fin span. Both simulations used
  `AERODYNAMICS_MAP.h5` instead.
- The sizer kept its 15 m launch rail. Elytra has none. Without the rail, the sizer's own wind takes the angle of attack
  past 15°, and it stops.
- The sizer flies in one plane. Elytra moves in every direction.

A run of the sizer with its own tables can differ a little from this.
