# The Aerodynamics Map

`Resources/AERODYNAMICS_MAP.h5` has everything that the air does to Elytra. To use better data, write a file
in this format and replace it. No code changes.

The tables can have any number of points, at any spacing. Angles are in radians and lengths are in meters.

## Tables

| Group | Axes, in order | Outputs |
| --- | --- | --- |
| `body` | `mach`, `angle_of_attack`, `station` | `normal`, `axial` |
| `fin` | `mach`, `angle_of_attack`, `wind_angle`, `deflection` | `normal`, `axial`, `station`, `radius` |
| `base` | `mach` | `power_on_credit` |
| `reference` | none | `area` [m^2], `diameter` [m] |

Each group is a FullFlow map, with `axes/` and `outputs/` inside. All coefficients use the reference area.

**`body`** is the vehicle without fins. Each station has its share, so the stations add up to the whole.

- `station` is the distance behind the nose tip.
- `axial` is with the engine off, and has the base drag in the last station.

**`fin`** is one fin, with the body and the other fins there. All four fins use it.

- `angle_of_attack` is between the body and the air.
- `wind_angle` is from the fin to the side of the body that faces the wind, from -π to π. It is 0 when the fin
  is on that side, and ±π when it is behind the body. Positive is the way that a positive roll turns.
- `deflection` is the fin's own angle. Positive gives a positive roll. It includes what rolling does.
- `normal` is the force across the fin. Positive gives a positive roll.
- `axial` is the force toward the tail.
- `station` and `radius` are where the force acts, behind the nose tip and out from the centerline.

**`base`** is how much a firing engine takes off the base drag.

An angle past the end of a table uses the last one. A Mach number past the end is an error.

## What Fills It Today

| | Source |
| --- | --- |
| Body and fin at small angles | RASAero II, from `dragmodel.h5`, at 30 µm finish and sea level at every Mach number |
| Fin deflection | Taken to act like the same angle of attack. Probably 20 to 30% too strong |
| Wind angle | Only turns the force. The body does not shield a fin, so wind gives no roll |
| `radius` | The middle of the fin's area |
| Angles over 15° | The slope is held, with crossflow added on the body |

`FIN_FORCE_FACTOR` in `Vehicle.py` scales the normal force of the fins, for a Monte Carlo.

## What It Leaves Out

- A turned fin changing the air on the fin next to it.
- The wake of the canards on the fins.
- Thinner air at altitude.
