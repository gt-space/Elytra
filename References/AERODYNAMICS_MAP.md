# The Aerodynamics Map

`Resources/AERODYNAMICS_MAP.h5` has everything that the air does to Elytra. To use better data, write a file
in this format and replace it. No code changes.

The tables can have any number of points, at any spacing. Angles are in radians and lengths are in meters.

## Groups

| Group | Axes, in order | Outputs |
| --- | --- | --- |
| `body` | `mach`, `angle_of_attack`, `station` | `normal`, `axial` |
| `surfaces/<surface>/<table>` | Any of the ones below | Any of the six below |
| `base` | `mach` | `power_on_credit` |
| `stability` | `mach` | `center_of_pressure` [m] |
| `reference` | none | `area` [m^2], `diameter` [m] |

Each group is a FullFlow map, with `axes/` and `outputs/` inside. All coefficients use the reference area, and
moments also use the diameter.

**`body`** is the vehicle without its movable surfaces. Each station has its share, so the stations add up to
the whole.

- `station` is the distance behind the nose tip.
- `axial` is with the engine off, and has the base drag in the last station.

**`base`** is how much a firing engine takes off the base drag.

**`stability`** is the center of pressure of the whole vehicle at a small angle of attack, behind the nose tip.
It is only for the static margin, and does not change the flight.

## Movable Surfaces

Each surface in `SURFACES` in `Vehicle.py` has a group with its name, such as `surfaces/Fin 1`. It can have one
table or many. **They are added together**, so each table can be one effect.

The axes of a table say what it depends on:

| Axis | Meaning |
| --- | --- |
| `mach` | Mach number |
| `angle_of_attack` | Between the body and the air |
| `wind_angle` | From the surface to the side of the body that faces the wind, from -π to π. It is 0 when the surface is on that side. Positive is the way that a positive roll turns. |
| The name of a surface, such as `Fin 1` | The angle of that surface. Positive gives a positive roll. It includes what rolling does. |

A table can use the angle of any surface, and of more than one. Data for what Fin 2 does to Fin 1 is a table in
`surfaces/Fin 1` with an axis named `Fin 2`.

The outputs are the force on the surface, and its moment about the nose tip:

| Direction | Force | Moment |
| --- | --- | --- |
| Forward along the body. Drag is negative. | `force_forward` | `moment_forward` |
| Outward along the surface | `force_outward` | `moment_outward` |
| Around the body, the way that a positive roll turns | `force_around` | `moment_around` |

For a surface on the +y side, these are the body x, y and z axes. They do not turn with the angle of the
surface. An output that is left out is zero.

What a surface does to the body next to it goes in the tables of that surface.

An angle past the end of a table uses the last one. A Mach number past the end is an error.

**Too many combinations?** Six surfaces with five angles each make 15,625 combinations, at every Mach number and
angle of attack. Turning one surface at a time needs 25. Put surfaces in one table only where they change what
each other does.

## What Fills It Today

Each fin has four tables, and the fins are all the same. Each table has a multiplier in `Vehicle.py`, for a
Monte Carlo.

| Table | What it is | Source | Multiplier |
| --- | --- | --- | --- |
| `fin force` | A straight fin at an angle of attack | RASAero II | `FIN_FORCE_FACTOR` |
| `drag` | Drag of a fin | RASAero II | `DRAG_FACTOR`, which the body also uses |
| `fin deflection` | What turning or rolling adds | Taken to act like the same angle of attack. Probably 20 to 30% too strong | `FIN_DEFLECTION_FACTOR` |
| `body shielding` | Roll from the body blocking the air to some fins | A formula for another rocket, the Aerobee 150. A rough guess, up to 12.6° | `BODY_SHIELDING_FACTOR`, which starts at 0 |

The body is from RASAero II too, and `BODY_FORCE_FACTOR` multiplies its force across. All of it is from
`dragmodel.h5`, at 30 µm finish and sea level at every Mach number. Over 15° the slope is held, with crossflow
added on the body.

**With better data**, leave out the tables that it replaces, and remove their multipliers. A table that has no
multiplier is used as it is. The multipliers do not change the static margin.

## What It Leaves Out

- One fin changing the air on the next.
- The wake of the canards on the fins.
- Thinner air at altitude.

Some effects cannot go in a map like this one: the time that a wake takes to reach the fins, how it twists in a
fast roll, and bending.
