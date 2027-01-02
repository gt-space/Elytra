# Elytra

A flight of Elytra with [spaceshot](https://github.com/gt-space/spaceshot) and [FullFlow](https://github.com/saakethramoju/FullFlow).

```sh
python3 -m pip install -r requirements.txt
python3 Flight.py           # one flight, saved to Flight.h5
python3 Dispersion.py       # a Monte Carlo, saved to Dispersion.h5
```

| File | What it has |
| --- | --- |
| `CONFIGURATION.py` | Every number that can be changed |
| `Vehicle.py` | The network, the shared States and the tracks |
| `Environment.py` | Earth, gravity, atmosphere and terrain |
| `Aerodynamics.py` | The force of the air at each station of the body, and on each movable surface |
| `Commodities.py` | Where the propellants and gases are in their tanks, and the mass properties |
| `Dynamics.py` | The forces on the vehicle, and its motion |
| `Pressurization.py`, `Tanks.py`, `Engine.py` | The fluid system |
| `Controls.py`, `Sequences.py` | Bang-bang, switch valves, main valves and apogee |
| `Generators/` | Makes the maps in `Resources`. See [Generators/README.md](Generators/README.md) |

`LAYOUT_MAP.h5` and `BILL_OF_MATERIALS.csv` have the mass, center of gravity and inertia of each section, and the shape of each tank, from the vehicle sizer. They are to be replaced by the ones from the CAD.

`AERODYNAMICS_MAP.h5` is described in [References/AERODYNAMICS_MAP.md](References/AERODYNAMICS_MAP.md). Another one in the same format can replace it.
