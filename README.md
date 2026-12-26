# spaceshot Against RocketPy

The same rockets flown by [spaceshot](https://github.com/gt-space/spaceshot) and by [RocketPy](https://github.com/RocketPy-Team/RocketPy).

```sh
python3 -m pip install -r requirements.txt
python3 Validation.py       # a solid and a liquid rocket, three flights each
python3 Staging.py          # one that separates into two pieces
python3 Dispersion.py       # random flights
```

Both programs get the same dry mass properties, thrust, air and aerodynamic coefficients. Each one works out the rest by itself. There is no launch rail in either one, so the rockets are already flying at the start.

## Results

How far apart the nose tips are at the end:

| Flight | Height | Apart |
| --- | --- | --- |
| Solid rocket after 25 s, with no air | 10.8 km | 0.33 m |
| With drag | 4.6 km | 0.34 m |
| With drag, lift and wind | 4.5 km | 0.28 m |
| Liquid rocket after 40 s, with no air | 24.8 km | 2.9 m |
| With drag | 12.5 km | 0.87 m |
| With drag, lift and wind | 13.0 km | 0.34 m |
| Upper stage, 10 s after separation | 3.4 km | 0.19 m |
| Booster, 10 s after separation | 3.2 km | 0.19 m |
| Ten random flights after 15 s | 3.5 to 4.1 km | 0.09 to 0.84 m |

## Where They Differ

These were each checked against an answer that was worked out separately, and spaceshot had it right.

- **Leftover propellant.** RocketPy flies a liquid rocket as if everything in its tanks burns. With 6% of the propellant and the pressurant left over, its mass flow is 15.5% too high, and the liquid rocket ends up 370 m away with no air. `FIX_ROCKETPY_MASS_FLOW` gives it the mass flow that its own tanks add up to, which is how the results above were made.
- **Changing thrust.** RocketPy leaves out how quickly the center of gravity speeds up, since it takes that from a table with straight lines between the points. The solid rocket is about 0.05 m/s faster while it burns.

These are left out by RocketPy on purpose, or kept out of the comparison:

- **A round Earth.** RocketPy has a flat one. `FLAT_EARTH` gives spaceshot the same.
- **The turning Earth, in how a rocket turns.** The noses are about 0.04 degrees apart after 25 s.
- **A center of gravity off of the centerline.** With a different mass for each fin, the random flights are up to 16 m apart. The fins share one mass here.

What this does not cover: a launch rail, canards, roll from the fins, slosh, a parachute, and the part of the normal force that grows with the square of the angle.

## Files

| File | What it has |
| --- | --- |
| `CONFIGURATION.py` | The start of the flight, the wind and the settings |
| `SolidRocket.py`, `LiquidRocket.py` | Each rocket, with its motor for RocketPy and its propellant for spaceshot |
| `Coefficients.py` | Drag and lift, for both |
| `RocketPyFlight.py`, `SpaceShotFlight.py` | How each program flies a rocket |
| `Draining.py` | Propellant that is used up |
| `Frames.py` | Changing between the axes of the two |
| `Comparison.py` | Prints the results side by side |
| `Resources/` | The drawings, bills of materials and layout maps |
