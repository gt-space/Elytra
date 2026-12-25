# FullDOF Against RocketPy

The same solid rocket flown by [FullDOF](https://github.com/gt-space/FullDOF) and by [RocketPy](https://github.com/RocketPy-Team/RocketPy).

```sh
python3 -m pip install -r requirements.txt
python3 Validation.py
```

It flies three times, and prints both answers side by side at six times in each flight:

| Flight | What is in it |
| --- | --- |
| No Air | Weight, thrust, burning propellant, a turning Earth, and a rocket that starts off turning |
| Drag | The same with drag |
| Full | The same with drag, lift on the nose and fins, and wind |

Both get the same dry mass properties, thrust, air and aerodynamic coefficients. Each one works out the rest by itself. There is no launch rail in either one, so the rocket is already flying at the start.

## What Is Different

After 25 s the two are less than 0.5 m apart in all three flights, between 4 and 11 km up. Most of that is from two things:

- **While the motor burns, RocketPy is about 0.05 m/s faster.** Its equations have a term for how quickly the center of gravity speeds up. It takes that from a table with straight lines between the points, where the second derivative is always zero. A flight straight up that was worked out separately agrees with FullDOF, and RocketPy agrees to 0.002 m/s once it is given the right value.
- **RocketPy leaves the turning Earth out of the rotation of the rocket.** The nose is about 0.04 degrees apart after 25 s.

RocketPy warns that the rocket is unstable in the first two flights. That is expected, since they have no lift.

## Files

| File | What it has |
| --- | --- |
| `Validation.py` | The rocket, both simulations and the comparison |
| `ROCKET.step`, `BILL_OF_MATERIALS.csv` | The drawing and the masses |
| `LAYOUT_MAP.h5` | What FullDOF reads from the drawing. `READ_STEP_FILE = True` makes it again, and needs build123d. |
