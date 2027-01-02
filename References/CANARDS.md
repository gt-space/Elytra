# Canards and Fins: Plan

How to give every canard and fin its own angle, so that it feels wind and can roll the vehicle, without
putting anything about Elytra's maps into spaceshot.

**The fins are built, as [AERODYNAMICS_MAP.md](AERODYNAMICS_MAP.md) describes. The canards are not.**

## Where It Stands

The air acts on 200 stations along the centerline and on each fin. The canards are not in the aerodynamics
at all.

| | Today |
| --- | --- |
| Fins | One force each, with its own angle and position |
| Canard deflection | No input, no effect |
| Canard drag and lift | Missing, so the static margin is probably a little high |
| Roll from the air, and roll damping | From the fins. Wind alone gives none |

## The Split

spaceshot knows where a surface is and how the air meets it. Elytra knows how strong it is.

| Step | Where | What it does |
| --- | --- | --- |
| 1. `SurfaceAirflow` | spaceshot | The angle of the air to the surface, its Mach number and its dynamic pressure |
| 2. `Map` and factors | Elytra | Turns these into a normal force coefficient and a drag coefficient |
| 3. `SurfaceForce` | spaceshot | Turns the coefficients into a force and a moment on the vehicle |

**The rule: spaceshot has components that work for any vehicle, and nothing about Elytra's maps or its
correction factors.** `SurfaceForce` only takes coefficients as States. Better data then changes step 2 and nothing else:

```python
CANARD_1_FORCE.normal_coefficient <<= CanardMap.normal * CANARD_FACTOR     # first
CANARD_1_FORCE.normal_coefficient <<= FullMap.canard_1                     # later
```

A map with one total for the whole vehicle also fits. Its force and moment go into the `FORCES` and
`MOMENTS` lists that `Body` already takes. spaceshot only needs new code for new physics, such as a body that
bends.

The body keeps its stations. What depends on the layout of a map moves to Elytra: `MachTable`, the crossflow
table inside `NormalForce`, and the base drag credit inside `AxialForce`.

## Equations

Everything is in body axes, with +X out of the nose, $\hat x$.

| Symbol | Meaning |
| --- | --- |
| $\vec r$ | Center of pressure of the surface, from the dry center of gravity |
| $\hat s$ | Out from the body along the surface |
| $\hat t = \hat x \times \hat s$ | Around the body |
| $\delta$ | Deflection plus cant, positive when it gives positive roll |
| $\vec v$, $\vec\omega$ | Velocity of the vehicle through the air, and its angular velocity |
| $S$, $c_N$, $c_D$ | Area of one surface, and its normal force and drag coefficients |

The surface turns about its span, so its forward direction and its normal are

$$
\hat c = \hat x\cos\delta + \hat t\sin\delta,
\qquad
\hat n = \hat t\cos\delta - \hat x\sin\delta
$$

Its own motion through the air includes the rotation of the vehicle, and gives its angle to the air:

$$
\vec v_s = \vec v + \vec\omega\times\vec r,
\qquad
\alpha_s = \operatorname{atan2}(-\vec v_s\cdot\hat n,\ \vec v_s\cdot\hat c),
\qquad
q_s = \tfrac12\rho\,|\vec v_s|^2
$$

The force and the moment about the dry center of gravity are

$$
\vec F = q_s S\left(c_N(M_s, \alpha_s)\,\hat n - c_D\,\frac{\vec v_s}{|\vec v_s|}\right),
\qquad
\vec M = \vec r\times\vec F
$$

$c_N$ has the sign of $\alpha_s$. The tables only have positive angles, so Elytra looks up $|\alpha_s|$ and
puts the sign back.

This gives, with no more code:

- **Roll** from cant or deflection, since the pushes go around the body the same way.
- **Roll damping**, from $\vec\omega\times\vec r$.
- **No roll from wind** on straight, equal surfaces, since the pushes cancel.
- **Pitch and yaw control**, when opposite surfaces are turned to push the same way.
- **Drag from a turned surface**, from the part of $\hat n$ along the body.

## What the Files Give

| Needed | Source | How good |
| --- | --- | --- |
| Force of one canard | `canardmodel.h5` | Good up to 10°, at Mach 0 to 10 |
| Force of one fin | `fin_cna` from `dragmodel.py`, divided by 2 | Good up to 15°. Needs `dragmodel.h5`, which is not in this repository |
| The same, without that file | `normal_slope` of the stations beside the fins, divided by 2 | Approximate, since the boattail and some body lift are in it |
| Canard drag | `cd0` and `oswald` in the sizer file | Rough |
| Canard wake on the fins | `net_roll_multiplier: 0.5` in the sizer file | A guess |
| Fin cant | `fin_cant: 0.00174533` in the sizer file, which is 0.1° | A tolerance, not a measurement |

**Divided by 2**, because four fins push sideways as much as two that face the wind.

**The canard table.** Its `roll/coefficient` is the normal force coefficient of one canard times the cosine of
the deflection. From Mach 4 up it matches `cn` in the same file times that cosine. It does not change with
the angle of attack in the table. So $c_N = $ `coefficient` $/\cos\delta$, looked up with $\alpha_s$ in place of
the deflection. Using it for wind as well as deflection is an assumption.

The file is not laid out as a FullFlow map, so a short script has to write it as one.

**Canard geometry**, from the sizer file and the table. To be checked against the CAD:

| | |
| --- | --- |
| Root chord, leading edge sweep | 0.25 m, 74°, pointed tip |
| Span out of the body | 0.072 m |
| Area of one | 0.0090 m². This assumes the table uses the area of one canard |
| Center of pressure | About 6.76 m behind the nose tip and 0.18 m from the centerline |

## Limits

| Not ideal | In the maps? | Until there is data |
| --- | --- | --- |
| Surface finish | Fixed at 30 µm. The deck also has 10 and 20 | Drag factor |
| Thinner air at altitude | No. The deck is for sea level at every Mach number, so friction drag is probably too low up high | The same drag factor, leaning high |
| Canard wake on the fins | No | Factor on the canard roll that is left |
| Body shielding the far side | No | Shielding factor for each surface |
| Crooked fins and canards | No | An angle for each surface |
| Strength of the fins and canards | One value | Factor for each set |
| Stall, and wind on the pad | No | Hold the force at the last angle of the table, and do not trust results that depend on it |
| Bending of fins and body | No | A factor cannot cover this |

Every factor is a State in Elytra that starts at a value that changes nothing, so a Monte Carlo can vary any
of them. This shows how much a guess matters, not whether it is right. If changing the wake factor from 0 to 1
decides whether the canards can stop the roll, that is the first CFD to run.

**Later maps.** Do not put all eight angles into one table: 30 Mach numbers, 10 angles of attack, 8 roll angles
and 5 positions for each surface are almost a billion points. Use one table for each kind of surface, and a small
one for what the canard wake does to the fins.

## Steps

Work on a `control-surfaces` branch in both repositories. Finish the check of a step before the next one.

| Done | Step | Where | Check |
| --- | --- | --- | --- |
| [x] | **1.** Move `MachTable`, the crossflow table and the base drag credit out of spaceshot | Both | The same flight, to rounding |
| [x] | **2.** Add `SurfaceAirflow` and `SurfaceForce` | spaceshot | One flat surface by hand. Four equal ones in wind give no roll |
| [x] | **3.** Write the fin table as a map | Elytra | The same numbers as the files they came from |
| [x] | **4.** Take the fins out of the body table, and add four of their own | Elytra | Straight fins give nearly the same flight as today |
| [x] | **5.** Add cant | Elytra | The roll rate settles near $\delta V / r$ |
| [ ] | **6.** Add four canards | Elytra | At zero deflection, no roll, a little more drag and a lower static margin |
| [ ] | **7.** Add the factors, and put them in `Dispersion.py` | Elytra | At their starting values, the same flight as step 6 |
| [ ] | **8.** Add actuators and a roll controller | Elytra | The canards stop the roll of 0.1° of cant |

In step 4, **the fins must leave the body table when they become separate**, or they count twice. Their drag
can stay in the table, since the deck already has it.

**What to expect in step 5.** A trial on a copy of Elytra, with the approximate fin strength and no canards:

| Case | Largest roll rate |
| --- | --- |
| 5 m/s of wind, straight fins | 0.0005 °/s |
| One fin canted by 0.1° | 130 °/s |
| All four canted by 0.1° | 521 °/s |

A flight that rolls this fast needs more time steps, and took about 3 times as long to solve.

## Still to Decide

- Get `dragmodel.h5`, or start with the approximate fin strength?
- Which area does the canard table use, and is the geometry above right? `Flight/canards.py` would settle both.
- Where are the fins and canards around the body, and do they line up? This decides how the wake hits the fins.
- What are the build tolerances for cant, and the limits and speed of the canard actuators?
- Add a launch rail and wind first? Without them, the canards only have cant to work against.
