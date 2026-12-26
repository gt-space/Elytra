"""The solid rocket flown many times with random changes, by SpaceShot's MonteCarlo. RocketPy then flies
each one with the same changes."""

import logging
import warnings

import numpy as np
from fullflow import (
    Network,
    State,
    Transient,
)
from spaceshot import (
    Inertia,
    Layout,
    MonteCarlo,
)
from rich.console import Console
from rich.table import Table

import CONFIGURATION as CONFIG
import RocketPyFlight
import SolidRocket
import SpaceShotFlight
from Frames import (
    ATTITUDE,
    rotation_matrix,
)


TIME = SolidRocket.TIMES[-2]        # when to compare [s]

warnings.filterwarnings("ignore", message="The rocket has a negative static margin")


# ============================================================================
# SpaceShot
# ============================================================================

# ---- What Can Change ---- #
THRUST_FACTOR = State(1.0)
DRAG_FACTOR = State(1.0)
WIND_EAST = State(CONFIG.WIND[0])
WIND_NORTH = State(CONFIG.WIND[1])


# ---- Rocket ---- #
Rocket = Network("Dispersion")

RocketLayout = Layout("Layout", Rocket, SolidRocket.LAYOUT_MAP, SolidRocket.BILL_OF_MATERIALS)

# The fins share one mass, so that the center of gravity stays on the centerline. RocketPy only takes
# one that is off of it for the thrust and the lift, and not for the motion.
FIN_MASS = State(RocketLayout["Booster/Fin 1"].mass.value)
PART_MASSES = [FIN_MASS]

for path in RocketLayout.parts:
    if "Fin" in path:
        RocketLayout[path].mass <<= FIN_MASS
    else:
        PART_MASSES.append(RocketLayout[path].mass)

THRUST, MASS_FLOW, POWER_ON = SpaceShotFlight.make_thrust(Rocket, SolidRocket, THRUST_FACTOR)

RocketInertia = Inertia(
    "Inertia",
    Rocket,
    masses=[RocketLayout, *SolidRocket.make_propellant(Rocket, RocketLayout, MASS_FLOW)],
)
RocketEarth = SpaceShotFlight.make_earth(Rocket)
RocketBody = SpaceShotFlight.make_body("Rocket", Rocket, RocketEarth, RocketInertia)

SpaceShotFlight.add_thrust("Rocket", Rocket, RocketBody, SolidRocket, THRUST, MASS_FLOW)
SpaceShotFlight.add_aerodynamics(
    "Rocket",
    Rocket,
    RocketEarth,
    RocketBody,
    SolidRocket,
    RocketPyFlight.make_environment(),
    POWER_ON,
    [WIND_EAST, WIND_NORTH, 0.0],
    DRAG_FACTOR,
    rocket=RocketPyFlight.make_rocket(
        SolidRocket,
        SpaceShotFlight.dry_mass_properties(RocketLayout),
        SolidRocket.make_motor(),
        lift=True,
    ),
)

Solver = Transient(Rocket)


# ---- What to Change ---- #
PERTURBATIONS = {
    "Thrust":           (THRUST_FACTOR,                "factor", "normal", 1.0, 0.03),
    "Drag":             (DRAG_FACTOR,                  "factor", "normal", 1.0, 0.10),
    "Wind East":        (WIND_EAST,                    "offset", "normal", 0.0, 4.0),
    "Wind North":       (WIND_NORTH,                   "offset", "normal", 0.0, 4.0),
    "Part Masses":      (PART_MASSES,                  "factor", "normal", 1.0, 0.05),
    "Angular Velocity": (RocketBody.angular_velocity[1:], "offset", "normal", 0.0, 0.05),
}


def fly():

    Solver.solve(dt=CONFIG.DT, t_final=TIME, accuracy=CONFIG.SPACESHOT_ACCURACY)

    return {
        **SpaceShotFlight.read(RocketBody),
        "Dry": SpaceShotFlight.dry_mass_properties(RocketLayout),
    }


# ============================================================================
# RocketPy
# ============================================================================

def fly_rocketpy(dispersion, number):

    inputs = {name: values[number] for name, values in dispersion.inputs.items()}
    dry = {name: dispersion.outputs[f"Dry/{name}"][number] for name in ("Mass", "Center of Gravity", "Inertia")}

    environment = RocketPyFlight.make_environment((inputs["Wind East"], inputs["Wind North"], 0.0))
    rocket = RocketPyFlight.make_rocket(
        SolidRocket,
        dry,
        SolidRocket.make_motor(inputs["Thrust"]),
        drag=True,
        lift=True,
        drag_factor=inputs["Drag"],
    )
    start = {
        "Time": 0.0,
        "Position": np.array([0.0, 0.0, CONFIG.HEIGHT]),
        "Velocity": CONFIG.SPEED * rotation_matrix(ATTITUDE)[:, 0],
        "Attitude": ATTITUDE,
        "Angular Velocity": np.array([CONFIG.ANGULAR_VELOCITY[0], *inputs["Angular Velocity"]]),
    }

    return RocketPyFlight.read(RocketPyFlight.fly(environment, rocket, TIME, start), TIME)


# ============================================================================
# Comparison
# ============================================================================

if __name__ == "__main__":

    logging.getLogger("rocketpy").setLevel(logging.ERROR)

    dispersion = MonteCarlo(
        Rocket,
        PERTURBATIONS,
        fly,
        samples=CONFIG.SAMPLES,
        seed=CONFIG.SEED,
        workers=CONFIG.WORKERS,
        filename=CONFIG.FILENAME,
    )

    table = Table(title=f"Random Flights, After {TIME:g} s", header_style="bold")

    for heading in ("Flight", "Height, RocketPy", "Height, SpaceShot", "Distance Apart", "Speed Apart"):
        table.add_column(heading, justify="right")

    for number in range(CONFIG.SAMPLES + 1):

        theirs = fly_rocketpy(dispersion, number)
        position = dispersion.outputs["Position [m]"][number]
        velocity = dispersion.outputs["Velocity [m/s]"][number]

        table.add_row(
            "nothing changed" if number == 0 else str(number),
            f"{theirs['Position [m]'][2]:.2f} m",
            f"{position[2]:.2f} m",
            f"{np.linalg.norm(theirs['Position [m]'] - position):.2f} m",
            f"{np.linalg.norm(theirs['Velocity [m/s]'] - velocity):.3f} m/s",
        )

    console = Console()
    console.width = max(console.width, 110)
    console.print(table)
