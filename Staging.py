"""The solid rocket, which separates into an upper stage and a booster after its motor burns out.

RocketPy flies this as three flights, where the last two start from the end of the first. spaceshot
flies it as one, with a Stage. All of them have drag."""

import logging
import warnings

from fullflow import (
    Network,
    Sequence,
    State,
)
from spaceshot import (
    Inertia,
    Layout,
    Stage,
)

import CONFIGURATION as CONFIG
import RocketPyFlight
import SolidRocket
import SpaceShotFlight
from Comparison import compare


def fly_rocketpy(environment, layouts):

    whole, upper_stage, booster = (
        RocketPyFlight.make_rocket(SolidRocket, SpaceShotFlight.dry_mass_properties(layout), motor, drag=True)
        for layout, motor in zip(layouts, (SolidRocket.make_motor(), None, None))
    )

    end = CONFIG.STAGING_TIMES[-1]
    before = RocketPyFlight.fly(environment, whole, CONFIG.SEPARATION_TIME)
    start = RocketPyFlight.read_start(before, CONFIG.SEPARATION_TIME)

    return (
        before,
        RocketPyFlight.fly(environment, upper_stage, end, start),
        RocketPyFlight.fly(environment, booster, end, start),
    )


def fly_spaceshot(network, environment, layouts):

    whole, upper_stage, booster = layouts


    # ---- Before the Separation ---- #
    THRUST, MASS_FLOW, POWER_ON = SpaceShotFlight.make_thrust(network, SolidRocket)

    earth = SpaceShotFlight.make_earth(network)
    inertia = Inertia("Inertia", network, masses=[whole, *SolidRocket.make_propellant(network, whole, MASS_FLOW)])
    rocket = SpaceShotFlight.make_body("Rocket", network, earth, inertia)

    SpaceShotFlight.add_thrust("Rocket", network, rocket, SolidRocket, THRUST, MASS_FLOW)
    SpaceShotFlight.add_aerodynamics("Rocket", network, earth, rocket, SolidRocket, environment, POWER_ON)


    # ---- After the Separation ---- #
    pieces = []

    for name, layout in (("Upper Stage", upper_stage), ("Booster", booster)):
        piece = SpaceShotFlight.make_body(name, network, earth, layout)
        SpaceShotFlight.add_aerodynamics(name, network, earth, piece, SolidRocket, environment)
        pieces.append(piece)

    SEPARATION = State(0.0)
    Sequence(
        "Separation Command",
        network,
        target=SEPARATION,
        function=lambda time: 1.0 if time >= CONFIG.SEPARATION_TIME else 0.0,
        event=True,
    )
    Stage("Separation", network, previous=rocket, bodies=pieces, start=SEPARATION)


    # ---- Fly ---- #
    return SpaceShotFlight.fly(
        network,
        CONFIG.STAGING_TIMES,
        lambda: [SpaceShotFlight.read(body) for body in (rocket, *pieces)],
    )


if __name__ == "__main__":

    logging.getLogger("rocketpy").setLevel(logging.ERROR)
    warnings.filterwarnings("ignore", message="The rocket has a negative static margin")

    network = Network("Staging")
    environment = RocketPyFlight.make_environment()
    layouts = [
        Layout(name, network, layout_map, SolidRocket.BILL_OF_MATERIALS)
        for name, layout_map in (
            ("Whole Layout", SolidRocket.LAYOUT_MAP),
            ("Upper Stage Layout", SolidRocket.UPPER_STAGE_LAYOUT_MAP),
            ("Booster Layout", SolidRocket.BOOSTER_LAYOUT_MAP),
        )
    ]

    flights = fly_rocketpy(environment, layouts)
    results = fly_spaceshot(network, environment, layouts)

    for i, name in enumerate(("Before Separation", "Upper Stage", "Booster")):

        times = [time for time in CONFIG.STAGING_TIMES if (time <= CONFIG.SEPARATION_TIME) == (i == 0)]

        compare(
            f"Staging: {name}",
            {time: RocketPyFlight.read(flights[i], time) for time in times},
            {time: results[time][i] for time in times},
        )
