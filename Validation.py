"""The solid and the liquid rocket, flown by RocketPy and by spaceshot.

Each one is flown three times, and each flight has more in it than the one before:

    No Air          weight, thrust, propellant that goes away, and a rocket that starts off turning
    Drag            the same with drag
    Full            the same with drag, lift on the nose and fins, and wind"""

import logging
import warnings

from fullflow import (
    Network,
)
from spaceshot import (
    Inertia,
    Layout,
    LayoutGenerator,
)

import CONFIGURATION as CONFIG
import LiquidRocket
import RocketPyFlight
import SolidRocket
import SpaceShotFlight
from Comparison import compare


def fly_both(name, design, drag=False, lift=False, wind=(0.0, 0.0, 0.0)):

    network = Network(design.NAME)
    layout = Layout("Layout", network, design.LAYOUT_MAP, design.BILL_OF_MATERIALS)


    # ---- RocketPy ---- #
    environment = RocketPyFlight.make_environment(wind)
    rocket = RocketPyFlight.make_rocket(
        design,
        SpaceShotFlight.dry_mass_properties(layout),
        design.make_motor(),
        drag,
        lift,
    )
    flight = RocketPyFlight.fly(environment, rocket, design.TIMES[-1])
    theirs = {time: RocketPyFlight.read(flight, time) for time in design.TIMES}


    # ---- spaceshot ---- #
    THRUST, MASS_FLOW, POWER_ON = SpaceShotFlight.make_thrust(network, design)

    inertia = Inertia("Inertia", network, masses=[layout, *design.make_propellant(network, layout, MASS_FLOW)])
    earth = SpaceShotFlight.make_earth(network)
    body = SpaceShotFlight.make_body("Rocket", network, earth, inertia)

    SpaceShotFlight.add_thrust("Rocket", network, body, design, THRUST, MASS_FLOW)

    if drag:
        SpaceShotFlight.add_aerodynamics(
            "Rocket", network, earth, body, design, environment, POWER_ON, wind,
            rocket=rocket if lift else None,
        )

    ours = SpaceShotFlight.fly(network, design.TIMES, lambda: SpaceShotFlight.read(body))

    compare(f"{design.NAME}: {name}", theirs, ours)


if __name__ == "__main__":

    # RocketPy says that a rocket without lift is not stable, and that round ends make a tank smaller
    logging.getLogger("rocketpy").setLevel(logging.ERROR)
    warnings.filterwarnings("ignore", message="The rocket has a negative static margin")

    if CONFIG.READ_STEP_FILES:
        LayoutGenerator("Resources/SOLID.step", SolidRocket.LAYOUT_MAP, containers=[path.split("/")[-1] for path in SolidRocket.GRAINS])
        LayoutGenerator("Resources/UPPER_STAGE.step", SolidRocket.UPPER_STAGE_LAYOUT_MAP)
        LayoutGenerator("Resources/BOOSTER.step", SolidRocket.BOOSTER_LAYOUT_MAP)
        LayoutGenerator("Resources/LIQUID.step", LiquidRocket.LAYOUT_MAP, containers=["Bottle Volume", "Oxidizer Tank Volume", "Fuel Tank Volume"])

    for design in (SolidRocket, LiquidRocket):
        fly_both("No Air", design)
        fly_both("Drag", design, drag=True)
        fly_both("Full", design, drag=True, lift=True, wind=CONFIG.WIND)
